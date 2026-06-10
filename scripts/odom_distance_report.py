#!/usr/bin/env python3
"""轮式 / 视觉 / 降权里程 — 移动距离（米）记录与输出。

旁路工具，不参与 driving_control、避障或 operation_mode 决策。

数据源:
  S1 轮式:     /wheel_absolute_odom (Float64，与现网 once_odom_ 同源)
  S2 视觉 VO:  /rtabmap/odom — 与轮式同口径：对 child 系 twist.linear.x 积分
               （等价于轮式 center 前向速度累计；另输出平面弧长作参考）
  S3 降权 VO:  /odom_vo_healthy (sanitizer 后 VO，需旁路启动 odom_sanitizer)
  可选 S4:     /odom_wheel_healthy (sanitizer 后轮速里程，同前向积分口径)

单程切段（与现网一致）:
  起点: /robot/control/robot_control 中 re_measurement 上升沿
  终点: /turn_info 中 turn_counter 0→1（第一次调头完成）

用法:
  # 实时记录（机器人运行中）
  ./scripts/odom_distance_report.py --live

  # 实时记录 N 秒后退出
  ./scripts/odom_distance_report.py --live 300

  # 从 bag 离线分析
  ./scripts/odom_distance_report.py --bag /path/to/bag

  # 手动重置起点（不依赖 re_measurement）
  ./scripts/odom_distance_report.py --live --manual-reset
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
except ImportError as exc:
    print(f"无法导入 rclpy: {exc}", file=sys.stderr)
    sys.exit(1)

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError:
    rosbag2_py = None  # type: ignore

from nav_msgs.msg import Odometry
from obstacle_dect_msgs.msg import RobotControl, TurnInfo
from std_msgs.msg import Float64, String


DEFAULT_OUTPUT_DIR = Path("/data/ductcleanrob/data/odom_distance")

TOPIC_WHEEL_ABS = "/wheel_absolute_odom"
TOPIC_VO_RAW = "/rtabmap/odom"
TOPIC_VO_SAN = "/odom_vo_healthy"
TOPIC_WHEEL_SAN = "/odom_wheel_healthy"
TOPIC_TURN = "/turn_info"
TOPIC_ROBOT_CTRL = "/robot/control/robot_control"
TOPIC_REPORT = "/debug/odom_distance_report"

# wheel_absolute_odom / mecanum 使用默认 Reliable；勿用 sensor_data(BEST_EFFORT) 否则收不到
QOS_WHEEL_SCALAR = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


def normalize_topic(topic: str) -> str:
    return topic if topic.startswith("/") else f"/{topic}"


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def hypot2(dx: float, dy: float) -> float:
    return math.hypot(dx, dy)


@dataclass
class PoseTrack:
    """二维位姿平面弧长累计（参考项，与轮式前向标量口径不同）。"""

    last_x: Optional[float] = None
    last_y: Optional[float] = None
    trip_arc_m: float = 0.0
    total_arc_m: float = 0.0
    samples: int = 0

    def reset_trip(self) -> None:
        self.last_x = None
        self.last_y = None
        self.trip_arc_m = 0.0

    def update(self, x: float, y: float) -> float:
        self.samples += 1
        if self.last_x is not None and self.last_y is not None:
            seg = hypot2(x - self.last_x, y - self.last_y)
            if math.isfinite(seg):
                self.trip_arc_m += seg
                self.total_arc_m += seg
        self.last_x = x
        self.last_y = y
        return self.trip_arc_m


@dataclass
class ForwardTrack:
    """与轮式 absolute 一致：对里程 twist.linear.x（child/车体前向）按时间积分。

    轮式在 mecanum_odometry 中对 velocity_in_center_frame_linear_x * dt 累计；
    nav_msgs/Odometry 约定 twist 在 child_frame_id，故 VO 用 linear.x 与之对齐。
    """

    accum: float = 0.0
    trip_start_accum: Optional[float] = None
    last_stamp: Optional[float] = None
    max_dt: float = 0.5
    samples: int = 0

    def reset_trip(self) -> None:
        self.trip_start_accum = self.accum
        self.last_stamp = None

    def trip_m(self) -> float:
        if self.trip_start_accum is None:
            return 0.0
        return abs(self.accum - self.trip_start_accum)

    def update(self, msg: Odometry, t: float) -> float:
        self.samples += 1
        vx = msg.twist.twist.linear.x
        if self.last_stamp is not None:
            dt = t - self.last_stamp
            if 0.0 < dt <= self.max_dt and math.isfinite(vx):
                self.accum += vx * dt
        self.last_stamp = t
        return self.trip_m()


@dataclass
class ScalarTrack:
    """标量里程（轮式 absolute x）。"""

    trip_start: Optional[float] = None
    last: Optional[float] = None

    def trip_m(self) -> float:
        if self.trip_start is None or self.last is None:
            return 0.0
        return abs(self.last - self.trip_start)

    def reset_trip(self, value: float) -> None:
        self.trip_start = value
        self.last = value

    def update(self, value: float) -> float:
        self.last = value
        if self.trip_start is None:
            self.trip_start = value
        return self.trip_m()


@dataclass
class TripRecord:
    trip_id: int
    t_start: float
    t_end: float
    l_wheel_m: float
    l_vo_raw_m: float
    l_vo_san_m: float
    l_wheel_san_m: float
    l_vo_raw_arc_m: float
    l_vo_san_arc_m: float
    turn_counter: int
    note: str = ""


@dataclass
class DistanceTracker:
    wheel: ScalarTrack = field(default_factory=ScalarTrack)
    vo_raw: ForwardTrack = field(default_factory=ForwardTrack)
    vo_raw_arc: PoseTrack = field(default_factory=PoseTrack)
    vo_san: ForwardTrack = field(default_factory=ForwardTrack)
    vo_san_arc: PoseTrack = field(default_factory=PoseTrack)
    wheel_san: ForwardTrack = field(default_factory=ForwardTrack)

    trip_id: int = 0
    trip_active: bool = False
    trip_start_time: float = 0.0
    last_turn_counter: int = -1
    last_re_measurement: bool = False

    completed_trips: List[TripRecord] = field(default_factory=list)
    vo_san_msg_count: int = 0
    wheel_san_msg_count: int = 0
    wheel_abs_msg_count: int = 0

    def begin_trip(self, t: float) -> None:
        self.trip_active = True
        self.trip_start_time = t
        self.wheel.trip_start = self.wheel.last
        self.vo_raw.reset_trip()
        self.vo_raw_arc.reset_trip()
        self.vo_san.reset_trip()
        self.vo_san_arc.reset_trip()
        self.wheel_san.reset_trip()

    def reset_trip_baselines(self, t: float) -> None:
        """re_measurement 或手动重置。"""
        self.trip_id += 1
        self.begin_trip(t)

    def finalize_trip(self, t: float, turn_counter: int, note: str = "") -> TripRecord:
        rec = TripRecord(
            trip_id=self.trip_id,
            t_start=self.trip_start_time,
            t_end=t,
            l_wheel_m=self.wheel.trip_m(),
            l_vo_raw_m=self.vo_raw.trip_m(),
            l_vo_san_m=self.vo_san.trip_m(),
            l_wheel_san_m=self.wheel_san.trip_m(),
            l_vo_raw_arc_m=self.vo_raw_arc.trip_arc_m,
            l_vo_san_arc_m=self.vo_san_arc.trip_arc_m,
            turn_counter=turn_counter,
            note=note,
        )
        self.completed_trips.append(rec)
        self.trip_active = False
        return rec

    def on_re_measurement(self, t: float, active: bool) -> None:
        rising = active and not self.last_re_measurement
        self.last_re_measurement = active
        if rising:
            self.reset_trip_baselines(t)

    def on_turn_info(self, t: float, turn_counter: int) -> Optional[TripRecord]:
        prev = self.last_turn_counter
        self.last_turn_counter = turn_counter
        if not self.trip_active:
            return None
        if prev == 0 and turn_counter == 1:
            return self.finalize_trip(t, turn_counter, note="turn_counter 0->1")
        return None

    def snapshot(self, t: float) -> dict:
        return {
            "time": round(t, 3),
            "trip_id": self.trip_id,
            "trip_active": self.trip_active,
            "wheel_m": round(self.wheel.trip_m(), 4),
            "vo_raw_m": round(self.vo_raw.trip_m(), 4),
            "vo_sanitized_m": round(self.vo_san.trip_m(), 4),
            "wheel_sanitized_m": round(self.wheel_san.trip_m(), 4),
            "vo_raw_arc_m": round(self.vo_raw_arc.trip_arc_m, 4),
            "vo_sanitized_arc_m": round(self.vo_san_arc.trip_arc_m, 4),
            "vo_sanitizer_msgs": self.vo_san_msg_count,
            "wheel_sanitizer_msgs": self.wheel_san_msg_count,
            "wheel_abs_msgs": self.wheel_abs_msg_count,
        }


def ensure_csv_header(path: Path, fieldnames: Sequence[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.is_file() and path.stat().st_size > 0:
        return
    with path.open("w", newline="", encoding="utf-8") as f:
        csv.DictWriter(f, fieldnames=fieldnames).writeheader()


def append_trip_csv(path: Path, rec: TripRecord) -> None:
    fields = [
        "trip_id", "t_start", "t_end", "duration_s",
        "L_wheel_m", "L_vo_raw_m", "L_vo_sanitized_m", "L_wheel_sanitized_m",
        "L_vo_raw_arc_m", "L_vo_sanitized_arc_m",
        "turn_counter", "note", "recorded_at",
    ]
    ensure_csv_header(path, fields)
    row = {
        "trip_id": rec.trip_id,
        "t_start": f"{rec.t_start:.3f}",
        "t_end": f"{rec.t_end:.3f}",
        "duration_s": f"{rec.t_end - rec.t_start:.3f}",
        "L_wheel_m": f"{rec.l_wheel_m:.4f}",
        "L_vo_raw_m": f"{rec.l_vo_raw_m:.4f}",
        "L_vo_sanitized_m": f"{rec.l_vo_san_m:.4f}",
        "L_wheel_san_m": f"{rec.l_wheel_san_m:.4f}",
        "L_vo_raw_arc_m": f"{rec.l_vo_raw_arc_m:.4f}",
        "L_vo_sanitized_arc_m": f"{rec.l_vo_san_arc_m:.4f}",
        "turn_counter": rec.turn_counter,
        "note": rec.note,
        "recorded_at": datetime.now().isoformat(timespec="seconds"),
    }
    with path.open("a", newline="", encoding="utf-8") as f:
        csv.DictWriter(f, fieldnames=fields).writerow(row)


def append_live_csv(path: Path, snap: dict) -> None:
    fields = list(snap.keys())
    ensure_csv_header(path, fields)
    with path.open("a", newline="", encoding="utf-8") as f:
        csv.DictWriter(f, fieldnames=fields).writerow(snap)


def print_snapshot(snap: dict) -> None:
    san_note = ""
    if snap.get("wheel_abs_msgs", 0) == 0:
        san_note = " [轮式无数据: 请启动 base_robot/mecanum_odometry]"
    elif snap.get("vo_sanitizer_msgs", 0) == 0 and snap.get("wheel_sanitizer_msgs", 0) == 0:
        san_note = " [降权无数据: 请启动 odom_sanitizer]"
    print(
        f"[odom_distance] trip={snap['trip_id']} active={snap['trip_active']} | "
        f"轮式={snap['wheel_m']:.3f}m  VO前向={snap['vo_raw_m']:.3f}m  "
        f"降权VO={snap['vo_sanitized_m']:.3f}m  降权轮={snap['wheel_sanitized_m']:.3f}m  "
        f"(VO弧长参考={snap['vo_raw_arc_m']:.3f}m){san_note}",
        flush=True,
    )


def print_trip_record(rec: TripRecord) -> None:
    print("=" * 60)
    print(f"单程 #{rec.trip_id} 记录完成 ({rec.note})")
    print(f"  轮式 (wheel_absolute_odom):     {rec.l_wheel_m:.4f} m")
    print(f"  视觉 VO 前向 (twist.linear.x):  {rec.l_vo_raw_m:.4f} m")
    print(f"  视觉 VO 平面弧长 (参考):        {rec.l_vo_raw_arc_m:.4f} m")
    print(f"  降权 VO 前向:                   {rec.l_vo_san_m:.4f} m")
    print(f"  降权 VO 弧长 (参考):            {rec.l_vo_san_arc_m:.4f} m")
    print(f"  降权轮 前向:                    {rec.l_wheel_san_m:.4f} m")
    print(f"  时段: {rec.t_start:.1f}s ~ {rec.t_end:.1f}s (Δ{rec.t_end - rec.t_start:.1f}s)")
    print("=" * 60)


class LiveDistanceNode(Node):
    def __init__(
        self,
        tracker: DistanceTracker,
        output_dir: Path,
        print_rate_hz: float,
        manual_reset: bool,
    ) -> None:
        super().__init__("odom_distance_report")
        self.tracker = tracker
        self.trips_csv = output_dir / "trips.csv"
        self.live_csv = output_dir / "live_distance.csv"
        self.print_rate_hz = print_rate_hz
        self._last_print_t = 0.0
        self._sanitizer_warned = False
        self._start_time = self.get_clock().now().nanoseconds / 1e9

        self.report_pub = self.create_publisher(String, TOPIC_REPORT, 10)

        self.create_subscription(
            Float64, TOPIC_WHEEL_ABS, self._wheel_cb, QOS_WHEEL_SCALAR)
        self.create_subscription(
            Odometry, TOPIC_VO_RAW, self._vo_raw_cb, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, TOPIC_VO_SAN, self._vo_san_cb, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, TOPIC_WHEEL_SAN, self._wheel_san_cb, QOS_WHEEL_SCALAR)
        self.create_subscription(TurnInfo, TOPIC_TURN, self._turn_cb, 10)
        self.create_subscription(RobotControl, TOPIC_ROBOT_CTRL, self._ctrl_cb, 10)

        if manual_reset:
            t = self.get_clock().now().nanoseconds / 1e9
            self.tracker.reset_trip_baselines(t)
            self.get_logger().info("manual-reset: 已重置单程起点")

        period = 1.0 / max(print_rate_hz, 0.1)
        self.create_timer(period, self._timer_cb)

        self.get_logger().info(
            f"odom_distance_report 已启动 | 输出目录: {output_dir} | "
            f"发布: {TOPIC_REPORT}")
        self.get_logger().info(
            f"降权订阅: {TOPIC_VO_SAN}, {TOPIC_WHEEL_SAN} "
            "(需 odom_sanitizer 旁路运行，见 odom_distance_live.sh)")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _wheel_cb(self, msg: Float64) -> None:
        t = self._now()
        self.tracker.wheel_abs_msg_count += 1
        if not self.tracker.trip_active and self.tracker.wheel.last is None:
            self.tracker.begin_trip(t)
        self.tracker.wheel.update(msg.data)
        self._maybe_publish(t)

    def _odom_stamp(self, msg: Odometry) -> float:
        if msg.header.stamp.sec or msg.header.stamp.nanosec:
            return stamp_to_sec(msg.header.stamp)
        return self._now()

    def _update_odom(
        self,
        forward: ForwardTrack,
        arc: PoseTrack,
        msg: Odometry,
    ) -> None:
        t = self._odom_stamp(msg)
        if not self.tracker.trip_active:
            self.tracker.begin_trip(t)
        forward.update(msg, t)
        p = msg.pose.pose.position
        arc.update(p.x, p.y)
        self._maybe_publish(t)

    def _vo_raw_cb(self, msg: Odometry) -> None:
        self._update_odom(self.tracker.vo_raw, self.tracker.vo_raw_arc, msg)

    def _vo_san_cb(self, msg: Odometry) -> None:
        self.tracker.vo_san_msg_count += 1
        self._update_odom(self.tracker.vo_san, self.tracker.vo_san_arc, msg)

    def _wheel_san_cb(self, msg: Odometry) -> None:
        self.tracker.wheel_san_msg_count += 1
        t = self._odom_stamp(msg)
        if not self.tracker.trip_active:
            self.tracker.begin_trip(t)
        self.tracker.wheel_san.update(msg, t)
        self._maybe_publish(t)

    def _turn_cb(self, msg: TurnInfo) -> None:
        t = self._now()
        rec = self.tracker.on_turn_info(t, int(msg.turn_counter))
        if rec is not None:
            append_trip_csv(self.trips_csv, rec)
            print_trip_record(rec)
            self._publish_report(rec)

    def _ctrl_cb(self, msg: RobotControl) -> None:
        t = self._now()
        self.tracker.on_re_measurement(t, msg.re_measurement)

    def _maybe_publish(self, t: float) -> None:
        if (t - self._last_print_t) < (1.0 / max(self.print_rate_hz, 0.1)):
            return
        self._last_print_t = t
        snap = self.tracker.snapshot(t)
        append_live_csv(self.live_csv, snap)
        print_snapshot(snap)
        msg = String()
        msg.data = json.dumps(snap, ensure_ascii=False)
        self.report_pub.publish(msg)

    def _timer_cb(self) -> None:
        t = self._now()
        if not self._sanitizer_warned and (t - self._start_time) > 8.0:
            if self.tracker.wheel_abs_msg_count == 0:
                self._sanitizer_warned = True
                self.get_logger().warn(
                    f"仍未收到 {TOPIC_WHEEL_ABS}。请确认已启动: "
                    "ros2 launch motor_driver base_robot.launch.py "
                    "(含 M0601C_Motor + mecanum_drive_controller)")
            elif (
                self.tracker.vo_san_msg_count == 0
                and self.tracker.wheel_san_msg_count == 0
            ):
                self._sanitizer_warned = True
                self.get_logger().warn(
                    f"仍未收到 {TOPIC_VO_SAN} / {TOPIC_WHEEL_SAN}。"
                    "请旁路启动: ros2 run odom_sanitizer odom_sanitizer_node --ros-args "
                    "-p wheel_raw_topic:=/mecanum_odometry -p vo_raw_topic:=/rtabmap/odom "
                    "-p imu_topic:=/imu/data")
        self._maybe_publish(t)

    def _publish_report(self, rec: TripRecord) -> None:
        payload = {
            "event": "trip_complete",
            "trip_id": rec.trip_id,
            "L_wheel_m": rec.l_wheel_m,
            "L_vo_raw_m": rec.l_vo_raw_m,
            "L_vo_sanitized_m": rec.l_vo_san_m,
            "L_wheel_sanitized_m": rec.l_wheel_san_m,
            "L_vo_raw_arc_m": rec.l_vo_raw_arc_m,
            "L_vo_sanitized_arc_m": rec.l_vo_san_arc_m,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.report_pub.publish(msg)


def ingest_events_from_bag(bag_path: Path, tracker: DistanceTracker) -> None:
    if rosbag2_py is None:
        raise RuntimeError("需要 rosbag2_py，请 source ROS 2 环境后重试")

    storage_options = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions("", "")
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    type_map = {item.name: item.type for item in reader.get_all_topics_and_types()}

    topics_wheel = {normalize_topic(TOPIC_WHEEL_ABS)}
    topics_vo = {normalize_topic(TOPIC_VO_RAW)}
    topics_vo_san = {normalize_topic(TOPIC_VO_SAN)}
    topics_wheel_san = {normalize_topic(TOPIC_WHEEL_SAN)}
    topics_turn = {normalize_topic(TOPIC_TURN)}
    topics_ctrl = {normalize_topic(TOPIC_ROBOT_CTRL)}

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns / 1e9
        norm = normalize_topic(topic)
        msg_type = get_message(type_map[topic])

        if norm in topics_wheel:
            msg = deserialize_message(data, Float64)
            if not tracker.trip_active and tracker.wheel.last is None:
                tracker.begin_trip(t)
            tracker.wheel.update(msg.data)
        elif norm in topics_vo:
            msg = deserialize_message(data, Odometry)
            t_odom = (
                stamp_to_sec(msg.header.stamp)
                if (msg.header.stamp.sec or msg.header.stamp.nanosec)
                else t
            )
            if not tracker.trip_active:
                tracker.begin_trip(t_odom)
            tracker.vo_raw.update(msg, t_odom)
            p = msg.pose.pose.position
            tracker.vo_raw_arc.update(p.x, p.y)
        elif norm in topics_vo_san:
            msg = deserialize_message(data, Odometry)
            t_odom = (
                stamp_to_sec(msg.header.stamp)
                if (msg.header.stamp.sec or msg.header.stamp.nanosec)
                else t
            )
            if not tracker.trip_active:
                tracker.begin_trip(t_odom)
            tracker.vo_san.update(msg, t_odom)
            p = msg.pose.pose.position
            tracker.vo_san_arc.update(p.x, p.y)
        elif norm in topics_wheel_san:
            msg = deserialize_message(data, Odometry)
            t_odom = (
                stamp_to_sec(msg.header.stamp)
                if (msg.header.stamp.sec or msg.header.stamp.nanosec)
                else t
            )
            if not tracker.trip_active:
                tracker.begin_trip(t_odom)
            tracker.wheel_san.update(msg, t_odom)
        elif norm in topics_ctrl:
            msg = deserialize_message(data, RobotControl)
            tracker.on_re_measurement(t, msg.re_measurement)
        elif norm in topics_turn:
            msg = deserialize_message(data, TurnInfo)
            rec = tracker.on_turn_info(t, int(msg.turn_counter))
            if rec is not None:
                append_trip_csv(Path(DEFAULT_OUTPUT_DIR) / "trips_from_bag.csv", rec)
                print_trip_record(rec)


def run_live(
    duration_sec: Optional[float],
    output_dir: Path,
    print_rate_hz: float,
    manual_reset: bool,
) -> int:
    rclpy.init()
    tracker = DistanceTracker()
    node = LiveDistanceNode(tracker, output_dir, print_rate_hz, manual_reset)
    try:
        if duration_sec is None:
            rclpy.spin(node)
        else:
            end_ns = node.get_clock().now().nanoseconds + int(duration_sec * 1e9)
            while rclpy.ok() and node.get_clock().now().nanoseconds < end_ns:
                rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def run_bag(bag_path: Path, output_dir: Path) -> int:
    if not bag_path.is_dir():
        print(f"bag 目录不存在: {bag_path}", file=sys.stderr)
        return 2
    output_dir.mkdir(parents=True, exist_ok=True)
    tracker = DistanceTracker()
    ingest_events_from_bag(bag_path, tracker)

    if tracker.trip_active:
        t = tracker.trip_start_time
        rec = tracker.finalize_trip(t, tracker.last_turn_counter, note="bag_end")
        out = output_dir / "trips_from_bag.csv"
        append_trip_csv(out, rec)
        print_trip_record(rec)

    if not tracker.completed_trips:
        print("未检测到完整单程（需 bag 中含 re_measurement 与 turn_counter 0->1）", file=sys.stderr)
        print("仍可用 live_distance 逻辑：对整段 bag 手动看各源累计差值", file=sys.stderr)
        return 1
    return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="里程移动距离记录（米）— 轮式 / VO / 降权")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--live", nargs="?", const=-1.0, type=float, metavar="SEC",
                      help="实时记录；省略 SEC 则持续运行直到 Ctrl+C")
    mode.add_argument("--bag", type=Path, help="从 rosbag2 目录离线分析")
    parser.add_argument(
        "--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR,
        help=f"CSV 与日志输出目录（默认 {DEFAULT_OUTPUT_DIR}）")
    parser.add_argument(
        "--rate", type=float, default=1.0,
        help="实时模式下终端/CSV 刷新频率 Hz（默认 1）")
    parser.add_argument(
        "--manual-reset", action="store_true",
        help="启动时立即重置单程起点（不等待 re_measurement）")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    print(f"输出目录: {args.output_dir}")
    print(f"  实时曲线: {args.output_dir / 'live_distance.csv'}")
    print(f"  单程结果: {args.output_dir / 'trips.csv'}")
    print(f"  ROS 话题: {TOPIC_REPORT} (JSON)")
    print()
    print("降权数据需旁路启动 odom_sanitizer，例如:")
    print("  ros2 run odom_sanitizer odom_sanitizer_node --ros-args \\")
    print("    -p wheel_raw_topic:=/mecanum_odometry \\")
    print("    -p vo_raw_topic:=/rtabmap/odom")
    print()

    if args.bag:
        return run_bag(args.bag, args.output_dir)

    if args.live is not None:
        duration = None if args.live < 0 else args.live
        return run_live(duration, args.output_dir, args.rate, args.manual_reset)

    # 默认实时
    return run_live(None, args.output_dir, args.rate, args.manual_reset)


if __name__ == "__main__":
    sys.exit(main())
