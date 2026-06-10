#!/usr/bin/env python3
"""里程改动后避障链路四项回归检查。

检查项（对应 plan 5.3）:
  1. 空洞触发: depth/depression_obstacle_point flag=true → local_avoiding=true
  2. 调头: driving_control 日志 [调头触发]（或 cmd_vel 角速度佐证）
  3. local_avoiding 跳变: true → false 边沿
  4. AVOIDING 退出: map_obstacle_unified 日志 [AVOID][trans] AVOIDING -> RESUME

支持:
  --bag PATH    分析 rosbag2 目录
  --live SEC    实时监听 SEC 秒（需 ROS 图在运行）
  --log PATH    附加解析节点日志文件（可多次指定）
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
except ImportError as exc:
    print(f"无法导入 rclpy: {exc}", file=sys.stderr)
    sys.exit(1)

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as exc:
    print(f"无法导入 rosbag2_py: {exc}", file=sys.stderr)
    sys.exit(1)

from geometry_msgs.msg import Twist
from obstacle_dect_msgs.msg import LocalObstaclesInfo, MapObstaclePoint
from rcl_interfaces.msg import Log


DEPRESSION_TOPICS = {"/depth/depression_obstacle_point", "depth/depression_obstacle_point"}
LOCAL_OBS_TOPICS = {"/map/local_obstacles_info", "map/local_obstacles_info"}
ROSOUT_TOPICS = {"/rosout", "rosout"}
CMD_VEL_TOPICS = {"/cmd_vel", "cmd_vel"}


def normalize_topic(topic: str) -> str:
    return topic if topic.startswith("/") else f"/{topic}"

DEPRESSION_TO_AVOIDING_MAX_SEC = 3.0
TURN_ANGULAR_Z_THRESHOLD = 0.25
LOCAL_AVOIDING_MIN_HOLD_SEC = 0.5

TURN_LOG_PATTERN = re.compile(r"\[调头触发\]")
AVOIDING_EXIT_PATTERN = re.compile(
    r"\[AVOID\]\[trans\]\s+AVOIDING\s+->\s+RESUME"
)


def ns_to_sec(ns: int) -> float:
    return ns / 1e9


@dataclass
class RegressionEvidence:
    depression_flag_times: List[float] = field(default_factory=list)
    local_avoiding_true_times: List[float] = field(default_factory=list)
    local_avoiding_false_after_true: List[Tuple[float, float]] = field(default_factory=list)
    turn_log_times: List[float] = field(default_factory=list)
    turn_cmd_vel_times: List[float] = field(default_factory=list)
    avoiding_exit_log_times: List[float] = field(default_factory=list)
    depression_to_avoiding_pairs: List[Tuple[float, float]] = field(default_factory=list)

    def depression_trigger_ok(self) -> bool:
        return len(self.depression_to_avoiding_pairs) > 0

    def turn_ok(self) -> bool:
        return len(self.turn_log_times) > 0 or len(self.turn_cmd_vel_times) > 0

    def local_avoiding_edge_ok(self) -> bool:
        return len(self.local_avoiding_false_after_true) > 0

    def avoiding_exit_ok(self) -> bool:
        return len(self.avoiding_exit_log_times) > 0


class RegressionTracker:
    """按时间顺序 ingest 事件并更新证据。"""

    def __init__(self) -> None:
        self.evidence = RegressionEvidence()
        self._local_avoiding = False
        self._local_avoiding_since: Optional[float] = None
        self._pending_depression_flags: List[float] = []

    def _match_depression_to_avoiding(self, t: float) -> None:
        remaining: List[float] = []
        for dep_t in self._pending_depression_flags:
            dt = t - dep_t
            if 0.0 <= dt <= DEPRESSION_TO_AVOIDING_MAX_SEC:
                self.evidence.depression_to_avoiding_pairs.append((dep_t, t))
            elif dt > DEPRESSION_TO_AVOIDING_MAX_SEC:
                continue
            else:
                remaining.append(dep_t)
        self._pending_depression_flags = remaining

    def on_depression(self, t: float, flag: bool) -> None:
        if flag:
            self.evidence.depression_flag_times.append(t)
            self._pending_depression_flags.append(t)

    def on_local_avoiding(self, t: float, active: bool) -> None:
        if active:
            self.evidence.local_avoiding_true_times.append(t)
            if not self._local_avoiding:
                self._local_avoiding = True
                self._local_avoiding_since = t
            self._match_depression_to_avoiding(t)
            return

        if self._local_avoiding:
            since = self._local_avoiding_since if self._local_avoiding_since is not None else t
            if (t - since) >= LOCAL_AVOIDING_MIN_HOLD_SEC:
                self.evidence.local_avoiding_false_after_true.append((since, t))
        self._local_avoiding = False
        self._local_avoiding_since = None

    def on_rosout(self, t: float, text: str) -> None:
        if TURN_LOG_PATTERN.search(text):
            self.evidence.turn_log_times.append(t)
        if AVOIDING_EXIT_PATTERN.search(text):
            self.evidence.avoiding_exit_log_times.append(t)

    def on_cmd_vel(self, t: float, angular_z: float) -> None:
        if self._local_avoiding and abs(angular_z) >= TURN_ANGULAR_Z_THRESHOLD:
            self.evidence.turn_cmd_vel_times.append(t)

    def ingest_log_lines(self, lines: Iterable[str], default_time: float = 0.0) -> None:
        """从文本日志补充 rosout 类事件（无精确时间戳时用 default_time）。"""
        for line in lines:
            if TURN_LOG_PATTERN.search(line):
                self.evidence.turn_log_times.append(default_time)
            if AVOIDING_EXIT_PATTERN.search(line):
                self.evidence.avoiding_exit_log_times.append(default_time)


def analyze_bag(bag_path: Path, log_files: Sequence[Path]) -> RegressionEvidence:
    tracker = RegressionTracker()

    storage_options = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions("", "")
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topic_types = reader.get_all_topics_and_types()
    type_map = {item.name: item.type for item in topic_types}

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = ns_to_sec(t_ns)
        msg_type = get_message(type_map[topic])

        norm = normalize_topic(topic)
        if norm in DEPRESSION_TOPICS:
            msg = deserialize_message(data, MapObstaclePoint)
            tracker.on_depression(t, msg.flag_obstacle)
        elif norm in LOCAL_OBS_TOPICS:
            msg = deserialize_message(data, LocalObstaclesInfo)
            tracker.on_local_avoiding(t, msg.local_avoiding)
        elif norm in ROSOUT_TOPICS:
            msg = deserialize_message(data, Log)
            tracker.on_rosout(t, msg.msg)
        elif norm in CMD_VEL_TOPICS:
            msg = deserialize_message(data, Twist)
            tracker.on_cmd_vel(t, msg.angular.z)

    for log_file in log_files:
        if log_file.is_file():
            tracker.ingest_log_lines(log_file.read_text(encoding="utf-8", errors="replace").splitlines())

    return tracker.evidence


class LiveRegressionNode(Node):
    def __init__(self, tracker: RegressionTracker) -> None:
        super().__init__("odom_regression_check")
        self.tracker = tracker
        self.create_subscription(
            MapObstaclePoint, "/depth/depression_obstacle_point",
            self._depression_cb, qos_profile_sensor_data)
        self.create_subscription(
            LocalObstaclesInfo, "/map/local_obstacles_info",
            self._local_cb, 10)
        self.create_subscription(Log, "/rosout", self._rosout_cb, 100)
        self.create_subscription(Twist, "/cmd_vel", self._cmd_vel_cb, 10)

    def _stamp_sec(self, stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _depression_cb(self, msg: MapObstaclePoint) -> None:
        self.tracker.on_depression(self._stamp_sec(msg.header.stamp), msg.flag_obstacle)

    def _local_cb(self, msg: LocalObstaclesInfo) -> None:
        self.tracker.on_local_avoiding(self.get_clock().now().nanoseconds / 1e9, msg.local_avoiding)

    def _rosout_cb(self, msg: Log) -> None:
        self.tracker.on_rosout(self.get_clock().now().nanoseconds / 1e9, msg.msg)

    def _cmd_vel_cb(self, msg: Twist) -> None:
        self.tracker.on_cmd_vel(self.get_clock().now().nanoseconds / 1e9, msg.angular.z)


def run_live(duration_sec: float, log_files: Sequence[Path]) -> RegressionEvidence:
    tracker = RegressionTracker()
    for log_file in log_files:
        if log_file.is_file():
            tracker.ingest_log_lines(log_file.read_text(encoding="utf-8", errors="replace").splitlines())

    rclpy.init()
    node = LiveRegressionNode(tracker)
    try:
        end = node.get_clock().now().nanoseconds + int(duration_sec * 1e9)
        while rclpy.ok() and node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return tracker.evidence


@dataclass
class CheckResult:
    name: str
    passed: bool
    detail: str


def evaluate(evidence: RegressionEvidence) -> List[CheckResult]:
    results: List[CheckResult] = []

    if evidence.depression_trigger_ok():
        pair = evidence.depression_to_avoiding_pairs[0]
        detail = (
            f"空洞 flag=true @ {pair[0]:.3f}s → local_avoiding=true @ {pair[1]:.3f}s "
            f"(Δ={pair[1] - pair[0]:.3f}s)"
        )
    else:
        dep_n = len(evidence.depression_flag_times)
        av_n = len(evidence.local_avoiding_true_times)
        detail = (
            f"未观察到空洞→避障链路 (depression flag={dep_n}, local_avoiding true={av_n})"
        )
    results.append(CheckResult("1. 空洞触发", evidence.depression_trigger_ok(), detail))

    if evidence.turn_log_times:
        detail = f"rosout 含 [调头触发] @ {evidence.turn_log_times[0]:.3f}s"
    elif evidence.turn_cmd_vel_times:
        detail = (
            f"local_avoiding 期间 cmd_vel |angular.z|≥{TURN_ANGULAR_Z_THRESHOLD} "
            f"@ {evidence.turn_cmd_vel_times[0]:.3f}s（日志未录到，角速度佐证）"
        )
    else:
        detail = "未观察到 [调头触发] 或调头角速度"
    results.append(CheckResult("2. 调头", evidence.turn_ok(), detail))

    if evidence.local_avoiding_edge_ok():
        edge = evidence.local_avoiding_false_after_true[0]
        detail = f"local_avoiding true→false @ {edge[0]:.3f}s → {edge[1]:.3f}s"
    else:
        detail = "未观察到 local_avoiding 的 true→false 跳变"
    results.append(CheckResult("3. local_avoiding 跳变", evidence.local_avoiding_edge_ok(), detail))

    if evidence.avoiding_exit_log_times:
        detail = f"rosout 含 AVOIDING→RESUME @ {evidence.avoiding_exit_log_times[0]:.3f}s"
    else:
        detail = "未观察到 [AVOID][trans] AVOIDING -> RESUME（请录 /rosout 或 --log）"
    results.append(CheckResult("4. AVOIDING 退出", evidence.avoiding_exit_ok(), detail))

    return results


def print_report(results: Sequence[CheckResult]) -> int:
    green = "\033[0;32m"
    red = "\033[0;31m"
    reset = "\033[0m"

    print("=" * 60)
    print("里程回归检查 — 避障链路四项")
    print("=" * 60)
    passed = 0
    for item in results:
        mark = f"{green}PASS{reset}" if item.passed else f"{red}FAIL{reset}"
        print(f"[{mark}] {item.name}")
        print(f"       {item.detail}")
        if item.passed:
            passed += 1
    print("-" * 60)
    print(f"通过: {passed}/{len(results)}")
    if passed == len(results):
        print(f"{green}全部回归项通过。{reset}")
        return 0
    print(f"{red}存在未通过项，请勿合并里程相关改动。{reset}")
    return 1


def run_self_test() -> int:
    """离线验证四项判定逻辑，无需 ROS 图或 bag。"""
    tracker = RegressionTracker()
    tracker.on_depression(1.0, True)
    tracker.on_local_avoiding(2.0, True)
    tracker.on_rosout(2.5, "[调头触发] 巡线侧出现障碍物 → 调头")
    tracker.on_local_avoiding(4.0, False)
    tracker.on_rosout(4.1, "[AVOID][trans] AVOIDING -> RESUME (no obs) run=1.50")
    results = evaluate(tracker.evidence)
    if all(r.passed for r in results):
        print("self-test: 全部通过")
        return 0
    print("self-test: 失败", file=sys.stderr)
    print_report(results)
    return 1


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="里程改动后避障链路四项回归检查")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--bag", type=Path, help="rosbag2 目录路径")
    mode.add_argument("--live", type=float, metavar="SEC", help="实时监听秒数")
    mode.add_argument("--self-test", action="store_true", help="运行内置逻辑自测")
    parser.add_argument(
        "--log", type=Path, action="append", default=[],
        help="附加节点日志文件（补充 rosout 未录到的情况，可重复）")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.self_test:
        return run_self_test()
    if args.bag:
        if not args.bag.is_dir():
            print(f"bag 目录不存在: {args.bag}", file=sys.stderr)
            return 2
        evidence = analyze_bag(args.bag, args.log)
    else:
        evidence = run_live(args.live, args.log)
    return print_report(evaluate(evidence))


if __name__ == "__main__":
    sys.exit(main())
