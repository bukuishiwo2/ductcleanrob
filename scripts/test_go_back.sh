#!/usr/bin/env bash
# 一键返航联调：发布 go_back + 摆臂就位（雷达/局部避障用现场真实数据）
# 用法: ./scripts/test_go_back.sh [持续秒数，默认 60]
# 停止: Ctrl+C

DURATION="${1:-60}"
RATE=10

# 先 source ROS（setup.bash 会引用未 export 的变量，不能与 set -u 同时使用）
set +u
source /opt/ros/humble/setup.bash
if [[ -f /data/ductcleanrob/install/setup.bash ]]; then
  source /data/ductcleanrob/install/setup.bash
fi
set -u

set -eo pipefail

PIDS=()
cleanup() {
  echo ""
  echo "[test_go_back] 停止发布..."
  for pid in "${PIDS[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
  echo "[test_go_back] 已退出"
}
trap cleanup EXIT INT TERM

echo "[test_go_back] 发布 ${DURATION}s @ ${RATE}Hz（Ctrl+C 提前结束）"
echo "  监控: ros2 topic echo /output/sbus/operation_mode"
echo "        ros2 topic echo /cmd_vel"
echo "        ros2 topic echo /car_clean_info"
echo ""

# 1. 一键返航 + 自动模式
ros2 topic pub -r "${RATE}" /robot/control/robot_control obstacle_dect_msgs/msg/RobotControl "{
  clean_area: {data: [9, 9, 9, 9]},
  debug: false,
  re_measurement: false,
  auto_mode: true,
  pause: false,
  query_confirm: false,
  go_back: true,
  header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''},
  arm_pitch_speed_set: 0.4,
  arm_yaw_speed_set: 0.25,
  forward_speed: 0.0,
  tao_m1_set: 0.04,
  tao_m2_min: 0.002,
  tao_m2_max: 0.01
}" &
PIDS+=($!)

# 2. 摆臂就位（否则 mode 1-3 不发 cmd_vel）
ros2 topic pub -r "${RATE}" arm_clean_info obstacle_dect_msgs/msg/ArmCleanInfo "{
  header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''},
  arm_clean_area: 3,
  arm_running_state: true,
  clean_single_area: 0,
  is_arm_facing_forward: true,
  rotation_counts: 0,
  arm_should_move: true,
  arm_restore_init: false
}" &
PIDS+=($!)

# 3. 机械臂已初始化（返航会跳过 init，但便于状态一致）
ros2 topic pub -r "${RATE}" /arm_clean_update obstacle_dect_msgs/msg/ArmCleanUpdate "{
  header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''},
  pipe_type: 2,
  task_status: 2,
  cleaning_status: {data: [9, 9, 9, 9, 9]},
  arm_init_finish: true
}" &
PIDS+=($!)

sleep "${DURATION}"
