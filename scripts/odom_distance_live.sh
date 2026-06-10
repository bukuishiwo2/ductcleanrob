#!/bin/bash
# 实时记录轮式 / VO / 降权 单程移动距离（米）
# 用法: ./scripts/odom_distance_live.sh [秒数，省略则一直运行]
#
# 降权距离来自 odom_sanitizer 发布的 /odom_vo_healthy、/odom_wheel_healthy。
# 默认会旁路启动 sanitizer；若已单独启动或不需要降权对比，可设：
#   SKIP_ODOM_SANITIZER=1 ./scripts/odom_distance_live.sh

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

# ROS/colcon 的 setup 脚本会引用未初始化的变量，source 时暂时关闭 nounset
set +u
if [ -f "${WS_ROOT}/install/setup.bash" ]; then
  # shellcheck source=/dev/null
  source "${WS_ROOT}/install/setup.bash"
elif [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck source=/dev/null
  source /opt/ros/humble/setup.bash
fi
set -u

# 与 systemd 机器人服务一致（start-robot.sh / robot-slam.sh 等均为 8）
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-8}"

SAN_PID=""
cleanup() {
  if [ -n "${SAN_PID}" ]; then
    kill "${SAN_PID}" 2>/dev/null || true
    wait "${SAN_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if [ "${SKIP_ODOM_SANITIZER:-0}" != "1" ]; then
  if ros2 pkg prefix odom_sanitizer >/dev/null 2>&1; then
    echo "[odom_distance_live] 旁路启动 odom_sanitizer -> /odom_vo_healthy / /odom_wheel_healthy"
    ros2 run odom_sanitizer odom_sanitizer_node --ros-args \
      -p imu_topic:=/imu/data \
      -p wheel_raw_topic:=/mecanum_odometry \
      -p vo_raw_topic:=/rtabmap/odom \
      -p cmd_vel_topic:=/cmd_vel &
    SAN_PID=$!
    sleep 1
  else
    echo "[odom_distance_live] 警告: 未找到 odom_sanitizer 包，降权距离将为 0。请先 colcon build --packages-select odom_sanitizer"
  fi
else
  echo "[odom_distance_live] SKIP_ODOM_SANITIZER=1，不启动 sanitizer（需自行发布降权话题）"
fi

echo "[odom_distance_live] ROS_DOMAIN_ID=${ROS_DOMAIN_ID}（须与 robot-start 一致，否则看不到轮式话题）"

SEC="${1:-}"
if [ -n "${SEC}" ]; then
  exec python3 "${SCRIPT_DIR}/odom_distance_report.py" --live "${SEC}"
else
  exec python3 "${SCRIPT_DIR}/odom_distance_report.py" --live
fi
