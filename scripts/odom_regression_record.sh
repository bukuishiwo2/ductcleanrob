#!/bin/bash
# 里程相关改动后的回归录包脚本
# 用法: ./scripts/odom_regression_record.sh [输出目录]
#
# 录包完成后用 odom_regression_check.sh 分析:
#   ./scripts/odom_regression_check.sh --bag <bag目录>

set -euo pipefail

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [ -f "${WS_ROOT}/install/setup.bash" ]; then
    # shellcheck source=/dev/null
    source "${WS_ROOT}/install/setup.bash"
elif [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck source=/dev/null
    source /opt/ros/humble/setup.bash
else
    echo -e "${RED}未找到 ROS 2 环境，请先 source install/setup.bash${NC}"
    exit 1
fi

OUTPUT_DIR="${1:-${WS_ROOT}/regression_bags/odom_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "${OUTPUT_DIR}"

TOPICS=(
    /grid_prob_map
    /rtabmap/odom
    /mecanum_odometry
    /map/local_obstacles_info
    /depth/depression_obstacle_point
    /cmd_vel
    /rosout
    /tf
    /tf_static
)

echo "=========================================="
echo "里程回归录包"
echo "=========================================="
echo ""
echo "输出目录: ${OUTPUT_DIR}"
echo ""
echo "将录制以下话题（按 plan 5.3 回归清单）:"
for t in "${TOPICS[@]}"; do
    echo "  - ${t}"
done
echo ""
echo -e "${YELLOW}请在机器人上复现空洞避障场景，完成后按 Ctrl+C 停止录包。${NC}"
echo ""

MISSING=()
for t in "${TOPICS[@]}"; do
    if ! ros2 topic info "${t}" &>/dev/null; then
        MISSING+=("${t}")
    fi
done

if [ ${#MISSING[@]} -gt 0 ]; then
    echo -e "${YELLOW}警告: 以下话题当前不存在，录包时会被跳过:${NC}"
    for t in "${MISSING[@]}"; do
        echo "  - ${t}"
    done
    echo ""
fi

ACTIVE_TOPICS=()
for t in "${TOPICS[@]}"; do
    if ros2 topic info "${t}" &>/dev/null; then
        ACTIVE_TOPICS+=("${t}")
    fi
done

if [ ${#ACTIVE_TOPICS[@]} -eq 0 ]; then
    echo -e "${RED}没有可录制的话题，请先启动机器人相关节点。${NC}"
    exit 1
fi

echo -e "${GREEN}开始录包...${NC}"
ros2 bag record -o "${OUTPUT_DIR}" "${ACTIVE_TOPICS[@]}"

echo ""
echo -e "${GREEN}录包已保存: ${OUTPUT_DIR}${NC}"
echo "分析命令:"
echo "  ${SCRIPT_DIR}/odom_regression_check.sh --bag ${OUTPUT_DIR}"
