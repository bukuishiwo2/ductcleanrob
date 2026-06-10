#!/bin/bash
# 里程改动后避障链路四项回归检查（wrapper）
#
# 用法:
#   实时监听（演示/场测时）:
#     ./scripts/odom_regression_check.sh --live 120
#
#   分析录包:
#     ./scripts/odom_regression_record.sh          # 先录包
#     ./scripts/odom_regression_check.sh --bag regression_bags/odom_YYYYMMDD_HHMMSS
#
#   附加日志（rosout 未录进 bag 时）:
#     ./scripts/odom_regression_check.sh --bag ... --log /path/to/driving_control.log

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [ -f "${WS_ROOT}/install/setup.bash" ]; then
    # shellcheck source=/dev/null
    source "${WS_ROOT}/install/setup.bash"
elif [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck source=/dev/null
    source /opt/ros/humble/setup.bash
else
    echo "未找到 ROS 2 环境，请先 source install/setup.bash"
    exit 1
fi

exec python3 "${SCRIPT_DIR}/odom_regression_check.py" "$@"
