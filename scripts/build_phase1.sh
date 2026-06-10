#!/bin/bash
# 第一阶段重构编译脚本

set -e

echo "=========================================="
echo "地图避障重构 - 第一阶段编译"
echo "=========================================="

cd /data/ductcleanrob

echo ""
echo "步骤 1/3: 编译消息包 (obstacle_dect_msgs)..."
colcon build --packages-select obstacle_dect_msgs --symlink-install

echo ""
echo "步骤 2/3: Source 消息包..."
source install/setup.bash

echo ""
echo "步骤 3/3: 编译节点包 (obstacle_dect)..."
colcon build --packages-select obstacle_dect --symlink-install

echo ""
echo "=========================================="
echo "✅ 编译完成！"
echo "=========================================="
echo ""
echo "下一步："
echo "1. source install/setup.bash"
echo "2. ros2 launch obstacle_dect map_obstacle_unified.launch.py"
echo ""
echo "或者运行测试："
echo "  ./scripts/test_phase1.sh"
echo ""
