#!/bin/bash
# 第一阶段重构测试脚本

set -e

echo "=========================================="
echo "地图避障重构 - 第一阶段测试"
echo "=========================================="

cd /data/ductcleanrob
source install/setup.bash

echo ""
echo "测试 1: 检查新消息是否生成..."
if ros2 interface show obstacle_dect_msgs/msg/AvoidanceDecision > /dev/null 2>&1; then
    echo "✅ AvoidanceDecision 消息已生成"
else
    echo "❌ AvoidanceDecision 消息未找到"
    exit 1
fi

echo ""
echo "测试 2: 检查新节点是否编译..."
if [ -f "install/obstacle_dect/lib/obstacle_dect/map_obstacle_unified" ]; then
    echo "✅ map_obstacle_unified 节点已编译"
else
    echo "❌ map_obstacle_unified 节点未找到"
    exit 1
fi

echo ""
echo "测试 3: 检查launch文件..."
if [ -f "install/obstacle_dect/share/obstacle_dect/launch/map_obstacle_unified.launch.py" ]; then
    echo "✅ launch文件已安装"
else
    echo "❌ launch文件未找到"
    exit 1
fi

echo ""
echo "=========================================="
echo "✅ 所有基础测试通过！"
echo "=========================================="
echo ""
echo "可以启动节点进行功能测试："
echo "  ros2 launch obstacle_dect map_obstacle_unified.launch.py"
echo ""
echo "监控新的避障决策消息："
echo "  ros2 topic echo /avoidance/decision"
echo ""
echo "监控兼容性消息："
echo "  ros2 topic echo /map/local_obstacles_info"
echo "  ros2 topic echo /map_obstacle_dect/front_obstacles_point"
echo ""
