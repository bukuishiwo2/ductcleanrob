#!/bin/bash
# 避障检测诊断脚本
# 用于排查 map_obstacle_unified 节点为什么没有检测到障碍物

echo "=========================================="
echo "避障检测诊断脚本"
echo "=========================================="
echo ""

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# 1. 检查节点是否运行
echo "1. 检查节点是否运行..."
if ros2 node list | grep -q "map_obstacle_unified"; then
    echo -e "${GREEN}✓ map_obstacle_unified_node 正在运行${NC}"
else
    echo -e "${RED}✗ map_obstacle_unified_node 未运行${NC}"
    echo "  请先启动节点: ros2 launch obstacle_dect laser_warning.launch.py"
    exit 1
fi
echo ""

# 2. 检查输入话题
echo "2. 检查输入话题..."

echo "  2.1 检查地图话题 /grid_prob_map"
if ros2 topic info /grid_prob_map &>/dev/null; then
    echo -e "    ${GREEN}✓ 话题存在${NC}"
    echo "    发布频率:"
    timeout 3 ros2 topic hz /grid_prob_map 2>/dev/null || echo -e "    ${YELLOW}⚠ 无法获取频率（可能发布较慢）${NC}"
    echo "    最新消息:"
    timeout 2 ros2 topic echo /grid_prob_map --once 2>/dev/null | head -20 || echo -e "    ${RED}✗ 无法接收消息${NC}"
else
    echo -e "    ${RED}✗ 话题不存在${NC}"
fi
echo ""

echo "  2.2 检查里程计话题 /rtabmap/odom"
if ros2 topic info /rtabmap/odom &>/dev/null; then
    echo -e "    ${GREEN}✓ 话题存在${NC}"
    echo "    发布频率:"
    timeout 3 ros2 topic hz /rtabmap/odom 2>/dev/null || echo -e "    ${YELLOW}⚠ 无法获取频率${NC}"
    echo "    最新位置:"
    timeout 2 ros2 topic echo /rtabmap/odom/pose/pose/position --once 2>/dev/null || echo -e "    ${RED}✗ 无法接收消息${NC}"
else
    echo -e "    ${RED}✗ 话题不存在${NC}"
fi
echo ""

echo "  2.3 检查侧向距离话题 /sidesObsMinDist"
if ros2 topic info /sidesObsMinDist &>/dev/null; then
    echo -e "    ${GREEN}✓ 话题存在${NC}"
    echo "    发布频率:"
    timeout 3 ros2 topic hz /sidesObsMinDist 2>/dev/null || echo -e "    ${YELLOW}⚠ 无法获取频率${NC}"
    echo "    最新数据:"
    timeout 2 ros2 topic echo /sidesObsMinDist --once 2>/dev/null || echo -e "    ${RED}✗ 无法接收消息${NC}"
else
    echo -e "    ${RED}✗ 话题不存在${NC}"
fi
echo ""

# 3. 检查 TF 变换
echo "3. 检查 TF 变换..."
echo "  3.1 检查 map -> base_footprint"
if timeout 2 ros2 run tf2_ros tf2_echo map base_footprint 2>/dev/null | head -10; then
    echo -e "    ${GREEN}✓ TF 变换正常${NC}"
else
    echo -e "    ${RED}✗ TF 变换失败${NC}"
    echo "    可能原因: RTAB-Map 未启动或 TF 树不完整"
fi
echo ""

# 4. 检查输出话题
echo "4. 检查输出话题..."
echo "  4.1 检查避障决策话题 /avoidance/decision"
if ros2 topic info /avoidance/decision &>/dev/null; then
    echo -e "    ${GREEN}✓ 话题存在${NC}"
    echo "    发布频率:"
    timeout 3 ros2 topic hz /avoidance/decision 2>/dev/null || echo -e "    ${YELLOW}⚠ 无法获取频率${NC}"
    echo "    最新决策:"
    timeout 2 ros2 topic echo /avoidance/decision --once 2>/dev/null || echo -e "    ${RED}✗ 无法接收消息${NC}"
else
    echo -e "    ${RED}✗ 话题不存在${NC}"
fi
echo ""

# 5. 检查节点日志
echo "5. 检查节点日志（最近 20 条）..."
echo "  查找关键信息:"
timeout 5 ros2 topic echo /rosout 2>/dev/null | grep -A 2 "map_obstacle_unified" | head -20 || echo -e "  ${YELLOW}⚠ 无法获取日志${NC}"
echo ""

# 6. 检查参数
echo "6. 检查节点参数..."
ros2 param list /map_obstacle_unified_node 2>/dev/null | head -20 || echo -e "${RED}✗ 无法获取参数列表${NC}"
echo ""

echo "  关键参数值:"
echo "    min_dist: $(ros2 param get /map_obstacle_unified_node min_dist 2>/dev/null || echo '无法获取')"
echo "    rect_length: $(ros2 param get /map_obstacle_unified_node rect_length 2>/dev/null || echo '无法获取')"
echo "    occ_thresh: $(ros2 param get /map_obstacle_unified_node occ_thresh 2>/dev/null || echo '无法获取')"
echo ""

# 7. 总结和建议
echo "=========================================="
echo "诊断总结"
echo "=========================================="
echo ""
echo "请检查以上输出，重点关注："
echo "  1. 所有输入话题是否正常发布"
echo "  2. TF 变换是否正常"
echo "  3. 地图数据是否包含障碍物信息"
echo "  4. 节点日志中是否有错误或警告"
echo ""
echo "如果地图数据正常但仍未检测到障碍物，请提供："
echo "  - ros2 topic echo /grid_prob_map --once > map_data.txt"
echo "  - ros2 topic echo /rtabmap/odom --once > odom_data.txt"
echo "  - ros2 topic echo /sidesObsMinDist --once > sides_data.txt"
echo ""
