# 地图避障重构 - 第一阶段快速指南

## 🎉 第一阶段已完成

完全去除 `operation_mode` 和 `robot_control` 依赖，实现纯几何的避障决策。

## 快速开始

### 1. 编译
```bash
cd /data/ductcleanrob

# 编译消息
colcon build --packages-select obstacle_dect_msgs --symlink-install
source install/setup.bash

# 编译节点
colcon build --packages-select obstacle_dect --symlink-install
source install/setup.bash
```

### 2. 启动新节点
```bash
ros2 launch obstacle_dect map_obstacle_unified.launch.py
```

### 3. 监控输出
```bash
# 新的避障决策消息
ros2 topic echo /avoidance/decision

# 兼容性消息（仍然发布）
ros2 topic echo /map/local_obstacles_info
```

## 核心改进

### ✅ 完全去除 operation_mode 依赖
- 不再订阅 `output/sbus/operation_mode`
- 决策完全基于几何评估
- 感知层不依赖控制层状态

### ✅ 完全去除 robot_control 依赖
- 不再订阅 `/robot/control/robot_control`
- 节点始终运行，始终输出决策
- 控制层决定是否采纳

### ✅ 始终计算左右两侧通行宽度
```
left_passable_width = left_min_dist - obstacle_y - safety_margin
right_passable_width = right_min_dist + obstacle_y + safety_margin
```

### ✅ 纯几何的推荐方向决策
```
左右都不可绕 → UTURN
只有左侧可绕 → LEFT
只有右侧可绕 → RIGHT
左右都可绕 → 选择更宽的一侧
```

## 新的消息格式

```yaml
# /avoidance/decision (AvoidanceDecision)
obstacle_detected: true
avoidance_active: true
uturn_required: false
obstacle_side: 1  # LEFT=1, RIGHT=2, MIXED=3
recommended_direction: 2  # LEFT=1, RIGHT=2, UTURN=3
obstacle_x: 0.5
obstacle_y: 0.1
obstacle_width: 0.3
left_passable_width: 0.6
right_passable_width: 0.3
left_passable: true
right_passable: false
```

## 与旧节点对比

| 特性 | 旧节点 | 新节点 |
|------|--------|--------|
| operation_mode 依赖 | ✗ 依赖 | ✅ 完全去除 |
| robot_control 依赖 | ✗ 依赖 | ✅ 完全去除 |
| 左右通行宽度 | ✗ 只算一侧 | ✅ 始终计算两侧 |
| 推荐方向 | ✗ 无 | ✅ 明确输出 |
| 运行模式 | ✗ 依赖外部控制 | ✅ 始终运行 |
| RTAB-Map 管理 | ✗ 混在一起 | ✅ 已移除 |

## 文档

- [第一阶段完成总结](docs/第一阶段完成总结.md)
- [第一阶段使用指南](docs/第一阶段使用指南.md)
- [第一阶段彻底简化说明](docs/第一阶段彻底简化说明.md)
- [原始草案](docs/地图避障重构与算法优化草案.md)

## 测试场景

### 场景1：左侧障碍
- 预期：`recommended_direction = RIGHT`

### 场景2：右侧障碍
- 预期：`recommended_direction = LEFT`

### 场景3：左右都可绕
- 预期：推荐更宽的一侧

### 场景4：左右都不可绕
- 预期：`uturn_required = true`, `recommended_direction = UTURN`

## 下一步

### 1. 功能测试
```bash
# 启动节点并测试各种场景
ros2 launch obstacle_dect map_obstacle_unified.launch.py
```

### 2. 集成 driving_control
修改 `driving_control` 以订阅 `/avoidance/decision`

### 3. RTAB-Map 管理
选择合适的方案管理 RTAB-Map 生命周期

## 回退方案

如需回退到旧节点：
```bash
# 停止新节点 (Ctrl+C)

# 启动旧节点
ros2 launch obstacle_dect map_obstacle_dect.launch.py &
ros2 launch obstacle_dect map_obstacle_avoiding.launch.py &
```

旧节点文件完整保留，随时可以回退。

## 问题反馈

如有问题，请查看：
- [第一阶段使用指南](docs/第一阶段使用指南.md) - 详细使用说明
- [第一阶段完成总结](docs/第一阶段完成总结.md) - 完整的改动说明

---

**状态：✅ 第一阶段完成，编译通过，等待功能测试**
