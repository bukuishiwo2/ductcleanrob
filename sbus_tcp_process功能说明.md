# sbus_tcp_process 功能包详细说明

## 📋 概述

`sbus_tcp_process` 是一个ROS2功能包，负责处理机器人的遥控通信和控制指令。它包含两大核心功能：
1. **SBUS遥控协议处理**：解析Futaba SBUS串口数据，实现遥控器对机器人的远程控制
2. **TCP通信处理**：接收来自APP的TCP数据，处理JSON格式的控制指令

---

## 🎯 核心节点功能

### 1. tcp_data_node (TCP数据接收节点)

**节点名称**: `tcp_data_node`  
**源码位置**: `src/sbus_tcp_process/src/tcp_data_node.cpp`

**功能说明**:
- 作为TCP服务器，监听指定端口（默认8888）
- 接收来自移动端APP的JSON格式控制数据
- 验证JSON数据格式（必须包含timestamp、type、data字段）
- 支持的数据类型：`robot_status`、`driver_status`
- 将有效的JSON数据发布到 `/tcp` 话题

**发布话题**:
- `/tcp` (std_msgs/String) - 原始TCP接收的JSON字符串

**典型应用场景**:
- APP远程控制机器人
- 接收机器人状态查询指令
- 接收清洁任务配置

---

### 2. robot_control (机器人控制指令处理节点)

**节点名称**: `robot_control`  
**源码位置**: `src/sbus_tcp_process/src/robot_control.cpp`

**功能说明**:
- 核心控制逻辑节点，处理来自TCP和SBUS的控制指令
- 解析JSON控制指令并转换为ROS消息
- 管理机器人的各种控制模式和状态
- 控制外设（灯光、风扇、刷头等）通过串口继电器

**订阅话题**:
- `/tcp` (std_msgs/String) - TCP接收的JSON控制指令
- `/sbus` (sbus_tcp_process/msg/Sbus) - SBUS遥控器数据
- `/turn_in_place` (std_msgs/Bool) - 原地调头指令
- `/turn_info` (obstacle_dect_msgs/msg/TurnInfo) - 调头状态信息

**发布话题**:
- `/robot/control/robot_control` (obstacle_dect_msgs/msg/RobotControl) - 机器人控制指令（包含自动模式、暂停、调试等）
- `/output/sbus/cmd_speed_gear` (std_msgs/Int32) - 速度档位（1=低速，2=中速，3=高速）
- `/output/sbus/cmd_line_patrol_enable_mode` (std_msgs/Bool) - 巡线模式使能
- `/robot/control/operation_mode` (std_msgs/Int32) - 运行模式
- `/cmd_light` (std_msgs/Bool) - 灯光控制
- `/cmd_fan` (std_msgs/Bool) - 风扇控制
- `/cmd_brush_head` (std_msgs/Bool) - 刷头控制
- `/sides_distance` (std_msgs/Int32) - 两侧距离设置
- `/slambutton` (std_msgs/Bool) - SLAM按钮状态

**控制功能**:
1. **模式切换**: 自动/手动模式切换
2. **速度档位**: 三档速度控制（低速/中速/高速）
3. **巡线模式**: 左中右三种巡线模式
4. **外设控制**: 灯光、风扇、刷头的开关控制
5. **调头控制**: U型调头指令处理
6. **暂停/恢复**: 任务暂停和恢复

**SBUS通道映射**:
- 通道4: 速度档位
- 通道6: U型调头
- 通道8: 巡线模式选择
- 通道11: 巡线模式使能
- 通道13: 风扇控制
- 通道14: 灯光控制

---

### 3. sbus_serial (SBUS串口通信节点)

**节点名称**: `sbus_serial`  
**源码位置**: `src/sbus_tcp_process/src/sbus_serial_node.cpp`

**功能说明**:
- 从串口读取SBUS协议数据（Futaba遥控器接收机）
- 解析SBUS帧，提取16个通道的数值
- 将原始通道值映射到0-255范围
- 发布标准化的SBUS消息

**发布话题**:
- `/sbus` (sbus_tcp_process/msg/Sbus) - 包含16个通道的映射值

**参数配置**:
- `port`: 串口设备路径（如 `/dev/ttyUSB0`）
- `min_value`: SBUS最小值（默认172）
- `max_value`: SBUS最大值（默认1811）

---

### 4. sbus_cmd_vel (速度转换节点)

**节点名称**: `sbus_cmd_vel`  
**源码位置**: `src/sbus_tcp_process/src/sbus_cmd_vel_node.cpp`

**功能说明**:
- 将SBUS通道值转换为机器人速度命令
- 支持前后、左右、旋转三个自由度控制
- 支持死区设置，避免摇杆漂移

**订阅话题**:
- `/sbus` (sbus_tcp_process/msg/Sbus)

**发布话题**:
- `/output/sbus/cmd_vel` (geometry_msgs/Twist) - 速度命令

**通道映射**:
- 通道1 (索引0): 旋转控制 (angular.z)
- 通道2 (索引1): 前后控制 (linear.x)
- 通道16 (索引15): 左右控制 (linear.y) - 麦克纳姆轮

**参数配置**:
- `minSpeed` / `maxSpeed`: 线速度范围（m/s）
- `minTurn` / `maxTurn`: 角速度范围（rad/s）
- `deadband`: 死区大小

---

### 5. sbus_channel_publisher (SBUS通道发布节点)

**节点名称**: `sbus_channel_publisher`  
**源码位置**: `src/sbus_tcp_process/src/sbus_channel_publisher_node.cpp`

**功能说明**:
- 将SBUS的16个通道分别发布为独立话题
- 方便其他节点订阅特定通道的数据
- 用于调试和监控遥控器状态

**订阅话题**:
- `/sbus` (sbus_tcp_process/msg/Sbus)

**发布话题**:
- `/sbus/channel_0` ~ `/sbus/channel_15` (std_msgs/Int32) - 各通道独立话题

---

### 6. ptz_node (云台控制节点)

**节点名称**: `ptz`  
**源码位置**: `src/sbus_tcp_process/src/ptz_node.cpp`

**功能说明**:
- 通过UDP协议与云台和图传设备通信
- 查询云台状态、变焦倍数、图传信号强度
- 实时发布云台和图传状态信息

**发布话题**:
- `/ptz_state` (std_msgs/Bool) - 云台状态（true=正常）
- `/zoom_value` (std_msgs/Float32) - 变焦倍数（如2.5x）
- `/signal_strength` (std_msgs/Int32) - 图传信号强度（0-100）

**通信配置**:
- 云台IP: 192.168.144.25:37260
- 图传IP: 192.168.144.20:19856
- 本地端口: 9880
- 更新频率: 10Hz

**查询指令**:
- 云台状态查询: `55 66 01 00 00 00 00 0A 0F 75`
- 变焦倍数查询: `55 66 01 00 00 00 00 18 7C 47`
- 信号强度查询: `55 66 01 00 00 00 00 44 05 DC`

---

### 7. app_alive_check_node (APP心跳检测节点)

**节点名称**: `app_alive_check_node`  
**源码位置**: `src/sbus_tcp_process/src/app_alive_check.cpp`

**功能说明**:
- 监控APP与机器人的TCP连接状态
- 检测TCP数据接收超时
- 发布连接状态，用于故障诊断

**订阅话题**:
- `/tcp` (std_msgs/String) - TCP接收数据

**发布话题**:
- `/app_alive` (std_msgs/Int8) - 连接状态
  - 1: 初始状态（未收到数据）
  - 2: 连接正常
  - 3: 连接断开（超时）

**超时设置**: 默认5秒无数据则判定为断开

---

### 8. sbus_monitor_node (SBUS监控节点)

**节点名称**: `sbus_monitor_node`  
**源码位置**: `src/sbus_tcp_process/src/sbus_monitor.cpp`

**功能说明**:
- 监控SBUS信号质量和接收状态
- 检测遥控器失联
- 发布SBUS健康状态

**订阅话题**:
- `/sbus` (sbus_tcp_process/msg/Sbus)

**发布话题**:
- `/sbus_status` (std_msgs/Bool) - SBUS信号状态

---

### 9. robot_second_control (副遥控器控制节点)

**节点名称**: `robot_second_control`  
**源码位置**: `src/sbus_tcp_process/src/second_remote_control.cpp`

**功能说明**:
- 处理第二个遥控器的控制指令
- 用于多人协同操作场景
- 支持权限管理和优先级控制

---

## 🔄 数据流向

```
┌─────────────────────────────────────────────────────────────┐
│                     遥控通信数据流                            │
└─────────────────────────────────────────────────────────────┘

移动端APP (JSON)
    │
    ├─ TCP连接 ──→ tcp_data_node ──→ /tcp (String)
    │                                    │
    │                                    ↓
    │                              robot_control
    │                                    │
    │                                    ├──→ /robot/control/robot_control
    │                                    ├──→ /cmd_light
    │                                    ├──→ /cmd_fan
    │                                    └──→ /output/sbus/cmd_speed_gear
    │
    └─ 心跳检测 ──→ app_alive_check_node ──→ /app_alive

遥控器接收机 (SBUS)
    │
    ├─ 串口 ──→ sbus_serial ──→ /sbus (Sbus)
    │                              │
    │                              ├──→ sbus_cmd_vel ──→ /output/sbus/cmd_vel
    │                              ├──→ sbus_channel_publisher ──→ /sbus/channel_*
    │                              ├──→ robot_control (处理按钮和开关)
    │                              └──→ sbus_monitor_node ──→ /sbus_status

云台设备 (UDP)
    │
    └─ UDP ←→ ptz_node ──→ /ptz_state, /zoom_value, /signal_strength
```

---

## 📊 控制指令示例

### TCP JSON控制指令格式

```json
{
  "timestamp": 1678901234567,
  "type": "robot_status",
  "data": {
    "auto_mode": true,
    "pause": false,
    "speed_gear": 2,
    "light": true,
    "fan": false,
    "line_patrol_mode": 1,
    "debug": false
  }
}
```

### SBUS通道功能映射表

| 通道号 | 索引 | 功能 | 值范围 | 说明 |
|--------|------|------|--------|------|
| 1 | 0 | 旋转控制 | 15-239 | 左右旋转 |
| 2 | 1 | 前后控制 | 15-239 | 前进后退 |
| 5 | 4 | 速度档位 | 15/127/239 | 低/中/高速 |
| 7 | 6 | U型调头 | 15/239 | 触发调头 |
| 9 | 8 | 巡线模式 | 15/127/239 | 左/中/右 |
| 12 | 11 | 巡线使能 | 15/239 | 开启/关闭 |
| 14 | 13 | 风扇控制 | 15/239 | 开/关 |
| 15 | 14 | 灯光控制 | 15/239 | 开/关 |
| 16 | 15 | 左右控制 | 15-239 | 麦轮左右移动 |

---

## 🛠️ 配置文件

**参数配置文件**: `src/sbus_tcp_process/config/sbus_tcp_process_params.yaml`

```yaml
sbus_serial:
  ros__parameters:
    port: "/dev/ttyUSB_sbus"
    min_value: 172
    max_value: 1811

sbus_cmd_vel:
  ros__parameters:
    minSpeed: -0.8
    maxSpeed: 0.8
    minTurn: -1.5
    maxTurn: 1.5
    deadband: 0.05

robot_control:
  ros__parameters:
    light_relay_port: "/dev/ttyUSB_Relay"
    baudrate: 115200
```

---

## 🚀 启动方式

### 单独启动节点

```bash
# 启动TCP数据接收
ros2 run sbus_tcp_process tcp_data_node

# 启动SBUS串口通信
ros2 run sbus_tcp_process sbus_serial

# 启动速度转换
ros2 run sbus_tcp_process sbus_cmd_vel

# 启动机器人控制
ros2 run sbus_tcp_process robot_control

# 启动云台控制
ros2 run sbus_tcp_process ptz_node
```

### 使用Launch文件启动

```bash
# 启动完整的SBUS和TCP通信系统
ros2 launch sbus_tcp_process sbus_tcp_bringup.launch.py
```

---

## 📝 重要说明

### 1. 串口设备绑定

为了避免USB设备路径变化，使用udev规则绑定设备：

```bash
# /etc/udev/rules.d/99-usb-serial.rules
SUBSYSTEM=="tty", KERNELS=="1-2.1", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="ttyUSB_sbus"
SUBSYSTEM=="tty", KERNELS=="1-2.4", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="ttyUSB_Relay"
```

### 2. 控制优先级

- TCP控制（APP）优先级 > SBUS控制（遥控器）
- 自动模式下，部分手动控制会被屏蔽
- 紧急停止始终有效

### 3. 安全机制

- SBUS信号丢失检测
- TCP连接超时检测
- 速度限制和死区保护
- 外设控制防抖动

---

## 🔧 调试工具

### 查看SBUS原始数据

```bash
ros2 topic echo /sbus
```

### 查看速度命令

```bash
ros2 topic echo /output/sbus/cmd_vel
```

### 查看TCP接收数据

```bash
ros2 topic echo /tcp
```

### 查看云台状态

```bash
ros2 topic echo /ptz_state
ros2 topic echo /zoom_value
ros2 topic echo /signal_strength
```

---

**文档生成时间**: 2026-04-09  
**适用版本**: ROS2 Humble
