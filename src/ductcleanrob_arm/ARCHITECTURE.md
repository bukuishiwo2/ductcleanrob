# ductcleanrob_arm 功能包架构梳理

## 一、总体架构概览

`ductcleanrob_arm` 是机械臂控制 ROS2 包，采用经典三层架构：

1. 硬件层 (Hardware): CAN 总线 + 电机驱动适配
2. 算法层 (Algorithm): 运动学、碰撞/限位安全检测
3. 业务层 (Logic): 手动/自动任务状态机
4. 通信层 (ROS2): 消息订阅、发布、参数加载
5. 数据黑板 (Core): 全局状态与机器臂状态

主流程由 `DuctArmNode` 启动：初始化各模块 -> 轮询控制循环 -> 硬件状态读取 -> 逻辑调度 -> ROS topic 发布。

---

## 二、目录说明

### 根目录
- `CMakeLists.txt`: 构建、依赖、可执行文件与安装规则。
- `package.xml`: ROS2 package 声明及依赖。
- `launch/ductcleanrob_arm.launch.py`: 通过配置参数启动 `ductcleanrob_arm_node`。
- `config/params.yaml`: ROS2 参数。主要 `max_velocity` 等可扩展参数。
- `src/ros2/ductcleanrob_arm_node.cpp`: 入口函数、模块组装、主控制循环、切换手动/自动/掉头覆盖流程。
- 单元测试代码：`test_canbus.cpp`, `test_damiao.cpp`。

### include/ 头文件

- `include/core/`: 系统上下文/状态黑板
  - `system_context.hpp`: 统一 `PerceptionData`、`ChassisData`、`CommandData`、`TaskProcessData`，线程安全读写。
  - `arm_state.hpp`: 机械臂 3 个关节实际/目标状态管理 + 错误标志。

- `include/hardware/`: CAN + 电机驱动接口
  - `canbus_manager.hpp`: 抽象 `MotorBase`，SocketCAN 收发、ID 路由、接收线程。
  - `motor_damiao.hpp`: 达妙电机协议实现（DM 系列，支持 POS/SPEED/POS_FORCE 等）。
  - `motor_acmemach.hpp`: Acmemach 电机协议实现 (在源码是 `acmemach`, 与 `damiao` 配合)。

- `include/algorithm/`: 算法实现与安全检测
  - `kinematics.hpp`: 正/逆运动学、墙面跟踪、目标姿态计算。
  - `safety_monitor.hpp`: 扭矩过载、限位/滞停检测（滑动窗口）。

- `include/logic/`: 业务状态机与控制策略
  - `manual_controller.hpp`: 手动模式 P/V 控制、边沿检测、保限。
  - `auto_controller.hpp`: 自动状态机（IDLE/INIT/TASK/WALL_TRACKING/U_TURN 等），包含钯矩自适应限幅、脱困逻辑、UI 状态生成。

- `include/ros2/`: ROS2 通信适配层
  - `ros_communicator.hpp`: 订阅 UI/传感/里程计消息，发布 `joint_states`, `arm_clean_info`, `arm_clean_update` 等。
  - `ductcleanrob_arm_node.hpp`: Node 类定义，模块组合与控制函数声明。

### src/ 源文件
- `src/hardware/*`: `canbus_manager.cpp`, `motor_damiao.cpp`, `motor_acmemach.cpp`。
- `src/algorithm/*`: `kinematics.cpp`, `safety_monitor.cpp`。
- `src/logic/*`: `manual_controller.cpp`, `auto_controller.cpp`。
- `src/ros2/*`: `ductcleanrob_arm_node.cpp`, `ros_communicator.cpp`。

---

## 三、模块功能与依赖关系

1. `DuctArmNode`
   - 持有并初始化核心对象：`SystemContext`, `ArmStateManager`, `RosCommunicator`。
   - 启动 CAN 硬件 `CanBusManager`, 使能电机 `damiao::Motor_Control`、`acmemach::Motor`。
   - 执行开机 homing。
   - 100Hz 计时器控制 `control_loop()`。

2. `CanBusManager`
   - SocketCAN 封装 (send/receive, extended frame)。
   - ID -> 电机对象映射，收到 CAN 帧分发 `MotorBase::parseFeedback`。

3. `damiao::Motor` 和 `acmemach::Motor`
   - 解析反馈、保存当前关节状态（位置/速度/力矩）。
   - 提供动作命令如 `control_pos_force` / `move_up` / `move_down` 等。

4. `AutoController` / `ManualController`
   - `AutoController`：复杂状态机，结合 `Kinematics`, `SafetyMonitor`, 系统上下文输入生成目标位置/输出；设置 `ArmStateManager` 目标值。
   - `ManualController`：直接根据遥控命令计算 M1/M2 目标并下发。

5. `RosCommunicator`
   - 订阅底盘/传感/UI 控制命令。
   - 发布关节状态与业务消息（供导航、UI 反馈）。

6. `系统上下文 (SystemContext)`
   - 原则：状态隔离 + 线程安全读写。
   - 各模块共享 `sys_ctx_`，避免直接对象耦合。

7. `ArmStateManager`
   - 保存真实 + 目标关节，再由控制器/发布层读写。

---

## 四、启动流程简述

1. `ros2 launch ductcleanrob_arm ductcleanrob_arm.launch.py`
2. `DuctArmNode` 创建，`CanBusManager` 连接 `can1`。
3. `m1/m2/acme` 电机初始化，开启 CAN 接收线程。
4. 开机 homing（位置到 0/25 度、复位中空电机）。
5. 进入 100Hz 控制循环：
   - 硬件读取 -> 更新 `ArmStateManager`
   - `sys_ctx_` 读取当前底盘/指令状态
   - 根据 `cmd.is_auto_mode` 切换手动/自动逻辑
   - 发电机控制指令
   - ROS 发布 100Hz/50Hz 话题

---

## 五、建议补充

- `package.xml` 中当前依赖描述简单，可补 `obstacle_dect_msgs`、`geometry_msgs`、`nav_msgs` 等（`CMakeLists`已用）。
- 可以补一个 `README.md` 包含编译运行、节点话题说明。
- 可考虑在 `config/params.yaml` 添加更多参数项并在代码读取。

---

## 六、保存地

已在 `src/ductcleanrob_arm/ARCHITECTURE.md` 保存架构梳理（本文件）。

---

## 七、关键文件一览

- `src/ros2/ductcleanrob_arm_node.cpp`
- `src/ros2/ros_communicator.cpp`
- `src/hardware/canbus_manager.cpp`, `motor_damiao.cpp`, `motor_acmemach.cpp`
- `src/logic/auto_controller.cpp`, `manual_controller.cpp`
- `include/core/system_context.hpp`, `arm_state.hpp`
- `include/algorithm/kinematics.hpp`, `safety_monitor.hpp`
- `include/ros2/ros_communicator.hpp`, `ductcleanrob_arm_node.hpp`

---

> 你现在可以直接打开 `ARCHITECTURE.md`，它已经在功能包根目录并包含了完整梳理。