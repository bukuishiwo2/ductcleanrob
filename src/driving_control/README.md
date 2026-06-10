# driving_control

统一驾驶控制包：**单一节点** `driving_control_node` 作为唯一入口，内部按 `operation_mode` 调度三块纯逻辑模块，**单一 cmd_vel 出口**。

## 结构说明

```
driving_control/
├── src/
│   ├── driving_control_node.cpp   # 唯一带 main，仅做订阅/发布与调度
│   ├── operation_mode_module.cpp  # 操作模式逻辑（0/1/2/3/5）
│   ├── turn_in_place_module.cpp   # 原地 180° 转向逻辑
│   ├── center_alignment_module.cpp# 对中巡线逻辑（左/中/右）
│   ├── operation_mode_process.cpp      # 以下不参与构建，见下方说明
│   ├── turn_in_place_node.cpp
│   ├── center_alignment_node.cpp
│   ├── center_alignment_mecanum_forward_no_stop.cpp
│   └── autonomous_move_mecanum.cpp
├── include/driving_control/
│   ├── driving_control_common.hpp # SharedState、CleaningTask
│   ├── driving_control_node.hpp
│   ├── operation_mode_module.hpp
│   ├── turn_in_place_module.hpp
│   └── center_alignment_module.hpp
├── config/
│   └── driving_control_params.yaml # driving_control_node 与 legacy 节点参数
├── launch/
│   ├── driving_control_unified.launch.py  # 推荐：仅启动 driving_control_node
│   ├── turn.launch.py                      # 已废弃（原多节点）
│   ├── center_alignment.launch.py          # 已废弃
│   └── center_alignment_mecanum.launch.py  # 已废弃
└── README.md
```

- **节点**：只负责 ROS 订阅/发布、定时器、服务，以及按 `state_.operation_mode` 调用对应模块并发布唯一 `cmd_vel`。
- **模块**：无 ROS 依赖，仅依赖 `SharedState` 与参数，便于单测与复用。

**为何上述 5 个 .cpp 不参与构建？** 它们原是独立节点（各自带 `main`、自建 pub/sub），会与统一节点同时发 `cmd_vel`，造成多源竞争。重构时已把逻辑抽到 `operation_mode_module` / `turn_in_place_module` / `center_alignment_module`，并由 `driving_control_node` 的 `main` 统一调度、只发布一路 `cmd_vel`。这 5 个文件的 `main` 已去掉，且未加入 `CMakeLists.txt` 的 `add_executable`，因此不会被编译；保留在仓库里仅作对照或回溯用。

## 运行

```bash
ros2 run driving_control driving_control_node
# 或
ros2 launch driving_control driving_control_unified.launch.py
```

## 参数

见 `config/driving_control_params.yaml` 中 `driving_control_node` 的 `ros__parameters`。未配置时使用代码内默认值。


```
# 本次会话启动/停止/状态
sudo systemctl start robot-driving-control.service
sudo systemctl stop robot-driving-control.service
sudo systemctl status robot-driving-control.service
# 看日志
journalctl -u robot-driving-control.service -f
```