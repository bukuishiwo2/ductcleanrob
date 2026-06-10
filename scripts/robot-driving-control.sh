#!/bin/bash

# ========================================================
# ROS 2 Driving Control Launch Script for Systemd Service
# ========================================================
# 统一驾驶控制节点：单一 cmd_vel 出口，手动/对中/转向模式仲裁

# 确保 ROS 2 环境被正确 sourcing
source /opt/ros/humble/setup.bash
source /data/ductcleanrob/install/setup.bash

# 设置 ROS 2 日志目录，方便调试
export ROS_LOG_DIR="/var/log/ros2_robot_logs"
mkdir -p $ROS_LOG_DIR
export ROS_DOMAIN_ID=8

echo "Starting driving_control launch..." | tee -a $ROS_LOG_DIR/startup.log
echo "ROS_DOMAIN_ID: $ROS_DOMAIN_ID" | tee -a $ROS_LOG_DIR/startup.log
echo "Launch file: driving_control/driving_control_unified.launch.py" | tee -a $ROS_LOG_DIR/startup.log

# 使用 `exec` 确保 `ros2 launch` 为 PID 1，便于 systemd 管理
sleep 2s && exec ros2 launch driving_control driving_control_unified.launch.py
