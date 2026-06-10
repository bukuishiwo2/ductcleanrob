#!/bin/bash

# ========================================================
# ROS 2 Robot Launch Script for Systemd Service
# ========================================================
# ros2 开机启动脚本，别修改

# 确保 ROS 2 环境被正确 sourcing
# 根据你的 ROS 2 安装和工作空间路径进行调整
source /opt/ros/humble/setup.bash
source /data/ductcleanrob/install/setup.bash

# 设置 ROS 2 日志目录，方便调试
export ROS_LOG_DIR="/var/log/ros2_robot_logs"
mkdir -p $ROS_LOG_DIR
export ROS_DOMAIN_ID=8

echo "Starting ROS 2 robot launch file..." | tee -a $ROS_LOG_DIR/startup.log
echo "ROS_DOMAIN_ID: $ROS_DOMAIN_ID" | tee -a $ROS_LOG_DIR/startup.log
echo "Launch file: /data/ductcleanrob/src/rtabmap_ros/rtabmap_demos/launch/ductcleanrob/ductcleanrob_real_rgbd_scan_setup.launch.py" | tee -a $ROS_LOG_DIR/startup.log
# 执行 ROS 2 launch 命令
# 使用 `exec` 确保 `ros2 launch` 命令是 PID 1 的进程，这样 `systemd` 才能正确管理它。
# 将输出重定向到日志文件，方便调试
sleep 22s && exec ros2 launch rtabmap_demos ductcleanrob_real_rgbd_scan_setup.launch.py