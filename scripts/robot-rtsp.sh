#!/bin/bash

# ========================================================
# ROS 2 Robot Launch Script for Systemd Service
# ========================================================
# ros2 开机启动脚本，别修改

# 设置 XDG_RUNTIME_DIR 环境变量（修复录像问题）
export XDG_RUNTIME_DIR=/run/user/0
mkdir -p $XDG_RUNTIME_DIR
chmod 700 $XDG_RUNTIME_DIR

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
echo "Launch file: /data/ductcleanrob/src/image2rtsp/launch/image2rtsp.launch.py" | tee -a $ROS_LOG_DIR/startup.log

# 执行 ROS 2 launch 命令
# 使用 `exec` 确保 `ros2 launch` 命令是 PID 1 的进程，这样 `systemd` 才能正确管理它。
# 将输出重定向到日志文件，方便调试

echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor

# 检查 v4l2-ctl 命令是否存在
if ! command -v v4l2-ctl &> /dev/null; then
    echo "v4l2-ctl 命令不存在，正在安装 v4l-utils..."
    sudo apt update && sudo apt install -y v4l-utils
    
    # 检查安装是否成功
    if ! command -v v4l2-ctl &> /dev/null; then
        echo "错误: v4l-utils 安装失败"
        exit 1
    fi
    echo "v4l-utils 安装成功"
fi

# 等待设备就绪
sleep 10s

# 尝试设置相机亮度，失败不影响后续启动
if v4l2-ctl -d /dev/ylx_cam --set-ctrl=brightness=-15; then
    echo "相机亮度设置成功" | tee -a $ROS_LOG_DIR/startup.log
else
    echo "警告: 相机亮度设置失败，继续启动..." | tee -a $ROS_LOG_DIR/startup.log
fi

# 启动 ROS2
exec ros2 launch image2rtsp image2rtsp.launch.py



