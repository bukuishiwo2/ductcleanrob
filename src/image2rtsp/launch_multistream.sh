#!/bin/bash

# 启动多流 RTSP 服务器
# 使用测试配置文件

echo "Starting multi-stream RTSP server..."
echo "Streams will be available at:"
echo "  Main camera (topic): rtsp://localhost:8554/stream"
echo "  Secondary camera (/dev/video8): rtsp://localhost:8554/stream2"
echo ""

# 启动节点
ros2 run image2rtsp image2rtsp --ros-args --params-file $(dirname "$0")/config/test_parameters.yaml

echo "RTSP server stopped."