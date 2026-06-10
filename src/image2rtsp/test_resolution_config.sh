#!/bin/bash

# 测试分辨率配置的脚本
# 用于验证不同分辨率配置是否正确工作

echo "=== Image2RTSP 分辨率配置测试 ==="

# 检查配置文件
echo "1. 检查配置文件..."
if [ -f "config/parameters.yaml" ]; then
    echo "✓ 主配置文件存在"
else
    echo "✗ 主配置文件不存在"
    exit 1
fi

if [ -f "config/resolution_examples.yaml" ]; then
    echo "✓ 分辨率示例配置文件存在"
else
    echo "✗ 分辨率示例配置文件不存在"
fi

# 检查源代码
echo "2. 检查源代码..."
if grep -q "width.*height.*framerate.*bitrate" include/image2rtsp.hpp; then
    echo "✓ 头文件包含分辨率参数"
else
    echo "✗ 头文件缺少分辨率参数"
fi

if grep -q "replace_pipeline_placeholders" src/image2rtsp.cpp; then
    echo "✓ 源文件包含占位符替换功能"
else
    echo "✗ 源文件缺少占位符替换功能"
fi

# 检查 pipeline 模板
echo "3. 检查 pipeline 模板..."
if grep -q "{WIDTH}.*{HEIGHT}.*{FRAMERATE}.*{BITRATE}" config/parameters.yaml; then
    echo "✓ 配置文件包含分辨率占位符"
else
    echo "✗ 配置文件缺少分辨率占位符"
fi

# 显示配置的流
echo "4. 当前配置的流:"
grep "streams:" config/parameters.yaml | head -1
grep "streams\." config/parameters.yaml | grep "source_type" | while read line; do
    stream_name=$(echo $line | cut -d'.' -f2)
    echo "  - $stream_name"
done

echo ""
echo "=== 测试完成 ==="
echo "如需测试运行，请使用:"
echo "ros2 run image2rtsp image2rtsp --ros-args --params-file config/parameters.yaml"
echo ""
echo "访问流地址:"
echo "- 主流: rtsp://localhost:8554/stream"
echo "- 副流: rtsp://localhost:8554/stream2"
echo ""
echo "使用 VLC 或 ffplay 测试:"
echo "vlc rtsp://localhost:8554/stream"
echo "ffplay rtsp://localhost:8554/stream"