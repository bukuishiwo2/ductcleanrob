# Multi-Stream RTSP Server Usage

## 概述

重构后的 `image2rtsp` 节点现在支持多个流源，可以同时处理多个 ROS topic 或摄像头设备，并将它们发布到不同的 RTSP mountpoint。

## 配置说明

### 全局参数
- `port`: RTSP 服务器端口 (默认: "8554")
- `local_only`: 是否仅本地访问 (默认: false)

### 流配置
每个流在 `streams` 参数下配置，支持以下参数：

#### 通用参数
- `source_type`: 流源类型 ("topic" 或 "camera")
- `mountpoint`: RTSP 挂载点路径
- `compressed`: 是否使用压缩图像 (仅 topic 源)
- `is_save`: 是否保存图像到本地
- `qos_depth`: ROS QoS 深度 (仅 topic 源)

#### 分辨率和编码参数
- `width`: 视频宽度 (像素)
- `height`: 视频高度 (像素)  
- `framerate`: 帧率 (fps)
- `bitrate`: 编码码率 (kbps)

#### Topic 源特定参数
- `topic`: ROS topic 名称

#### Camera 源特定参数  
- `device`: 摄像头设备路径 (如 "/dev/video8")

## 配置示例

```yaml
/image2rtsp:
   ros__parameters:
      port: "8554"
      local_only: False
      
      streams: ["main_camera", "secondary_camera", "third_stream"]
      
      # 主摄像头 - 1080p 高质量
      streams.main_camera.source_type: "topic"
      streams.main_camera.topic: "/camera/color/image_raw"
      streams.main_camera.mountpoint: "/stream"
      streams.main_camera.compressed: False
      streams.main_camera.is_save: False
      streams.main_camera.qos_depth: 10
      streams.main_camera.width: 1920
      streams.main_camera.height: 1080
      streams.main_camera.framerate: 30
      streams.main_camera.bitrate: 4000
      
      # 副摄像头 - 720p 中等质量
      streams.secondary_camera.source_type: "camera"
      streams.secondary_camera.device: "/dev/video8"
      streams.secondary_camera.mountpoint: "/stream2"
      streams.secondary_camera.is_save: False
      streams.secondary_camera.width: 1280
      streams.secondary_camera.height: 720
      streams.secondary_camera.framerate: 30
      streams.secondary_camera.bitrate: 2000
      
      # 第三个流 - 480p 低带宽
      streams.third_stream.source_type: "topic"
      streams.third_stream.topic: "/another/camera/topic"
      streams.third_stream.mountpoint: "/stream3"
      streams.third_stream.compressed: True
      streams.third_stream.is_save: True
      streams.third_stream.qos_depth: 5
      streams.third_stream.width: 640
      streams.third_stream.height: 480
      streams.third_stream.framerate: 15
      streams.third_stream.bitrate: 800
```

## 访问流

配置完成后，可以通过以下 URL 访问各个流：

- 主摄像头: `rtsp://your_ip:8554/stream`
- 副摄像头: `rtsp://your_ip:8554/stream2`  
- 第三个流: `rtsp://your_ip:8554/stream3`

## 运行

```bash
ros2 run image2rtsp image2rtsp --ros-args --params-file config/parameters.yaml
```

## 主要改进

1. **多流支持**: 可以同时处理多个流源
2. **灵活配置**: 每个流可以独立配置参数
3. **混合源类型**: 可以同时使用 ROS topic 和摄像头设备
4. **独立处理**: 每个流有独立的回调和处理逻辑
5. **更好的日志**: 日志信息包含流名称，便于调试
6. **可配置分辨率**: 每个流可以独立设置分辨率、帧率和码率

## 分辨率配置指南

### 常用分辨率
- **480p**: 640x480 (VGA) - 适合低带宽场景
- **720p**: 1280x720 (HD) - 平衡质量和带宽
- **1080p**: 1920x1080 (FHD) - 高质量视频
- **4K**: 3840x2160 (UHD) - 超高清视频

### 推荐码率设置
- **640x480**: 500-1000 kbps
- **1280x720**: 1500-3000 kbps
- **1920x1080**: 3000-6000 kbps
- **3840x2160**: 10000-20000 kbps

### 帧率建议
- **监控应用**: 15-25 fps
- **实时应用**: 30 fps
- **高质量录制**: 60 fps

## 注意事项

- 确保摄像头设备路径正确且可访问
- 不同流的 mountpoint 必须唯一
- 摄像头流的帧率应与设备能力匹配
- Topic 流的帧率取决于 ROS topic 的发布频率
- 高分辨率和高码率会增加 CPU 使用率和网络带宽
- 建议根据实际需求选择合适的分辨率和码率