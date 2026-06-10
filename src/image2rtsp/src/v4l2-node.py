#!/usr/bin/env python3
# 每隔10秒, 检测 摄像头曝光数值是不是-15, 如果不是, 则修改为-15

import rclpy
from rclpy.node import Node
import subprocess
import re


class CameraBrightnessMonitor(Node):
    def __init__(self):
        super().__init__('camera_brightness_monitor')
        
        self.device = '/dev/ylx_cam'
        self.target_brightness = -15
        self.check_interval = 10.0  # 秒
        
        # 创建定时器，每10秒检查一次
        self.timer = self.create_timer(self.check_interval, self.check_and_set_brightness)
        
        self.get_logger().info(f'相机亮度监控节点已启动，目标亮度: {self.target_brightness}')
        
        # 启动时立即设置一次
        self.check_and_set_brightness()
    
    def get_current_brightness(self):
        """获取当前亮度值"""
        try:
            result = subprocess.run(
                ['v4l2-ctl', '-d', self.device, '--get-ctrl=brightness'],
                capture_output=True,
                text=True,
                timeout=5
            )
            
            if result.returncode == 0:
                # 解析输出，格式类似: "brightness: -15"
                match = re.search(r'brightness:\s*(-?\d+)', result.stdout)
                if match:
                    return int(match.group(1))
            else:
                self.get_logger().warning(f'获取亮度失败: {result.stderr}')
        except Exception as e:
            self.get_logger().error(f'获取亮度异常: {str(e)}')
        
        return None
    
    def set_brightness(self, value):
        """设置亮度值"""
        try:
            result = subprocess.run(
                ['v4l2-ctl', '-d', self.device, f'--set-ctrl=brightness={value}'],
                capture_output=True,
                text=True,
                timeout=5
            )
            
            if result.returncode == 0:
                
                # self.get_logger().info(f'亮度已设置为: {value}')
                return True
            else:
                self.get_logger().warning(f'设置亮度失败: {result.stderr}')
                return False
        except Exception as e:
            self.get_logger().error(f'设置亮度异常: {str(e)}')
            return False
    
    def check_and_set_brightness(self):
        """检查并设置亮度"""
        current = self.get_current_brightness()
        
        if current is None:
            self.get_logger().warning('无法获取当前亮度值')
            return
        
        if current != self.target_brightness:
            self.get_logger().info(
                f'当前亮度 {current} 不等于目标值 {self.target_brightness}，正在修改...'
            )
            self.set_brightness(self.target_brightness)
        else:
            self.get_logger().debug(f'亮度正常: {current}')


def main(args=None):
    rclpy.init(args=args)
    node = CameraBrightnessMonitor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()