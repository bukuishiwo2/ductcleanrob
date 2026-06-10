#!/usr/bin/env python3
"""
SLAM Manager Node Launch File

功能：启动 SLAM 管理节点

参数：
  - status_check_rate: 状态检查频率（Hz），默认 1.0

注意：
  - 调头后的 RTAB-Map 重置由 driving_control 节点直接处理
  - 本节点主要负责 auto_mode 切换时的 SLAM 启停
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 声明 launch 参数
    status_check_rate_arg = DeclareLaunchArgument(
        'status_check_rate',
        default_value='1.0',
        description='Status check rate in Hz'
    )
    
    # SLAM Manager Node
    slam_manager_node = Node(
        package='obstacle_dect',
        executable='slam_manager_node',
        name='slam_manager_node',
        output='screen',
        parameters=[{
            'status_check_rate': LaunchConfiguration('status_check_rate'),
        }],
        remappings=[
            # 可以在这里添加 topic 重映射
        ]
    )
    
    return LaunchDescription([
        status_check_rate_arg,
        slam_manager_node,
    ])
