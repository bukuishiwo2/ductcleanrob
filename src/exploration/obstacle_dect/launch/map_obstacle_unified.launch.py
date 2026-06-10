#!/usr/bin/env python3
"""
Launch file for unified map obstacle detection and avoidance decision node
Phase 1 refactoring: Merged map_obstacle_dect and map_obstacle_avoiding
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_dir = get_package_share_directory('obstacle_dect')
    params_file = os.path.join(pkg_dir, 'params', 'obstacle_dect_param.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=params_file,
            description='Full path to the ROS2 parameters file to use'
        ),

        Node(
            package='obstacle_dect',
            executable='map_obstacle_unified',
            name='map_obstacle_unified_node',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
            remappings=[]
        ),
    ])
