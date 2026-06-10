# 已废弃：请使用 driving_control_unified.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('driving_control')
    params_file = os.path.join(pkg_dir, 'config', 'driving_control_params.yaml')
    return LaunchDescription([
        Node(
            package='driving_control',
            executable='center_alignment_mecanum_forward_no_stop',
            name='center_alignment_mecanum_forward_no_stop',
            output='screen',
            parameters=[params_file],
            remappings=[('cmd_vel', 'cmd_vel_nav')]
        )
    ])
