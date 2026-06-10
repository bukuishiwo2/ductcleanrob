"""推荐入口：仅启动统一节点 driving_control_node（单一 cmd_vel 出口）。"""
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_dir = get_package_share_directory('driving_control')
    params_file = os.path.join(pkg_dir, 'config', 'driving_control_params.yaml')
    use_params = os.path.isfile(params_file)
    return LaunchDescription([
        Node(
            package='driving_control',
            executable='driving_control_node',
            name='driving_control_node',
            # arguments=['--ros-args', '--log-level', 'debug'],
            output='screen',
            parameters=[params_file] if use_params else [],
            remappings=[('cmd_vel', 'cmd_vel')],
        )
    ])
