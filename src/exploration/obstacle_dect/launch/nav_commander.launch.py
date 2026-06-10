from launch import LaunchDescription
from launch_ros.actions import Node

import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals, IfCondition

def generate_launch_description():

    obstacle_dect_dir = get_package_share_directory('obstacle_dect')
    ########################## motor_driver parameters start ##########################
    obstacle_dect_params = os.path.join(obstacle_dect_dir, 'params', 'obstacle_dect_param.yaml')
    ########################## motor_driver parameters end ############################

    use_params_file = LaunchConfiguration('params_file_dir')

    declare_use_params_file_cmd = DeclareLaunchArgument(
        'params_file_dir',
        default_value=obstacle_dect_params,
        description='Specify params file')

    nav_commander_node = Node(
        package='obstacle_dect',
        executable='nav_commander',
        name='nav_commander_node',
        output = 'screen',
        parameters=[use_params_file],
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_params_file_cmd)
    ld.add_action(nav_commander_node)

    return ld
