import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get package share directory
    pkg_share = FindPackageShare(package='robot_data_upload_tcp').find('robot_data_upload_tcp')
    
    # Path to config files
    tcp_config_file = PathJoinSubstitution([
        pkg_share,
        'config',
        'tcp_client_config.yaml'
    ])
    
    # serial_number_config_file = PathJoinSubstitution([
    #     pkg_share,
    #     'config',
    #     'seriaNumber.yaml'
    # ])
    
    return LaunchDescription([
        Node(
            package='robot_data_upload_tcp',
            executable='robot_data_upload_tcp_node',
            name='robot_data_upload_tcp_node',
            output='screen',
            parameters=[tcp_config_file]
        ),
    ])