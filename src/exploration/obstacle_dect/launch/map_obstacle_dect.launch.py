from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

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

    map_obstacle_dect = Node(
        package='obstacle_dect',
        executable='map_obstacle_dect',
        name='map_obstacle_dect',
        output = 'screen',
        parameters=[use_params_file],
    )

    map_obstacle_avoiding = Node(
        package='obstacle_dect',
        executable='map_obstacle_avoiding',
        name='map_obstacle_avoiding',
        output = 'screen',
        parameters=[use_params_file],
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_params_file_cmd)
    ld.add_action(map_obstacle_dect)
    ld.add_action(map_obstacle_avoiding)

    return ld
