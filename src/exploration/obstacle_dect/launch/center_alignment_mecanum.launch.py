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

    center_alignment_mecanum_forward_no_stop = Node(
        package='obstacle_dect',
        executable='center_alignment_mecanum_forward_no_stop',
        name='center_alignment_mecanum_forward_no_stop',
        output='screen',
        parameters=[use_params_file],
        remappings=[('cmd_vel', 'cmd_vel_nav'),
                    # ('sidesObsMinDist', 'scan_out'),
                ]
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_params_file_cmd)
    ld.add_action(center_alignment_mecanum_forward_no_stop)

    return ld
