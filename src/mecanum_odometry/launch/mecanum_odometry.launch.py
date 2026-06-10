from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    mecanum_odometry_dir = get_package_share_directory('mecanum_odometry')
    ########################## motor_driver parameters start ##########################
    mekanum_odometry_params = os.path.join(mecanum_odometry_dir, 'config', 'mecanum.yaml')
    ########################## motor_driver parameters end ############################

    use_params_file = LaunchConfiguration('params_file_dir')

    declare_use_params_file_cmd = DeclareLaunchArgument(
        'params_file_dir',
        default_value=mekanum_odometry_params,
        description='Specify params file')

    mecanum_drive_controller = Node(
        package='mecanum_odometry',
        executable='mecanum_drive_controller',
        name='mecanum_drive_controller',
        output = 'screen',
        parameters=[use_params_file],
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_params_file_cmd)
    ld.add_action(mecanum_drive_controller)

    return ld