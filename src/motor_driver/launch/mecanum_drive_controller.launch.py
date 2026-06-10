import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    param_file_name = 'mecanum.yaml'
    mecanum_odometry_params = os.path.join(get_package_share_directory('mecanum_odometry'), 
        'config', param_file_name)
    
    # Create the launch configuration variables
    params_file = LaunchConfiguration('params_file_dir')
    use_imu = LaunchConfiguration('use_imu')

    # param yaml file
    param_file_cmd = DeclareLaunchArgument(
        'params_file_dir',
        default_value=mecanum_odometry_params,
        description='Full path to param file to load'
    )

    use_imu_cmd = DeclareLaunchArgument(
        'use_imu',
        default_value='false',
        description='use imu !'
    )

    # imu
    imu_lpms_be1_node = Node(
        namespace = 'imu',
        package = 'lpms_be2',
        executable = 'lpms_be1_node',
        output = 'screen',
        parameters=[{
            "port": "/dev/ttyUSB_imu",
            "baudrate": 115200,
            "frame_id": "imu_link",
        }],
        condition=IfCondition(use_imu),
        respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
    )

    imu_quat_to_euler_node = Node(
        namespace = 'imu',
        package = 'lpms_be2',
        executable = 'quat_to_euler_node',
        condition=IfCondition(use_imu),
        respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
    )
    
    # wheel odom 
    mecanum_drive_controller = Node(
        package='mecanum_odometry',
        executable="mecanum_drive_controller",
        name="mecanum_drive_controller",
        output="screen",
        parameters=[params_file],
        respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
    )

    robot_localization = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        get_package_share_directory('robot_localization'), 
        'launch', 'mecanum_ekf.launch.py')]),
    )

    ld = LaunchDescription()
    ld.add_action(param_file_cmd)
    ld.add_action(use_imu_cmd)
    ld.add_action(mecanum_drive_controller)
    ld.add_action(imu_lpms_be1_node)
    ld.add_action(imu_quat_to_euler_node)
    # ld.add_action(robot_localization)

    return ld