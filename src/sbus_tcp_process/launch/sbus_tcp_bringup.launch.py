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

    sbus_tcp_process_dir = get_package_share_directory('sbus_tcp_process')
    ########################## motor_driver parameters start ##########################
    sbus_serial_params = os.path.join(sbus_tcp_process_dir, 'config', 'sbus_tcp_process_params.yaml')
    ########################## motor_driver parameters end ############################
    use_params_file = LaunchConfiguration('params_file_dir')

    declare_use_params_file_cmd = DeclareLaunchArgument(
        'params_file_dir',
        default_value=sbus_serial_params,
        description='Specify params file')

    sbus_serial_node = Node(
        package='sbus_tcp_process',
        executable='sbus_serial_node',
        name='sbus_serial',
        output='screen',
        respawn=True,      # <--- 鍏抽敭閰嶇疆锛氬綋鑺傜偣宕╂簝鏃堕噸鏂板惎鍔ㄥ畠
        respawn_delay=2.0, # <--- 鍏抽敭閰嶇疆锛氬穿婧冨悗寤惰繜2绉掑啀閲嶅惎
        parameters=[use_params_file],
    )

    sbus_cmd_vel_node = Node(
        package='sbus_tcp_process',
        executable='sbus_cmd_vel_node',
        name='sbus_cmd_vel',
        output='screen',
        respawn=True,     # <--- 鍏抽敭閰嶇疆锛氬綋鑺傜偣宕╂簝鏃堕噸鏂板惎鍔ㄥ畠
        respawn_delay=2.0 # <--- 鍏抽敭閰嶇疆锛氬穿婧冨悗寤惰繜2绉掑啀閲嶅惎
    )

    # SBUS閫氶亾鍙戝竷鑺傜偣 (鏂板)
    sbus_channel_publisher_node = Node(
        package='sbus_tcp_process',
        executable='sbus_channel_publisher_node',
        name='sbus_channel_publisher',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[use_params_file],  # 添加参数文件
    )

    robot_control_node = Node(
        package='sbus_tcp_process',
        executable='robot_control_node',
        name='robot_control',
        output='screen',
        respawn=True,      # <--- 鍏抽敭閰嶇疆锛氬綋鑺傜偣宕╂簝鏃堕噸鏂板惎鍔ㄥ畠
        respawn_delay=2.0, # <--- 鍏抽敭閰嶇疆锛氬穿婧冨悗寤惰繜2绉掑啀閲嶅惎
        parameters=[use_params_file],
    )
    robot_second_control_node = Node(
        package='sbus_tcp_process',
        executable='robot_second_control',
        name='robot_second_control',
        output='screen',
        respawn=True,      # <--- 鍏抽敭閰嶇疆锛氬綋鑺傜偣宕╂簝鏃堕噸鏂板惎鍔ㄥ畠
        respawn_delay=2.0, # <--- 鍏抽敭閰嶇疆锛氬穿婧冨悗寤惰繜2绉掑啀閲嶅惎
        parameters=[use_params_file],
    )

    # ptz_node = Node(
    #     package='sbus_tcp_process',
    #     executable='ptz_node',
    #     name='ptz',
    #     output='screen',
    #     respawn=True,     # <--- 鍏抽敭閰嶇疆锛氬綋鑺傜偣宕╂簝鏃堕噸鏂板惎鍔ㄥ畠
    #     respawn_delay=2.0 # <--- 鍏抽敭閰嶇疆锛氬穿婧冨悗寤惰繜2绉掑啀閲嶅惎
    # )

    tcp_data_node = Node(
        package = 'sbus_tcp_process',
        executable = 'tcp_data_node',
        name = 'tcp_data_node',
        parameters=[use_params_file],
        output='screen',
        respawn=True,     # <--- 鍏抽敭閰嶇疆锛氬綋鑺傜偣宕╂簝鏃堕噸鏂板惎鍔ㄥ畠
        respawn_delay=2.0 # <--- 鍏抽敭閰嶇疆锛氬穿婧冨悗寤惰繜2绉掑啀閲嶅惎
    )

    app_alive_check_node = Node(
        package='sbus_tcp_process',
        executable='app_alive_check_node',
        name='app_alive_check',
        parameters=[use_params_file],
        output='screen',
        respawn=True,
        respawn_delay=2.0
    )

    operation_mode_process = Node(
        package='driving_control',
        executable='operation_mode_process',
        name='operation_mode_process',
        parameters=[use_params_file],
        output='screen',
        respawn=True,
        respawn_delay=2.0
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_params_file_cmd)
    ld.add_action(sbus_serial_node)
    ld.add_action(sbus_cmd_vel_node)
    ld.add_action(sbus_channel_publisher_node)  # 娣诲姞鏂拌妭鐐�
    ld.add_action(tcp_data_node)
    ld.add_action(app_alive_check_node)  # 添加 app_alive_check 节点
    ld.add_action(robot_control_node)
    ld.add_action(robot_second_control_node)
    # ld.add_action(operation_mode_process)
    # ld.add_action(ptz_node)
    

    return ld
