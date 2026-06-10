import os
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, GroupAction, TimerAction
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch.conditions import IfCondition, UnlessCondition

def generate_launch_description():
    base_robot_dir = get_package_share_directory('motor_driver')
    sbus_tcp_dir = get_package_share_directory('sbus_tcp_process')
    tj_motor_control_dir = get_package_share_directory('tj_motor_control')
    image2rtsp_dir = get_package_share_directory('image2rtsp')
    driving_control_dir = get_package_share_directory('driving_control')
    # rader_filter_dir = get_package_share_directory('rader_filter_pkg')
    ########################## motor_driver parameters start ##########################
    motor_driver_params = os.path.join(base_robot_dir, 'param', 'ductcleanrob.yaml')
    ########################## motor_driver parameters end ############################

    # wheel hardware + community
    motor_driver = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        base_robot_dir, 'launch', 'motor_driver.launch.py')]),
        launch_arguments = {
            'RobStrite_enabled': 'False',
            'M1502E_Motor_enabled': 'False',
            'M0601C_Motor_enabled': 'True',
            'joy_enabled': 'False',
            'params_file_dir': motor_driver_params,}.items()
    )

    # wheel odom pub diff
    # diff_drive_controller = IncludeLaunchDescription(
    # PythonLaunchDescriptionSource([os.path.join(
    #     base_robot_dir, 'launch', 'diff_drive_controller.launch.py')]),
    #     launch_arguments = {
    #         'use_imu': 'True',
    #         'params_file_dir': motor_driver_params,
    #     }.items()
    # )

    # mecanum odom pub
    mecanum_drive_controller = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        base_robot_dir, 'launch', 'mecanum_drive_controller.launch.py')]),
        launch_arguments = {
            'use_imu': 'True',
        }.items()
    )

    battery = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        base_robot_dir, 'launch', 'battery_driver.launch.py')]),
    )

    sbus_tcp_process = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        sbus_tcp_dir, 'launch', 'sbus_tcp_bringup.launch.py')]),
    )

    tj_motor_control = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        tj_motor_control_dir, 'launch', 'motor_control.launch.py')]),
    )

    dm_can = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        base_robot_dir, 'launch', 'DM_can.launch.py')]),
    )

    # 统一驾驶控制：发布 cmd_vel，轮毂电机唯一速度源（依赖本 launch 的 motor_driver + 独立启的 sbus）
    driving_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            driving_control_dir, 'launch', 'driving_control_unified.launch.py')]),
    )

    usb_cam_ylx = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        image2rtsp_dir, 'launch', 'usb_cam_ylx.launch.py')]),
    )

    # rader_filter = IncludeLaunchDescription(
    # PythonLaunchDescriptionSource([os.path.join(
    #     rader_filter_dir, 'launch', 'rader_filter.launch.py')]),
    # )

    ld = LaunchDescription()
    ld.add_action(motor_driver) # 底盘轮毂驱动
    # ld.add_action(diff_drive_controller) # 差速里程计构建
    ld.add_action(mecanum_drive_controller) # 麦轮里程计构建
    ld.add_action(battery)  # 底盘电池电量监听
    ld.add_action(tj_motor_control) # 正反转电机控制
    # ld.add_action(sbus_tcp_process)  # sbus 通讯（由 robot-sbus.service 独立启动）
    # ld.add_action(usb_cam_ylx)
    # ld.add_action(rader_filter) # 雷达数据滤波
    # ld.add_action(dm_can) # 达妙电机驱动
    ld.add_action(driving_control) # 统一驾驶控制，发布 cmd_vel

    return ld