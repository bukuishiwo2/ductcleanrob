# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 默认的 URDF 文件路径：<pkg>/urdf/ductcleanrob_description.urdf
    default_model_path = PathJoinSubstitution([
        FindPackageShare('ductcleanrob_description'),
        'urdf',
        'ductcleanrob_description.urdf'
    ])

    # RViz 配置：<pkg>/urdf.rviz
    default_rviz_cfg = PathJoinSubstitution([
        FindPackageShare('ductcleanrob_description'),
        'urdf.rviz'
    ])

    # 支持外部通过 model:=xxx 传入自定义 urdf/xacro
    model_arg = DeclareLaunchArgument(
        'model',
        default_value=default_model_path,
        description='URDF/Xacro file path of the robot model.'
    )

    # 将 URDF（或 Xacro）文件内容注入到 robot_description
    # 若是 xacro，同样可用：xacro <file>
    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('model')]),
        value_type=str
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen'
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen'
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', default_rviz_cfg],
        output='screen'
    )

    return LaunchDescription([
        model_arg,
        joint_state_publisher,
        robot_state_publisher,
        # rviz2
    ])
