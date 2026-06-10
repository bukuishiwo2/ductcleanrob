from launch import LaunchDescription
from launch_ros.actions import Node

import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals, IfCondition

def generate_launch_description():

    obstacle_dect_dir = get_package_share_directory('obstacle_dect')

    obstacle_dect_params      = os.path.join(obstacle_dect_dir, 'params', 'obstacle_dect_param.yaml')
    perception_params         = os.path.join(obstacle_dect_dir, 'params', 'obstacle_perception_params.yaml')
    branch_detector_params    = os.path.join(obstacle_dect_dir, 'params', 'branch_detector_params.yaml')

    use_params_file = LaunchConfiguration('params_file_dir')

    declare_use_params_file_cmd = DeclareLaunchArgument(
        'params_file_dir',
        default_value=obstacle_dect_params,
        description='Specify params file')

    # ══════════════════════════════════════════════════════════════════════
    # 第一阶段重构：新节点（使用中）
    # ══════════════════════════════════════════════════════════════════════

    # 1. 统一感知节点：整合 laser_warning_node + obstacle_dect_sides_node
    obstacle_perception_node = Node(
        package='obstacle_dect',
        executable='obstacle_perception_node',
        name='obstacle_perception_node',
        output='screen',
        parameters=[perception_params],
    )

    # 1b. 分支识别节点：消费 obstacle_perception_node 的分支带统计
    #     输出 /branch/info（detected + side），由 driving_control 根据自身
    #     operation_mode 决定是否响应。不订阅 operation_mode，保持解耦。
    branch_detector_node = Node(
        package='obstacle_dect',
        executable='branch_detector_node',
        name='branch_detector_node',
        output='screen',
        parameters=[branch_detector_params],
    )

    # # 2. 统一避障节点：整合 map_obstacle_dect + map_obstacle_avoiding
    # # 注意：现在通过 map_obstacle_unified.launch.py 启动
    # map_obstacle_unified_node = Node(
    #     package='obstacle_dect',
    #     executable='map_obstacle_unified',
    #     name='map_obstacle_unified_node',
    #     output='screen',
    #     parameters=[use_params_file],
    # )

    # # 3. SLAM 管理节点：统一管理 RTAB-Map 生命周期
    # # 注意：现在通过 slam_manager.launch.py 启动
    # slam_manager_node = Node(
    #     package='obstacle_dect',
    #     executable='slam_manager_node',
    #     name='slam_manager_node',
    #     output='screen',
    #     parameters=[{
    #         'status_check_rate': 1.0,
    #     }],
    # )

    # ══════════════════════════════════════════════════════════════════════
    # 旧节点（已注释，保留以便回滚）
    # ══════════════════════════════════════════════════════════════════════

    # ── 已停用：由 obstacle_perception_node 统一替代 ──────────────────
    # laser_warning_node = Node(
    #     package='obstacle_dect',
    #     executable='laser_warning_node',
    #     name='laser_warning_node',
    #     output='screen',
    #     parameters=[use_params_file],
    # )

    # obstacle_dect_sides_node = Node(
    #     package='obstacle_dect',
    #     executable='obstacle_dect_sides_node',
    #     name='obstacle_dect_sides_node',
    #     parameters=[use_params_file],
    # )
    # ────────────────────────────────────────────────────────────────────

    # ── 已停用：由 map_obstacle_unified 统一替代 ───────────────────────
    # map_obstacle_dect = Node(
    #     package='obstacle_dect',
    #     executable='map_obstacle_dect',
    #     name='map_obstacle_dect',
    #     output='screen',
    #     parameters=[use_params_file],
    # )

    # map_obstacle_avoiding = Node(
    #     package='obstacle_dect',
    #     executable='map_obstacle_avoiding',
    #     name='map_obstacle_avoiding',
    #     output='screen',
    #     parameters=[use_params_file],
    # )
    # ────────────────────────────────────────────────────────────────────

    # 注释：以下节点已被 driving_control_node 统一管理，不再需要单独启动
    # turn_in_place_node = Node(...)
    # center_alignment_mecanum_forward_no_stop = Node(...)

    # ══════════════════════════════════════════════════════════════════════
    # Launch Description
    # ══════════════════════════════════════════════════════════════════════

    ld = LaunchDescription()
    
    # 添加参数声明
    ld.add_action(declare_use_params_file_cmd)
    
    # 添加新节点（第一阶段重构）
    ld.add_action(obstacle_perception_node)
    ld.add_action(branch_detector_node)
    # 注意：map_obstacle_unified 和 slam_manager 现在通过独立的 launch 文件启动
    # ld.add_action(map_obstacle_unified_node)
    # ld.add_action(slam_manager_node)

    return ld