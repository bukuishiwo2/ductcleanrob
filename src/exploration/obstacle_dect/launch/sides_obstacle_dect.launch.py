from launch import LaunchDescription
from launch_ros.actions import Node

import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    obstacle_dect_dir       = get_package_share_directory('obstacle_dect')
    perception_params       = os.path.join(obstacle_dect_dir, 'params', 'obstacle_perception_params.yaml')
    branch_detector_params  = os.path.join(obstacle_dect_dir, 'params', 'branch_detector_params.yaml')

    # ── 已停用：由 obstacle_perception_node 统一替代 ──────────────────
    # Node(
    #     package='obstacle_dect',
    #     executable='obstacle_dect_sides_node',
    #     name='obstacle_dect_sides_node',
    #     parameters=[{
    #         'frontLaserAngle': 30.0,
    #         'sidesLaserAngle': 20.0,
    #         'frequency': 2,
    #         'scan_topic': '/slamware_ros_sdk_server_node/scan',
    #         'ObstacleMinDist_topic': '/sidesObsMinDist',
    #         'left_scan_topic': '/left_obstacle_scan',
    #         'right_scan_topic': '/right_obstacle_scan',
    #         'front_sacn_topic': '/front_obstacle_scan',
    #         'debug': False,
    #     }],
    # )
    # ────────────────────────────────────────────────────────────────────

    return LaunchDescription([
        Node(
            package='obstacle_dect',
            executable='obstacle_perception_node',
            name='obstacle_perception_node',
            output='screen',
            parameters=[perception_params],
        ),
        # 分支识别节点：消费 /sidesObsMinDist 的分支带统计，
        # 输出 /branch/info（detected + side）。
        Node(
            package='obstacle_dect',
            executable='branch_detector_node',
            name='branch_detector_node',
            output='screen',
            parameters=[branch_detector_params],
        ),
    ])