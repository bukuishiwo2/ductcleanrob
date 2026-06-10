from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare

import os

def launch_setup(context, *args, **kwargs):

    # Directories
    pkg_nav2_bringup = get_package_share_directory(
        'nav2_bringup')
    pkg_rtabmap_demos = get_package_share_directory(
        'rtabmap_demos')
    pkg_obstacle_dect = get_package_share_directory(
        'obstacle_dect')
    pkg_opencv_depth = get_package_share_directory(
        'opencv_depth')

    nav2_params_file = PathJoinSubstitution(
        [FindPackageShare('rtabmap_demos'), 'params', 'turtlebot3_rgbd_scan_nav2_params.yaml']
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


    # Paths
    nav2_launch = PathJoinSubstitution(
        [pkg_nav2_bringup, 'launch', 'navigation_launch.py'])
    rviz_launch = PathJoinSubstitution(
        [pkg_nav2_bringup, 'launch', 'rviz_launch.py'])
    rtabmap_launch = PathJoinSubstitution(
        [pkg_rtabmap_demos, 'launch', 'ductcleanrob', 'ductcleanrob_rgbd_scan.launch.py'])
    multiSensorFusion_launch = PathJoinSubstitution(
        [pkg_rtabmap_demos, 'launch', 'ductcleanrob', 'multiSensorFusion.launch.py'])
    # mapObstacleDect_launch = PathJoinSubstitution(
    #     [pkg_obstacle_dect, 'launch', 'map_obstacle_dect.launch.py'])

    mapObstacleDect_launch = PathJoinSubstitution(
        [pkg_obstacle_dect, 'launch', 'map_obstacle_unified.launch.py'])
    slamManager_launch = PathJoinSubstitution(
        [pkg_obstacle_dect, 'launch', 'slam_manager.launch.py'])
    depression_detector_launch = PathJoinSubstitution(
        [pkg_opencv_depth, 'launch', 'depression_detector.launch.py'])

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([nav2_launch]),
        launch_arguments=[
            ('use_sim_time', 'false'),
            ('params_file', nav2_params_file)
        ]
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([rviz_launch])
    )
    rtabmap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([rtabmap_launch]),
        launch_arguments=[
            ('localization', LaunchConfiguration('localization')),
            ('use_sim_time', 'false')
        ]
    )
    multiSensorFusion = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([multiSensorFusion_launch])
    )
    mapObstacleDect = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([mapObstacleDect_launch])
    )
    slamManager = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([slamManager_launch])
    )
    depressionDetector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([depression_detector_launch])
    )
    return [
        # nav2,
        # rviz,
        rtabmap,
        multiSensorFusion,
        mapObstacleDect,
        slamManager,
        depressionDetector,
    ]

def generate_launch_description():
    return LaunchDescription([
        
        # Launch arguments
        DeclareLaunchArgument(
            'localization', default_value='false',
            description='Launch in localization mode.'),
        
        DeclareLaunchArgument(
            'x_pose', default_value='-2.0',
            description='Initial position of the robot in the simulator.'),
        
        DeclareLaunchArgument(
            'y_pose', default_value='0.5',
            description='Initial position of the robot in the simulator.'),

        OpaqueFunction(function=launch_setup)
    ])
