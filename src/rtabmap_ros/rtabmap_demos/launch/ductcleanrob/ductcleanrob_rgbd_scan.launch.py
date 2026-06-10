from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time')
    localization = LaunchConfiguration('localization')
    odometry_vo = LaunchConfiguration('odometry_vo')
    qos = LaunchConfiguration('qos')
    use_lidar_grid = LaunchConfiguration('use_lidar_grid').perform(context).lower() in ('true', '1', 'yes')
    scan_topic = LaunchConfiguration('scan_topic')

    # 激光松耦合建图（默认）：Grid/Sensor=2，subscribe_scan=True，Reg/Strategy=0（定位仍纯视觉）
    # 纯视觉建图（调试）：launch 时传 use_lidar_grid:=false
    parameters = {
        'frame_id': 'base_footprint',
        'use_sim_time': use_sim_time,
        'subscribe_rgbd': False,
        'subscribe_scan': use_lidar_grid,
        'subscribe_odom': False,
        'subscribe_scan_cloud': False,
        'use_action_for_goal': True,
        'subscribe_odom_info': False,
        'odom_frame_id': 'odom',
        'visual_odometry': True,
        'topic_queue_size': 20,
        'sync_queue_size': 10,
        'Reg/Strategy': '0' if use_lidar_grid else '2',  # 激光模式锁视觉定位；纯视觉沿用原配置
        'Reg/Force3DoF': 'true',
        'RGBD/NeighborLinkRefining': 'True',
        'Grid/NormalsSegmentation': 'True',
        'Grid/RayTracing': 'true',
        'Grid/3D': 'true' if use_lidar_grid else 'false',
        'Grid/RangeMax': '2.0',
        'Grid/Sensor': '2' if use_lidar_grid else '1',  # 1=仅深度, 2=深度+2D雷达
        'Grid/MinGroundHeight': '-0.05',
        'Grid/MaxGroundHeight': '0',
        'Grid/MaxObstacleHeight': '0.3',
        'Grid/RangeMin': '0.3',
        'Grid/NoiseFilteringRadius': '0.05',
        'Grid/NoiseFilteringMinNeighbors': '10',
        'Grid/MinClusterSize': '10',
        'Grid/CellSize': '0.01',
        'Optimizer/GravitySigma': '0',
        'Vis/MinInliers': '15',
        'Vis/MaxFeatures': '1000',
        'Mem/RehearsalSimilarity': '0.45',
        'RGBD/StartNewMapOnLoopClosure': 'false',
        'RGBD/ResetCountdown': '5',
        'Kp/DetectorStrategy': '1',
        'Vis/FeatureType': '1',
        'Kp/RoiRatios': '0.0 0.0 0.15 0.0',
        'Vis/RoiRatios': '0.0 0.0 0.15 0.0',
        'Grid/DepthRoiRatios': '0.0 0.0 0.15 0.0',
    }

    if use_lidar_grid:
        parameters.update({
            'approx_sync': True,
            'approx_sync_max_interval': 0.1,
            'topic_queue_size': 200,
            'sync_queue_size': 100,
            'RGBD/ProximityPathMaxNeighbors': '0',
        })

    remappings = [
        ('tf', '/tf'),
        ('tf_static', '/tf_static'),
        ('rgb/image', '/camera/color/image_raw'),
        ('rgb/camera_info', '/camera/color/camera_info'),
        ('depth/image', '/camera/depth/image_raw'),
        ('imu', '/imu/data_transformed'),
    ]
    if use_lidar_grid:
        remappings.append(('scan', scan_topic))

    rgbd_sync_params = {
        'approx_sync': True,
        'approx_sync_max_interval': 0.1,
        'use_sim_time': use_sim_time,
        'qos': qos,
        'topic_queue_size': 200,
        'sync_queue_size': 100,
        'qos_camera_info': 1,
        'decimation': 2,
    }

    rgbd_odom_params = {
        'frame_id': 'base_footprint',
        'odom_frame_id': 'odom',
        'publish_tf': True,
        'wait_for_transform': 0.5,
        'wait_imu_to_init': False,
        'always_check_imu_tf': True,
        'approx_sync': True,
        'approx_sync_max_interval': 0.1,
        'topic_queue_size': 200,
        'sync_queue_size': 100,
        'qos_imu': 500,
        'subscribe_rgbd': True,
        'qos': qos,
        'guess_frame_id': 'base_footprint',
        'Reg/Force3DoF': 'true',
        'Odom/Strategy': '0',
        'Vis/FeatureType': '2',
        'Vis/MinInliers': '10',
        'Kp/RoiRatios': '0.0 0.0 0.15 0.0',
        'Vis/RoiRatios': '0.0 0.0 0.15 0.0',
    }

    return [
        Node(
            package='rtabmap_sync', executable='rgbd_sync', output='screen',
            parameters=[rgbd_sync_params],
            remappings=remappings,
            arguments=['-d', '--ros-args', '--log-level', 'warn'],
        ),
        Node(
            condition=UnlessCondition(localization),
            package='rtabmap_slam', executable='rtabmap', output='screen',
            parameters=[parameters],
            remappings=remappings,
            arguments=['-d', '--ros-args', '--log-level', 'warn'],
        ),
        Node(
            condition=IfCondition(localization),
            package='rtabmap_slam', executable='rtabmap', output='screen',
            parameters=[parameters, {
                'Mem/IncrementalMemory': 'False',
                'Mem/InitWMWithAllNodes': 'True',
            }],
            remappings=remappings,
            arguments=['-d', '--ros-args', '--log-level', 'warn'],
        ),
        Node(
            condition=IfCondition(odometry_vo),
            package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry',
            output='screen', emulate_tty=True,
            parameters=[rgbd_odom_params],
            remappings=[
                ('imu', '/imu/data_transformed'),
                ('rgbd_image', '/rgbd_image'),
                ('odom', '/rtabmap/odom'),
            ],
            arguments=['-d', '--ros-args', '--log-level', 'warn'],
        ),
        Node(
            package='rtabmap_viz', executable='rtabmap_viz', output='screen',
            parameters=[parameters],
            remappings=remappings,
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'localization', default_value='false',
            description='Launch in localization mode.'),
        DeclareLaunchArgument(
            'qos', default_value='1',
            description='QoS used for input sensor topics'),
        DeclareLaunchArgument(
            'odometry_vo', default_value='true',
            description='Use Visual Odometry'),
        DeclareLaunchArgument(
            'use_lidar_grid', default_value='true',
            description='Enable 2D lidar in RTAB-Map grid (loose coupling). Default true = depth+lidar grid.'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan',
            description='2D laser scan topic when use_lidar_grid=true'),
        OpaqueFunction(function=launch_setup),
    ])
