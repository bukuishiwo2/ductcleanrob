from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node


def generate_launch_description():
    parameters={
        "ground_height_threshold": -0.20,
        "stop_distance_x": 0.8,
        "stop_width_y": 0.5,
        "min_depression_points": 200, 
        "target_frame": "base_footprint",
        "z_min": -2.0,
        "z_max": -0.2,
        "setClusterRange": 0.05, # 设置 European 聚类簇的范围
        "setMinClusterSize": 30, # 设置 European 聚类组最小数量
        "min_stop_dist": 0.30,
        "voxel_size": 0.05,
        "sample_stride": 5,
        "assume_optical_frame": True,
        "tf_update_period_s": 0.05,
        "visual": True,
    }

    depression_detector = Node(
        package='opencv_depth',
        executable='depression_detector',
        name='depression_detector',
        output='screen',
        parameters=[parameters],
    )

    ld = LaunchDescription()
    ld.add_action(depression_detector)

    return ld