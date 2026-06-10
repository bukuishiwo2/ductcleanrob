import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    laser2cam_dir = get_package_share_directory('laser_camera_generation')
    laser2cam_yaml = os.path.join(laser2cam_dir, 'config', 'results.yaml')

    laser2cam = Node(   
        package='laser_camera_generation',
        executable='laser_camera_generation',
        name='laser2cam',
        parameters=[{
            'extrinsics_yaml': laser2cam_yaml,
            'laser_frame': 'laser_link',
            'camera_frame': 'camera_color_optical_frame',
            'range_cutoff': 30.0,
            'laser_angle': 280.0,
            'pub_scan_cloud_topic': 'cail/laser_in_camera/points',
        }],
    )

    ld = LaunchDescription()
    ld.add_action(laser2cam)
    return ld