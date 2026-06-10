import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    depthImg_filter = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        get_package_share_directory('opencv_depth'), 
        'launch', 'depth_process.launch.py')]),
    )

    laser2cam = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        get_package_share_directory('laser_camera_generation'), 
        'launch', 'laser2cam.launch.py')]),
    )

    imu2cam = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([os.path.join(
        get_package_share_directory('imu2cam'), 
        'launch', 'imu2cam.launch.py')]),
    )

    ld = LaunchDescription()
    # ld.add_action(depthImg_filter) # 深度图像滤波
    # ld.add_action(laser2cam) # laser数据转化到相机系
    ld.add_action(imu2cam)  # imu数据转化到相机系
    return ld
