import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import OpaqueFunction
import subprocess
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import LaunchConfigurationEquals, LaunchConfigurationNotEquals, IfCondition


def set_camera_exposure(context, *args, **kwargs):
    # 设置曝光，捕获可能的错误
    try:
        result = subprocess.run(
            ["v4l2-ctl", "-d", "/dev/ylx_cam", "--set-ctrl=brightness=-15"],
            check=True,  # 如果命令失败会抛出异常
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE
        )
        print("相机曝光设置成功:", result.stdout.decode())
    except subprocess.CalledProcessError as e:
        print(f"警告: 相机曝光设置失败，错误信息: {e.stderr.decode()}")


def generate_launch_description():


    image2rtsp_dir = get_package_share_directory('image2rtsp')
    image2rtsp_params = os.path.join(image2rtsp_dir, 'config', 'parameters.yaml')

    use_params_file = LaunchConfiguration('params_file_dir')
    exposure_action = OpaqueFunction(function=set_camera_exposure)

    declare_use_params_file_cmd = DeclareLaunchArgument(
    'params_file_dir',
    default_value=image2rtsp_params,
    description='Specify params file')

    image2rtsp_node = Node(
        package='image2rtsp',
        executable='image2rtsp',
        name='image2rtsp',
        output='screen',
        parameters=[use_params_file, {
        'debug': True, 
        'frequency': 2,
        }],
    )

    

    usb_cam_node = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="usb_cam",
        output="screen",
        parameters=[{
            "video_device": "/dev/ylx_cam",
            "image_width": 1280,
            "image_height": 720,
            "framerate": 30.0,
            "pixel_format": "mjpeg2rgb",
            "frame_id": "camera_color_optical_frame",
            "camera_name": "ylx_4k_s858",
        }],
        remappings=[("/image_raw", "camera/rgb/image_raw")],
        arguments=['-d',
                "--ros-args", 
                "--log-level", 'warn'],
    )

    # 相机亮度监控节点
    brightness_monitor_node = Node(
        package="image2rtsp",
        executable="v4l2_node",
        name="camera_brightness_monitor",
        output="screen",
    )


    ld = LaunchDescription()
    ld.add_action(declare_use_params_file_cmd)
    ld.add_action(image2rtsp_node)
    ld.add_action(exposure_action)
    ld.add_action(usb_cam_node)
    ld.add_action(brightness_monitor_node)


    return ld



