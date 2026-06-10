from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    params_file = PathJoinSubstitution([
        FindPackageShare('imu2cam'),
        'config',
        'imu2cam.yaml'
    ])

    return LaunchDescription([
        ComposableNodeContainer(
            name='imu2cam_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            output='screen',
            composable_node_descriptions=[
                ComposableNode(
                    package='imu2cam',
                    plugin='Imu2CamNode',
                    name='imu2cam_node',
                    parameters=[params_file],   # ✅ 加载 YAML
                )
            ],
        )
    ])
