from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='tj_motor_control',     
            executable='motor_control_node', 
            name='tj_motor_control_node',
            output='screen',
            parameters=[
                {'can_interface': 'can1'},
                {'device_addr': 4}
            ]
        )
    ])