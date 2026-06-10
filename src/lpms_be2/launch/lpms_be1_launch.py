import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([
        Node(
            namespace = 'imu',
            package = 'lpms_be2',
            executable = 'lpms_be1_node',
            output = 'screen',
            parameters=[{
                "port": "/dev/ttyUSB_imu",
                "baudrate": 115200
            }]
        ),
        Node(
            namespace = 'imu',
            package = 'lpms_be2',
            executable = 'quat_to_euler_node'
        )
    ])
