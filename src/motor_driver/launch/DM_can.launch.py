import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    base_robot_dir = get_package_share_directory('motor_driver')
    ########################## motor_driver parameters start ##########################
    motor_driver_params = os.path.join(base_robot_dir, 'param', 'ductcleanrob.yaml')
    ########################## motor_driver parameters end ############################

    return LaunchDescription([
        # Node(
        #     package='motor_driver',
        #     executable='can_motor_dm_node',
        #     name='can_motor_dm_node',
        #     output='screen',
        #     parameters=[{
        #         'debug': True,
        #         'frequency': 50,
        #     }],
        #     respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        #     respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
        # ),

        # Node(
        #     package='motor_driver',
        #     executable='Damiao_Motor',
        #     name='Damiao_Motor',
        #     output='screen',
        #     respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        #     respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
        # )
        Node(
            package='motor_driver',
            executable='Damiao_Motor',
            name='Damiao_Motor',
            output='screen',
            # respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
            # respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
            # remappings=[("", "")]
        )

    ])
