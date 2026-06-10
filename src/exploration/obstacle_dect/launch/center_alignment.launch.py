from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='obstacle_dect',
            executable='center_alignment_node',
            name='center_alignment_node',
            parameters=[{
                'center_threshold': 0.08,
                'angle_threshold': 30.0,
                'sides_threshold': 0.10,
                'sides_distances': 0.40,
                'forward_speed': 0.10,
                'angular_gain': 0.6,
                'angle_vel_scale': 0.4,
                'red_k_scale': 1.5,
                'speed_gear_scale': 0.8,
                "front_stop_distance": 0.3,
                "sides_stop_distance": 0.25,
                "debug": True,
                "car_automatic_topic": "/output/sbus/cmd_car_automatic",
                'line_patrol_topic': "/output/sbus/cmd_line_patrol_mode",
                'speed_gear_topic': "/output/sbus/cmd_speed_gear",
            }],
            remappings=[('cmd_vel', 'cmd_vel_nav2_result')]
        )
    ])