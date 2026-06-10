import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get the launch directory
    pkg_duct=get_package_share_directory('ductcleanrob_description')

    # Create the launch configuration variables
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    static_tf = LaunchConfiguration('static_tf')

    ################################ robot_description parameters start ###############################
    robot_description = os.path.join(pkg_duct, 'urdf', 'ductcleanrob_description.urdf') 
    with open(robot_description, 'r') as infp:
        robot_desc = infp.read()
    ################################ robot_description parameters end ###############################

    # Declare the launch arguments

    declare_static_tf_cmd = DeclareLaunchArgument(
        "static_tf",
        default_value='False',
        description="Publish static transform !",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='False',
        description='Use reality (Gazebo) clock if true')

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        "use_robot_state_pub",
        default_value="True",
        description="Whether to start the robot state publisher",
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen'
    )

    start_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_desc
        }],
        output='screen',
        condition=IfCondition(use_robot_state_pub),
        respawn=True,
    )

    start_static_transform_map2odom_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher_map2odom",
        output="screen",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.0",
            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", "0.0",
            "--frame-id", "map",
            "--child-frame-id", "odom",
        ],
    )

    start_static_transform_odom2base_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher_odom2base",
        output="screen",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.0",
            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", "0.0",
            "--frame-id", "odom",
            "--child-frame-id", "base_footprint",
        ],
    )

    start_static_transform_basefoot2baselink_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher_basefoot2baselink",
        output="screen",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.0",
            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", "0.0",
            "--frame-id", "base_footprint",
            "--child-frame-id", "base_link",
        ],
        condition=IfCondition(static_tf),
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_static_tf_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    
    ld.add_action(joint_state_publisher)
    ld.add_action(start_robot_state_publisher)
    ld.add_action(start_static_transform_map2odom_node)
    ld.add_action(start_static_transform_odom2base_node)
    ld.add_action(start_static_transform_basefoot2baselink_node)

    return ld