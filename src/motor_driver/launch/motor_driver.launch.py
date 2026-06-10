import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.substitutions import TextSubstitution, LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    param_file_name = 'ductcleanrob.yaml'
    motor_driver_params = os.path.join(get_package_share_directory('motor_driver'), 
        'param', param_file_name)

    # param yaml file
    param_file_cmd = DeclareLaunchArgument(
        'params_file_dir',
        default_value=motor_driver_params,
        description='Full path to param file to load'
    )
    
    # Create the launch configuration variables
    use_RobStrite = LaunchConfiguration('RobStrite_enabled')
    use_M1502E_Motor = LaunchConfiguration('M1502E_Motor_enabled')
    use_M0601C_Motor = LaunchConfiguration('M0601C_Motor_enabled')
    use_joy = LaunchConfiguration('joy_enabled')
    params_file = LaunchConfiguration('params_file_dir')

    # 定义启动参数
    robStrite_enabled_arg = DeclareLaunchArgument(
        'RobStrite_enabled',
        default_value='false',
        description='Enable RobStrite motor node'
    )
    wheel_M1502E_enabled_arg = DeclareLaunchArgument(
        'M1502E_Motor_enabled',
        default_value='false',
        description='Enable wheel motor node'
    )
    wheel_M0601C_enabled_arg = DeclareLaunchArgument(
        'M0601C_Motor_enabled',
        default_value='false',
        description='Enable M0601C wheel motor node'
    )
    joy_enabled_arg = DeclareLaunchArgument(
        'joy_enabled',
        default_value='false',
        description='Enable joy controls'
    )

    # param yaml file
    param_file_arg = DeclareLaunchArgument(
        'params_file_dir',
        default_value=motor_driver_params,
        description='Full path to param file to load'
    )
    
    # 定义 CAN 通讯结点
    m1502E_Motor_Com = Node(
        package='motor_driver',
        executable="can_motor_node",
        name="can_motor_node",
        output="screen",
        condition=IfCondition(use_M1502E_Motor),
        parameters=[params_file],
        respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
    )
    robstride_Motor_Com = Node(
        package='motor_driver',
        executable="can_robstride_node",
        name="can_robstride_node",
        output="screen",
        condition=IfCondition(use_RobStrite),
        parameters=[params_file],
        respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
    )
    joy_controls_node = Node(
        package='joy',
        executable="joy_node",
        name="joy_node",
        output="screen",
        condition=IfCondition(use_joy),
        respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
    )
    
    # 定义RobStrite节点
    robstride_motor_node = Node(
        package='motor_driver',
        executable='RobStrite_Motor',
        name='RobStrite_Motor',
        output="screen",
        condition=IfCondition(use_RobStrite),
        respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
    )

    # 定义RobStrite节点
    m1502e_Motor_node = Node(
        package='motor_driver',
        executable='Wheel_Motor_Driver',
        name='Wheel_Motor_Driver',
        output="screen",
        condition=IfCondition(use_M1502E_Motor),
        respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
    )

    m0601c_Motor_node = Node(
        package='motor_driver',
        executable='M0601C_Motor',
        name='M0601C_Motor',
        output="screen",
        condition=IfCondition(use_M0601C_Motor),
        parameters=[params_file],
        respawn=True,     # <--- 关键配置：当节点崩溃时重新启动它
        respawn_delay=2.0 # <--- 关键配置：崩溃后延迟2秒再重启
    )
    
    return LaunchDescription([
        robStrite_enabled_arg,
        wheel_M1502E_enabled_arg,
        wheel_M0601C_enabled_arg,
        joy_enabled_arg,
        param_file_cmd,
        joy_controls_node,
        m1502E_Motor_Com,
        robstride_Motor_Com,
        robstride_motor_node,
        m1502e_Motor_node,
        m0601c_Motor_node,
    ])
