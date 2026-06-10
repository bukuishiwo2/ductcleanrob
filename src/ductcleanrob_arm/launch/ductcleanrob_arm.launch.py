import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. 指定包名和文件名
    package_name = 'ductcleanrob_arm'
    config_file_name = 'params.yaml'

    # 2. 自动获取 YAML 文件的安装路径
    # 这要求你在 setup.py 中配置了 data_files
    config_path = os.path.join(
        get_package_share_directory(package_name),
        'config',
        config_file_name
    )

    # 3. 配置节点
    arm_node = Node(
        package=package_name,
        executable='ductcleanrob_arm_node',
        name='ductcleanrob_arm_node', # 注意：必须与 YAML 顶层 Key 一致
        output='screen',
        parameters=[config_path]      # 加载 YAML
    )

    return LaunchDescription([
        arm_node
    ])