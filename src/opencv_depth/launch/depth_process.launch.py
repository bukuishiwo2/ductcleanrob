from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node


def generate_launch_description():
    # 拉普拉斯的kernel是用于边缘检测的，不适合深度图滤波
    # 中值滤波是取中位数作为目标值滤波，不能用卷积核，，是一个非线性滤波子，
    parameters={
          'depth_image_topic':'/camera/depth/image_raw',
          'depth_image_pub_topic':'/camera/depth/image_raw_filtered',  # 发布给其他节点的图像
          'depth_image_pub_topic4rviz2':'/camera/depth/image_raw_filtered4rviz2',  # 发布给rviz2的图像
          'extra_scale':1.0,  # 深度图缩放比例（部分机型需要）
          'range_min_m':0.26,  # 相机深度图的最小距离，单位米
          'range_max_m':3.0,  # 相机深度图的最大距离，单位米
          'kernel_types': ['Gaussian', 'Box'],  # Gaussian, Box, Laplacian, Median, UNKNOWN   处理核和处理顺序、kernel_size、sigma一一对应
          'kernel_sizes': [5, 3],  # 卷积核大小
          'sigma': [1.3, 0],  # 高斯核的标准差\后续其他核的标准差, 目前只有高斯核有效
          'filtered_time':2,  # 滤波次数
          'pub_img_m': True,  # 发布的图像是米制还是毫米制
          'show_steps_img': False  # 显示中间步骤图像

    }



    return LaunchDescription([

        # Launch arguments

        # Nodes to launch
        Node(
            package='opencv_depth', executable='depth_process', output='screen',
            parameters=[parameters])


    ])
