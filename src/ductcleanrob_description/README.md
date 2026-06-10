# ductcleanrob在gazebo的仿真

## 编译及运行
```
# 运行前先编译，编译完成后将工作空间中的install/setup.bash添加入环境变量/或在terminal中source
colcon build --select-package ductcleanrob_description
sudo vim ~/.bashrc
# 添加source install/setup.bash

# 运行launch文件
# 自建简单矩形管道下：
ros2 launch ductcleanrob_description ductcleanrob_gazebo_world.launch.py
# 管道模拟环境下： 
# 当前有两种管道模拟环境，分别为simu_envir_v1.world和simu_envir_v2.world
ros2 launch ductcleanrob_description simu_envir_world.launch.py

检查缺少其他库，则安装；若系统找不到.so插件，运行
source /usr/share/gazebo/setup.bash
```

### 遥控控制
```
运行launch
ros2 launch ductcleanrob_description ductcleanrob_gazebo_world.launch.py
ros2 launch ductcleanrob_description simu_envir_world.launch.py

新开终端进行遥控控制  速度基于teleop_keyboard限制，最大速度在此文件中更改
ros2 run turtlebot3_teleop teleop_keyboard

```

```
# ductcleanrob已配备激光雷达、深度相机

topic list:
/clock
/gazebo_ros_imu_sensor/out
/gazebo_ros_laser_controller/out
/joint_states
/orbbec_astra_rgb/camera_info
/orbbec_astra_rgb/depth/camera_info
/orbbec_astra_rgb/depth/image_raw
/orbbec_astra_rgb/image_raw
/orbbec_astra_rgb/points
/parameter_events
/performance_metrics
/robot_description
/rosout
/tf
/tf_static
```
