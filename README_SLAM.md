# DuctCleanRob

# 工程结构
```shell
├── scripts                                 # 脚本目录
├── src                                     # 源码目录
	├── data                                # 数据存储目录
	├── ductcleanrob_cartographer			# cartographer SLAM(未使用)
	├── ductcleanrob_description			# 机器人urdf文件，发布机器人TF
	├── ductcleanrob_navigation2			# navigation2 启动文件(未使用)
	├── exploration							# 障碍物探索任务
		├── obstacle_dect					# 障碍物数据处理(障碍物探测、巡线自动驾驶、原地旋转180°)
		├── obstacle_dect_msgs				# 障碍物数据消息体类型
    ├── image2rtsp                          # 图片转视频功能包
	├── localization						# 机器人定位（未使用)
		├── robot_localization				# 扩展卡尔曼滤波融合定位(未使用)
	├── lpms_be2							# IMU ROS2功能包
	├── lpmsig1opensourcelib                # IMU SDK 
	├── m-explore-ros2						# 自主探索建图(未使用)
	├── motor_driver                   		# 底盘轮毂驱动+差速、麦克纳姆轮正逆运动学+达妙电机
	├── nav2_plugins           				# nav2 导航过程中用的插件(未使用)
	├── octomap_ros2						# 八叉树构建地图(未使用)
	├── opencv_depth						# 深度图像卷积滤波+凹陷坑洞检测
	├── OrbbecSDK_ROS2						# 奥比中光336相机驱动功能包 SDK
	├── open_vins							# 视觉惯性里程VIO，采用松耦合滤波(未使用)
	├── pcl_handle							# 点云滤波(未使用)
	├── points_reading						# 点云数据处理模块(未使用)
	├── robot_data_upload_tcp               # 设备和行驶数据上传
	├── ros2_socketcan                      # ROS2 CAN通信功能包
	├── rtabmap								# rtabmap 源码
	├── rtabmap_ros							# rtabmap ROS2功能包
	├── sbus_serial                         # SBUS串口通信功能包
	├── sbus_tcp_process					# sbus 图传遥控控制
	├── sllidar_ros2			  			# 思岚激光雷达驱动功能包 SDK
	├── turtlebot3_teleop                 	# 键盘控制测试
	├── mecanum_odometry					# 麦克纳姆轮里程计构建
```

### 1、motor_driver 功能包说明
```bash
├── src                                    # 源码目录
	├── Can								   # Can通讯驱动，指令下发
	├── DM_Motor						   # 达妙电机驱动模块
	├── H07213							   # 清洗臂上中控电机驱动
	├── M0601C_Motor					   # M0601C轮毂电机驱动(巡检、清洗机器人使用)
	├── M1502E_Motor					   # M1502E轮毂电机驱动(未使用)
	├── RobSride_Motor					   # 灵足时代关节电机(未使用)
	├── batter_level_driver.cpp			   # 电池通讯
	├── diff_drive_controller.cpp		   # 差速运动学构建里程计Node
	├── odometry.cpp					   # 差速运动学里程计计算
├── launch                                 # 启动文件目录
	├── base_robot.launch.py			   # 拉起机器人底盘、电池通讯、清洗臂启动文件(主启动文件)
	├── battery_driver.launch.py		   # 电池通讯启动文件
	├── diff_drive_controller.launch.py    # 差速运动学里程构建启动文件
	├── DM_can.launch.py				   # 清洗臂启动文件
	├── mecanum_drive_controller.launch.py # 麦克纳姆轮运动学里程构建启动文件
		├── mecanum_drive_controller # 麦克拉姆轮运动学里程构建
		├── imu						 # imu sdk包
	├── motor_driver.launch.py       #轮毂电机驱动
# 启动 ros2 launch motor_driver base_robot.launch.py
# PS: 设置轮毂电机编号，以激光雷达和相机位置为正前方，左上：id=1, 左下：id=3，右上：id=2, 右下:id=4
```

### 2、mecanum_odometry 功能包说明
```bash
# 麦克拉姆轮运动学里程构建源码
├── src                                    # 源码目录
	├── mecanum_odometry.cpp			   # 同步imu、电机编码数据并发布
	├── odometry.cpp					   # 计算里程
# 启动 ros2 launch mecanum_odometry mecanum_odometry.launch.py
```

### 3、exploration 探索障碍物检测及巡航模式说明
```bash
# 激光雷达数据处理+障碍检测+地图障碍物检测+巡航模式+原地旋转180°模式
├── obstacle_dect			   		   # 功能包
	├── launch						   # 启动文件目录
		├── laser_warning.launch.py			   # 激光前方障碍物距离信息，用于遥控端显示(主启动文件)
		├── center_alignment_mecanum.launch.py # 巡航模式(麦克拉姆轮)
		├── center_alignment.launch.py		   # 巡航模式(差速)
		├── map_obstacle_avoiding.launch.py	   # 获取障碍物坐标，分析是否进入局部避障模式
		├── map_obstacle_dect.launch.py		   # 2D栅格地图障碍物坐标解析
		├── sides_obstacle_dect.launch.py	   # 激光前、左、右障碍物距离信息及管道方向角计算
		├── turn.launch.py					   # 旋转180度模式
		├── nav_commander.launch.py			   # NAV2导航点设置(未使用)
	├── src							   # 源码目录
		├── autonomous_move_mecanum.cpp		   # 未使用
		├── center_alignment_mecanum_forward_no_stop.cpp # 麦克拉姆轮巡航模式(清洗机器人主要使用版本)
		├── center_alignment_mecanum_forward_old.cpp	 # 高交会演示版本：麦克拉姆轮巡航模式(未使用)
		├── center_alignment_node.cpp					 # 巡航模式(差速)，暂未使用
		├── laser_warning_node.cpp						 # 激光前方障碍物距离信息，用于遥控端显示
		├── map_save.cpp								 # 2D栅格地图保存
		├── nav_commander.cpp						     # NAV2导航点设置(未使用)
		├── obstacle_dect_sides_node.cpp				 # 激光前、左、右障碍物距离信息及管道方向角计算
		├── turn_in_place_node.cpp						 # 旋转180度模式
		├── map_obstacle_avoiding.cpp					 # 获取障碍物坐标，分析是否进入局部避障模式
		├── map_obstacle_dect.cpp						 # 2D栅格地图障碍物坐标解析
├── obstacle_dect_msgs				   # 消息体类型
	├── msg
		├── ArmCleanInfo.msg			   # 机械臂清扫信息
		├── ArmCleanUpdate.msg			   # 机械臂UI更新信息
		├── CarCleanInfo.msg			   # 机器人底盘运动巡航模式信息
		├── LaserWarning.msg			   # 激光雷达前方障碍物距离信息，用于遥控端显示
		├── LocalObstaclesInfo.msg		   # 2D栅格地图进入局部避障信息
		├── MapObstaclePoint.msg		   # 2D栅格地图解析障碍物坐标点信息
		├── ObstacleInfo.msg			   # 激光雷达前、左、右距离及左、右管壁相对角度信息
# 启动 ros2 launch obstacle_dect laser_warning.launch.py
# PS：2D栅格需要接收来自RTABMap的2D栅格地图及VO视觉里程数据
```
### 4、RTABMap SLAM 说明
```bash
github链接：
git clone https://github.com/introlab/rtabmap.git
git clone https://github.com/introlab/rtabmap_ros.git
├── rtabmap # SDK包源码，未有对底层需要修改情况，不进行修改
├── rtabmap_ros # slam主要ROS2功能包
	├── rtabmap_demos
		├── launch
			├── ductcleanrob
				├── ductcleanrob_real_rgbd_scan_setup.launch.py # slam(主启动文件)
				├── ductcleanrob_rgbd_scan.launch.py			# slam核心文件：数据同步->SLAM建图->VO视觉里程定位
				├── multiSensorFusion.launch.py					# imu数据同步到相机坐标系
RTABMap SLAM数据流：rtabmap_sync->rtabmap_slam->rtabmap_odom
# 启动 ros2 launch rtabmap_demos ductcleanrob_real_rgbd_scan_setup.launch.py
# PS：运行rtabmap slam之前需要进行IMU和相机之间的标定
```

### 5、imu2cam 功能包说明
imu到相机坐标系转换
```bash
├── launch				# 启动文件目录
	├── imu2cam.launch.py			# imu数据同步到相机坐标系
├── src 				# 源码目录
	├── imu2cam_node.cpp			# imu数据同步到相机坐标系
# 启动 ros2 launch imu2cam imu2cam.launch.py
# PS：需要修改config/imu2cam.yaml 中的T_ci、timeshift_cam0_to_imu0参数
# T_ci、timeshift_cam0_to_imu0参数由Kalibr标定可直接获得
```

### 7、laser_camera_generation 功能包说明
单线激光雷达到相机坐标系转换
```bash
├── launch				# 启动文件目录
	├── laser2cam.launch.py	# 单线激光数据同步到相机坐标系
├── src 				# 源码目录
	├── laser_camera_generation.cpp			# 单线激光数据同步到相机坐标系
# 启动 ros2 launch laser_camera_generation laser2cam.launch.py
# PS：需要修改config/results.yaml 中的内容
# 由CamLaserCalibraTool标定可直接获得results.yaml
```

### 8、opencv_depth功能包说明
```bash
├── launch				# 启动文件目录
	├── depression_detector.launch.py 		# 采用相机直出点云对凹陷坑洞进行检测及计算与机器人的距离
	├── depth_process.launch.py				# 相机直出深度图数据进行滤波处理
├── src 				# 源码目录
	├── depression_detector.cpp				# 采用相机直出点云对凹陷坑洞进行检测及计算与机器人的距离
	├── depth_process.cpp					# 相机直出深度图数据进行滤波处理
# 启动 ros2 launch opencv_depth depression_detector.launch.py
# 启动 ros2 launch opencv_depth depth_process.launch.py
# PS：凹陷坑洞进行检测需要接收来自相机的直出点云数据,需要修改相机SDK文件
# 在OrbbecSDK_ROS2/orbbec_camera/launch/gemini_330_series.launch.py中对enable_point_cloud设置为true
```

### 9、IMU 惯导构建说明
```bash
├── lpms_be2					# IMU ROS功能包启动
├── lpmsig1opensourcelib		# IMU SDK需要进行编译
# 需要先对lpmsig1opensourcelib sdk包进行编译
cd lpmsig1opensourcelib
mkdir build
cd build
cmake ..
make # 编译
# 将源码目录下的项目打包成一个标准的安装包
make package
# 安装生成的deb包至全局系统目录下
sudo dpkg -i libLpmsIG1_OpenSource-0.3.3-Linux.deb
# 启动 ros2 launch lpms_be2 lpms_be1_launch.py
```

### 10、sllidar_ros2 思岚激光雷达说明
```bash
# PS：思岚S2E激光雷达正前方为180°，正后方为0°
# 正前方往左侧逆时针方向为：-180°~0°
# 正前方往右侧顺时针方向为：180°~0°
# 启动 ros2 launch sllidar_ros2 sllidar_s2e_launch.py
```

### 11、基本核心数据交互功能图说明
总的核心功能数据流程图
![这是图片](slam_and_planner.png "Magic Gardens")</br>
slam内部数据流程图</br>
![这是图片](slam.png "Magic Gardens")

### 10、TO DO LIST
#### 1、一次任务结束后需要回退手动模式  turn_in_place_node.cpp
```bash
  void operation_mode_callback(const std_msgs::msg::Int32::SharedPtr operation_mode){ 
    // 判断操作模式
      operation_mode_ = operation_mode->data; // operation_mode_=5 进入旋转掉头模式
      if(operation_mode_==0) turn_counter_=2;
  }
```
#### 12、定位问题
```bash
1、封闭口端，相机图像为弱纹理情况，导致定位丢失
2、机器人旋转，相机图像变模糊、管道弱纹理、曝光，定位丢失
```

#### 13、ROS2 可视化指令说明
```bash
# 1、topic、tf数据可视化显示(需要进入到root下)
rviz2
# 2、GUI框架，通过插件的方式实现了各种各样的TF_Tree及Node数据流向等界面工具
rqt
# 3、监听5s tf_tree情况查看tf_tree结构
ros2 run tf2_tools view_frames
```