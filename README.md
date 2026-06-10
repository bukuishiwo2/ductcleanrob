# DuctCleanRob

# 工程结构
```shell
├── .vscode                                 # VS Code编辑器配置目录
├── build                                   # 构建文件目录
├── install                                 # 构建程序安装目录
├── log                                     # 日志输出目录
├── Log                                     # 历史日志备份目录
├── scripts                                 # 脚本目录
├── src                                     # 源码目录
	├── ductcleanrob_cartographer			# cartographer SLAM
	├── ductcleanrob_description			# 机器人urdf文件
	├── ductcleanrob_navigation2			# navigation2 启动文件
	├── exploration							# 障碍物探索任务
		├── obstacle_dect					# 障碍物数据处理(障碍物探测、巡线自动驾驶、原地旋转180°)
		├── obstacle_dect_msgs				# 障碍物数据消息体类型
    ├── image2rtsp                          # 图片转视频功能包
	├── imu2cam                          	# 
	├── laser_camera_generation             # 
	├── localization						# 机器人定位
	├── lpms_be2							# IMU ROS2功能包
	├── lpmsig1opensourcelib                # IMU SDK 
	├── m-explore-ros2						# 自主探索建图
	├── mecanum_odometry	                # 麦克纳姆轮里程计构建
	├── motor_driver                   		# 底盘轮毂驱动+四轮轮式差速里程计
	├── nav2_plugins           				# nav2 导航过程中用的插件
	├── octomap_ros2						# 八叉树构建地图
	├── open_vins      		                # 
	├── opencv_depth						# 深度图像卷积滤波
	├── OrbbecSDK_ROS2						# 奥比中光336相机驱动功能包
	├── pcl_handle							# 点云滤波
		├── robot_localization				# 卡尔曼滤波融合(imu+轮式里程计)
	├── points_reading						# 点云数据处理模块
	├── robot_data_upload_tcp               # 设备和行驶数据上传
	├── ros2_socketcan                      # ROS2 CAN通信功能包
	├── rtabmap								# rtabmap 源码
	├── rtabmap_ros							# rtabmap ROS2功能包
	├── sbus_tcp_process					# sbus 图传遥控控制
	├── sllidar_ros2			  			# 思岚激光雷达驱动功能包
	├── turtlebot3_teleop                 	# 键盘控制测试
├── build.sh                                # 构建脚本，所有包均使用此脚本进行构建
├── can_config.sh                           # CAN总线配置脚本
├── download.sh                             # 依赖包下载脚本
├── log.txt                                 # 运行日志文件
├── monitor_temp.sh                         # 温度监控脚本
├── README.md                               # 项目说明文档
├── README_说明.md							# 项目补充说明文档
├── save_grid_map.sh                        # 栅格地图保存脚本
├── save_pcd.sh                             # 点云地图保存脚本
```

## 快速开始

### 编译
```shell

PROJECT_DIR="/data/ductcleanrob"
cd ${PROJECT_DIR}
# 打开build.sh 替换你需要编译的包，首次依次构建所有功能包.
bash build.sh
```

### systemd管理
```shell
sudo cp scripts/*.service /etc/systemd/system/
systemctl daemon-reload


# 重新启动
systemctl restart robot-start.service
systemctl restart robot-arm.service
systemctl restart robot-obs-dect.service
systemctl restart robot-nav-start.service
systemctl restart robot-data-upload.service
systemctl restart robot-sllidar-start.service
systemctl restart robot-camera.service
systemctl restart robot-rtsp.service
systemctl restart robot-slam.service
systemctl restart ros-log-prune.service
systemctl restart robot-setup-can.service
systemctl restart robot-sbus.service

# 开机自启动
systemctl enable robot-start.service
systemctl enable robot-arm.service
systemctl enable robot-obs-dect.service
systemctl enable robot-nav-start.service
systemctl enable robot-data-upload.service
systemctl enable robot-sllidar-start.service
systemctl enable robot-rtsp.service
systemctl enable robot-camera.service
systemctl enable robot-slam.service
systemctl enable ros-log-prune.service
systemctl enable robot-setup-can.service
systemctl enable robot-sbus.service

# 关闭开机自启动
systemctl disable robot-start.service
systemctl disable robot-arm.service
systemctl disable robot-obs-dect.service
systemctl disable robot-nav-start.service
systemctl disable robot-data-upload.service
systemctl disable robot-sllidar-start.service
systemctl disable robot-rtsp.service
systemctl disable robot-camera.service
systemctl disable robot-slam.service
systemctl disable ros-log-prune.service
systemctl disable robot-setup-can.service
systemctl disable robot-sbus.service

# 启动
systemctl start robot-start.service
systemctl start robot-arm.service
systemctl start robot-obs-dect.service
systemctl start robot-nav-start.service
systemctl start robot-data-upload.service
systemctl start robot-sllidar-start.service
systemctl start robot-camera.service
systemctl start robot-rtsp.service
systemctl start robot-slam.service
systemctl start ros-log-prune.service
systemctl start robot-setup-can.service
systemctl start robot-sbus.service

# 停止
systemctl stop robot-start.service
systemctl stop robot-arm.service
systemctl stop robot-obs-dect.service
systemctl stop robot-nav-start.service
systemctl stop robot-data-upload.service
systemctl stop robot-sllidar-start.service
systemctl stop robot-camera.service
systemctl stop robot-rtsp.service
systemctl stop robot-slam.service
systemctl stop ros-log-prune.service
systemctl stop robot-setup-can.service
systemctl stop robot-sbus.service



# 状态查看
systemctl status robot-start.service
systemctl status robot-arm.service
systemctl status robot-obs-dect.service
systemctl status robot-nav-start.service
systemctl status robot-data-upload.service
systemctl status robot-sllidar-start.service
systemctl status robot-rtsp.service
systemctl status robot-camera.service
systemctl status robot-slam.service
systemctl status ros-log-prune.service
systemctl status robot-setup-can.service
systemctl status robot-sbus.service

# 日志查看
## 查看实时日志(如果不需要查看实时日志，可以直接把-f去掉)
journalctl -u robot-start.service -f
journalctl -u robot-arm.service -f
journalctl -u robot-obs-dect.service -f
journalctl -u robot-nav-start.service -f
journalctl -u robot-data-upload.service -f
journalctl -u robot-sllidar-start.service -f
journalctl -u robot-camera.service -f
journalctl -u robot-rtsp.service -f
journalctl -u robot-slam.service -f
journalctl -u ros-log-prune.service -f
journalctl -u robot-setup-can.service -f
journalctl -u robot-sbus.service -f

# 串口监控脚本启动命令
nohup bash /data/ductcleanrob/scripts/monitor.sh &
```

## Add your files (上传项目)
```
# vscode ssh 远程连接NUC端
cd /data/ductcleanrob/
git config --global --add safe.directory /data/ductcleanrob
git config --global user.name "你的用户名" 
git config --global user.email "你的邮箱" 
git add .      # .表示当前文件夹下所有文件, file 表示上传单个文件
git commit -m '你提交版本说明' 
git remote add origin http://ai.catictaikee.com:8090/taikee/ductcleanrob.git
git checkout -b branch
git push origin branch
```

## Clone this project(克隆项目)
```
# vscode ssh
cd /data/
git clone http://ai.catictaikee.com:8090/taikee/ductcleanrob.git
```

## Downloads the necessary extention packages(下载必要的扩展包)
```
sudo ./download.sh
已有权限直接运行
./download.sh
sudo dos2unix *.sh
```

## 需要下载的扩展包统一放入到 download.sh文件中
```bash
# /data/ductcleanrob
vim download.sh
```

## Build(项目编译)
```
cd ductcleanrob/
export MAKEFLAGS="-j4" # Can be ignored if you have a lot of RAM (>16GB)
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "source /home/orangepi/ducltceanrob/install/setup.sh" >> ~/.bashrc
source ~/.bashrc
```

## Configuration can0 port bitrate (配置can0波特率)
```
cd ductcleanrob/
sudo ./can_config.sh # 输入波特率
```

## TODO 启动机器人底盘
```
ros2 launch motor_driver base_robot.launch.py
```

## 奥比中光 366相机启动
```
ros2 launch orbbec_camera gemini_330_series.launch.py
```

## 导航navigation2
```
ros2 launch rtabmap_demos ductcleanrob_real_rgbd_scan_setup.launch.py
ros2 launch ductcleanrob_navigation2 navigation2.launch.py slam:=True use_sim_time:=False
ros2 service call /reset_odom std_srvs/srv/Empty {} # 里程计重启server
ros2 service call /rtabmap/reset std_srvs/srv/Empty {} # rtabmap重启server
ros2 service call /pause_odom std_srvs/srv/Empty {} # 停止接收pause_odom
ros2 service call /rtabmap/pause std_srvs/srv/Empty {} # 停止接收pause_slam
ros2 service call /rtabmap/resume std_srvs/srv/Empty {}
ros2 service call /resume_odom std_srvs/srv/Empty {}
```

## ros2数据包录制
```
ros2 bag record -o /data/ductcleanrob/src/data/ros2_rtab_bag /scan /odometry/filtered /imu/data /tf /tf_static /camera/color/image_raw /camera/color/camera_info /camera/depth/image_raw /camera/depth/points
```

### 启动文件和脚本
```shell
# 启动的shell脚本统一放到`/data/ductcleanrob`目录下
3 systemd管理的脚本`/data/ductcleanrob`目录下原始文档，实际生效目录`/etc/systemd/system`目录下
root@orangepi5plus:/home/orangepi/ductcleanrob# ls -l *robot*.sh
-rwxr-xr-x 1 root root 1114  6月  2 14:33 robot-sllidar-start.sh
-rwxr-xr-x 1 root root 1104  6月  2 11:27 robot-data-upload-start.sh
-rwxr-xr-x 1 root root 1055  6月  2 17:05 robot-nav-start.sh
-rwxr-xr-x 1 root root 1067  6月  2 22:11 robot-obs-dect.sh
-rwxr-xr-x 1 root root 1043  6月  2 11:24 start-robot.sh
root@orangepi5plus:/home/orangepi/ductcleanrob# ls -l  *robot*service
-rw-r--r-- 1 root root 267  6月  2 18:23 robot-sllidar-start.service
-rw-r--r-- 1 root root 272  6月  2 18:23 robot-data-upload.service
-rw-r--r-- 1 root root 264  6月  2 18:23 robot-nav-start.service
-rw-r--r-- 1 root root 263  6月  2 20:14 robot-obs-dect.service
-rw-r--r-- 1 root root 346  6月  2 18:23 robot-start.service
```

## 数据回放plotjuggler
```
# 打开plotjuggler
# 打开图表模板
# Layout -> Open Layout -> /home/duct/1.xml
# Streaming -> Start -> Add ROS topic -> 将需要的话题左键拖进 选中xy右键拖动可出轨迹图 注意buffer大小
```

## OpenVINS
```
# root用户下
#单目rgb+imu:
ros2 launch ov_msckf subscribe.launch.py config_path:="/data/ductcleanrob/src/open_vins/config/ductcleanrob/estimator_config.yaml" 
#双目红外+imu:
ros2 launch ov_msckf subscribe_ir.launch.py config_path:="/data/ductcleanrob/src/open_vins/config/ductcleanrob_ir/estimator_config.yaml" 
#rviz2:
ros2 run rviz2 rviz2 -d /data/ductcleanrob/src/open_vins/ov_msckf/launch/display_ros2.rviz
```

```bash
.service文件，复制到/usr/lib/systemd/system下
# 编译时遇到问题,无法运行.sh文件：
chmod +x xxx.sh
colcon build没有权限：
sudo chmod +x /data/ductcleanrob
```

```bash
绑定USB口设备
-lsusb                                              // 查看设备的idVendor和idProduct
-udevadm info -a -n /dev/ttyUSB0                    // 查看KERNELS内容，仅对于多个同种芯片同时使用的情况需要
-sudo nano /etc/udev/rules.d/99-usb-serial.rules    // 创建udev规则
-sudo cp 99-usb-serial.rules /etc/udev/rules.d/
对应写入
-SUBSYSTEM=="tty", KERNELS=="1-2.1", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="ttyUSB_sbus"
-SUBSYSTEM=="tty", KERNELS=="1-2.4", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="ttyUSB_Relay"
测试，在终端中输入指令重启规则后，重新拔插USB
sudo udevadm control --reload-rules
sudo udevadm trigger
查看
-ls -l /dev/ttyUSB*
-ls -l /dev/ttyUSB_sbus 
修改sbus_cmd_control_node.cpp内的path即可
```
```bash
orbbec_camera lock文件位置： 
lock_path = "/dev/shm/orbbec_device_lock"
# 相同 ch340芯片串口无法出现问题
sudo apt remove brltty
```