# DuctCleanRob
## 标定说明
标定相关的理论推导以及拓展知识请阅读知乎专栏文章：https://zhuanlan.zhihu.com/p/137501892 <br>
目前标定使用的是基于ROS的noetic版本，使用Ubuntu版本为20.04<br>
注意：首先要安装好ROS的noetic版本，可使用VMWare虚拟机(分配磁盘100G)、WSL安装相应的ROS系统,<br>
基于源码适配优化思岚单线激光雷达、相机标定版本已上传到 Gitlab同步，common分支<br>
#### 鱼香ROS一键安装 ROS
```bash
wget http://fishros.com/install -O fishros && . fishros
```
### 1、录制数据包并ROS2数据包转化为ROS1数据包
```bash
### 1、录制数据包
# 修改 record_bag.sh，选择需要进行标定的topic
ros2 bag record -o /data/ductcleanrob/data/bag/package_name /camera/left_ir/image_raw ...
# 修改第29行和最后一行package_name，进一步验证录制数据包是否成功
# 运行
./record_bag.sh
### 2、数据包转化ROS2->ROS1
# 修改convert_bag.sh文件
rosbags-convert --src /data/ductcleanrob/data/bag/package_name --dst /data/ductcleanrob/data/bag/package_name/package_name_ros1.bag --dst-typestore ros1_noetic
# 运行
./convert_bag.sh
```
### 2、相机camera、IMU标定
#### 1、源码编译
```bash
sudo mkdir kalibr_ws && cd kalibr_ws
mkdir src && cd src
git clone https://github.com/ethz-asl/kalibr.git
cd ../../
export MAKEFLAGS="-j2"          # 设置编译占用内核情况，内核过大易出现编译中占用内存过高出现卡死现象
catkin_make -DCMAKE_BUILD_TYPE=Release
# 安装python依赖
apt install python3-wxgtk4.0
pip config set global.index-url https://pypi.mirrors.ustc.edu.cn/simple/
pip install igraph
pip install scipy


```
#### 2、配置config文件
```bash
cd kalibr_ws/src/kalibr/
mkdir mkdir config && cd config
# 创建 Apriltag.yaml(以下为yaml文件内容)
target_type: 'aprilgrid' #gridtype
tagCols: 6               #number of apriltags
tagRows: 6               #number of apriltags
tagSize: 0.055           #size of apriltag, edge to edge [m]
tagSpacing: 0.2927       #ratio of space between tags to tagSize
                         #example: tagSize=2m, spacing=0.5m --> tagSpacing=0.25[-]
# 创建 imu.yaml(以下为yaml文件内容)
#IMU configuration for WIT sensor
accelerometer_noise_density: 2.0e-3     #[m/s^2/sqrt(Hz)]
accelerometer_random_walk: 3.0e-3       #[m/s^3/sqrt(Hz)]
gyroscope_noise_density: 1.6e-4         #[rad/s/sqrt(Hz)]
gyroscope_random_walk: 1.9e-5           #[rad/s^2/sqrt(Hz)]
rostopic: /imu/data
update_rate: 100.0                      #[Hz]
```
#### 3、运行标定
```bash

### 1、使用kalibr进行相机内参的标定 单目
rosrun kalibr kalibr_calibrate_cameras \
    --target /home/zhu/kalibr_workspace/src/kalibr/config/Apriltag.yaml \
    --bag /home/zhu/kalibr_workspace/bags/camera_imu_03_ros1.bag \
    --models pinhole-radtan \
    --topics /camera/color/image_raw \

### 2、使用kalibr进行ir相机内参的标定 双目红外
rosrun kalibr kalibr_calibrate_cameras \
    --target /home/zhu/kalibr_workspace/src/kalibr/config/checkerboard.yaml \
    --bag /home/zhu/kalibr_workspace/src/data/camera_ir_imu/camera_ir_imu03_ros1.bag \
    --models pinhole-radtan pinhole-radtan \
    --topics /camera/left_ir/image_raw /camera/right_ir/image_raw  \
    --show-extraction

### 2、使用kalibr进行stereo相机内参的标定 双目
rosrun kalibr kalibr_calibrate_cameras \
    --target /home/zhu/kalibr_workspace/src/kalibr/config/Apriltag.yaml \
    --bag /home/zhu/kalibr_workspace/bags/stereo/stereo_camera_04_ros1.bag \
    --models pinhole-radtan pinhole-radtan \
    --topics /stereo/left/image_raw /stereo/right/image_raw  \
    --show-extraction

### 3、使用kalibr进行相机-IMU外参的标定 单目 + IMU
rosrun kalibr kalibr_calibrate_imu_camera \
    --target /home/zhu/kalibr_workspace/src/kalibr/config/Apriltag.yaml \
    --bag /home/zhu/kalibr_workspace/bags/camera_imu_03_ros1.bag \
    --cam /home/zhu/kalibr_workspace/bags/camera_imu_03_ros1-camchain.yaml \
    --imu /home/zhu/kalibr_workspace/src/kalibr/config/imu.yaml \
    --imu-models scale-misalignment \
    --timeoffset-padding 0.1

### 4、使用kalibr进行ir相机-IMU外参的标定 红外 + IMU
rosrun kalibr kalibr_calibrate_imu_camera \
    --target /home/zhu/kalibr_workspace/src/kalibr/config/checkerboard.yaml \
    --bag /home/zhu/kalibr_workspace/src/data/camera_ir_imu/camera_ir_imu02_ros1.bag \
    --cam /home/zhu/kalibr_workspace/src/data/camera_ir_imu/camera_ir_imu02_ros1-camchain.yaml \
    --imu /home/zhu/kalibr_workspace/src/kalibr/config/imu.yaml \
    --imu-models scale-misalignment \
    --timeoffset-padding 0.1
```
### 3、单线激光雷达、相机camera标定
#### 1、编译源码
```bash
# 1、git clone 源代码
git clone -b common http://ai.catictaikee.com:8090/taikee/ductcleanrob.git
# 2、删除多余功能包
cd ductcleanrob/src/
sudo rm -rf CMakeLists.txt optical_flow_driver stereo_camera_node
# 3、Camera Laser Calibration Tool 编译
cd ../						# 在ductcleanrob空间目录下进行编译
catkin_make -DCMAKE_BUILD_TYPE=Release
# 4、修改config/calibra_config_pinhole.yaml文件
# 根据数据包位置、保存路径和相机内参进行修改
savePath: "/your/path/"
bag_path: "/your/path/"
修改distortion_parameters、projection_parameters参数，表示为相机内参
# k1 = d[0], k2 = d[1], p1 = d[2], p2 = d[3]
# fx = K[0], fy = K[4], cx = K[2], cy = K[5]
/camera/color/camera_info
header:
  stamp:
    sec: 1770011267
    nanosec: 865483008
  frame_id: camera_color_optical_frame
height: 720
width: 1280
distortion_model: rational_polynomial
d:
- 0.009000302292406559
- -0.05413232371211052
- 0.0006113151903264225
- -1.9254086510045454e-05
- 0.03633642569184303
- 0.0
- 0.0
- 0.0
k:
- 694.7687377929688
- 0.0
- 640.416015625
- 0.0
- 694.1195068359375
- 362.1998291015625
- 0.0
- 0.0
- 1.0
```
#### 2、先运行 kalibr 检测图像二维码
```c++
# 先在保存路径下创建apriltag_pose.txt
cd ductcleanrob
source devel/setup.bash
roslaunch lasercamcal_ros kalibra_apriltag.launch 
# 查看apriltag_pose.txt文件是否存在数，存在表示解析相机pose正常
```
#### 3、再运行激光视觉外参数标定代码
会自动检测激光在标定板上的线段，并完成标定和保存结果。
```c++
roslaunch lasercamcal_ros calibra_offline.launch 
```
激光线条的自动获取如下图所示，其中<font color = red>红色部分</font>为激光检测到的标定板线段，请注意保持激光前方是空旷区域</br>
会生成result.csv和result.yaml文件，表示正常</br>
#### 4、验证结果
```c++
roslaunch lasercamcal_ros debug.launch 
rosbag play your_data.bag
```
#### 5、修改源码说明
```bash
cd src/CamLaserCalibraTool/src/
# utilities.cpp文件修改
# 对TranScanToPoints函数进行修改为思岚激光雷达正前方30°数据
# selectScanPoints.cpp文件修改
# 对AutoGetLinePts函数进行修改为适配思岚激光雷达,自动获取激光雷达数据进行标定匹配
```