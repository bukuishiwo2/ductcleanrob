sudo apt-get update 
sudo apt install python3-colcon-common-extensions 
sudo apt install ros-humble-can-msgs
sudo apt install ros-humble-ros2-socketcan
sudo apt-get install -y libyaml-cpp-dev 
sudo apt-get install -y libpcap-dev
sudo apt install ros-humble-joy*
sudo apt install ros-humble-asio-cmake-module 
sudo apt install ros-humble-serial-driver 
sudo apt-get install ros-humble-angles
sudo apt-get install ros-humble-geographic-msgs
sudo apt-get install libgeographic-dev
sudo apt-get install ros-humble-pcl-*
sudo apt install ros-humble-perception-pcl \
  	   ros-humble-pcl-msgs \
  	   ros-humble-vision-opencv \
  	   ros-humble-xacro
sudo apt-get install libboost-all-dev cmake libtbb-dev
sudo apt-get install ros-humble-gtsam
sudo apt-get install libabsl-dev
sudo apt-get install libceres-dev
sudo apt-get install liblua5.3-dev
sudo apt-get install libprotobuf-dev protobuf-compiler
sudo apt-get install libcairo2-dev
sudo apt install ros-${ROS_DISTRO}-nav2*
sudo apt install ros-${ROS_DISTRO}-libg2o
sudo apt install libgflags-dev nlohmann-json3-dev  \
				 ros-${ROS_DISTRO}-image-transport  ros-${ROS_DISTRO}-image-transport-plugins ros-${ROS_DISTRO}-compressed-image-transport \
				 ros-${ROS_DISTRO}-image-publisher ros-${ROS_DISTRO}-camera-info-manager \
				 ros-${ROS_DISTRO}-diagnostic-updater ros-${ROS_DISTRO}-diagnostic-msgs ros-${ROS_DISTRO}-statistics-msgs \
				 ros-${ROS_DISTRO}-backward-ros libdw-dev
sudo apt install -y v4l-utils
sudo apt-get install libgstreamer-plugins-base1.0-dev libgstreamer-plugins-good1.0-dev libgstreamer-plugins-bad1.0-dev libgstrtspserver-1.0-dev gstreamer1.0-plugins-ugly gstreamer1.0-plugins-bad
sudo apt-get install ros-${ROS_DISTRO}-usb-cam
sudo apt install ros-humble-rmw-cyclonedds-cpp
sudo apt install radeontop
sudo apt install gstreamer1.0-vaapi mesa-va-drivers libva-drm2 libva-x11-2 vainfo
sudo usermod -aG video,render $USER