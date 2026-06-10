# 依赖安装

- json 依赖

```shell
sudo apt-get install nlohmann-json3-dev
```

- 手动启动命令
```shell

source /opt/ros/humble/setup.bash
source /data/ductcleanrob/install/setup.bash


ros2 launch sbus_tcp_process sbus_tcp_bringup.launch.py
ros2 launch robot_data_upload_tcp robot_data_upload_tcp.launch.py

```