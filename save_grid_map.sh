# ros2 run nav2_map_server map_saver_cli -t /projected_map -f src/nav_bringup/map/office_2 --fmt pgm  # octomap
ros2 run nav2_map_server map_saver_cli -t /slam_map -f src/nav_bringup/map/duct1 --fmt png
echo "[INFO] Start building "
colcon build --symlink-install --packages-select nav_bringup
echo "[INFO] Build Done "

source install/setup.bash

echo "[INFO] OK!"