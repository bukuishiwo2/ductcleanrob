echo "[INFO] Start building "
# colcon build --symlink-install --packages-select obstacle_dect

#colcon build --symlink-install --packages-select rtabmap_demos
colcon build  --packages-select  obstacle_dect_msgs

# motor_driver imu2cam laser_camera_generation sbus_tcp_process opencv_depth           
# nav_bringup mapping_bringup sbus_serial robot_data_upload exploration_laser obstacle_dect image2rtsp  robot_data_upload_tcp sbus_tcp_process obstacle_dect_msgs
# rtabmap_msgs rtabmap_conversions rtabmap_rviz_plugins rtabmap_sync rtabmap_util rtabmap_odom rtabmap_slam rtabmap_viz  rtabmap
echo "[INFO] Build Done " 

source install/setup.bash

echo "[INFO] OK!"

cb nav_bringup
cb mapping_bringup
cb sbus_serial
cb robot_data_upload
cb exploration_laser
cb obstacle_dect
cb image2rtsp
cb robot_data_upload_tcp
cb sbus_tcp_process
cb obstacle_dect_msgs
