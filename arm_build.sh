echo "[INFO] Start building "
# colcon build --symlink-install --packages-select obstacle_dect

colcon build --symlink-install --packages-select ductcleanrob_arm

# motor_driver imu2cam laser_camera_generation           
# nav_bringup mapping_bringup sbus_serial robot_data_upload exploration_laser obstacle_dect image2rtsp  robot_data_upload_tcp sbus_tcp_process
echo "[INFO] Build Done " 

source install/setup.bash

echo "[INFO] OK!"



# // --- 计时开始 ---
# auto start = std::chrono::high_resolution_clock::now();

# // --- 计时结束 ---
# auto end = std::chrono::high_resolution_clock::now();

# // --- 计算差值并转换单位 ---
# // 可以转换为: microseconds (微秒), milliseconds (毫秒), seconds (秒)
# auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);

# // --- 输出结果 ---
# // 注意：频繁打印可能会本身增加循环耗时，正式跑高频循环时建议每隔 N 次打印一次
# std::cout << "本次循环耗时: " << duration.count() << " 微秒" << std::endl;

# // 如果想看毫秒：
# double ms = duration.count() / 1000.0;
# std::cout << "耗时: " << ms << " ms" << std::endl;