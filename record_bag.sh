echo "[INFO] Start playing!"
echo "========================================="
echo "      IMU-相机标定数据采集"
echo "========================================="
echo "设备布置检查列表："
echo "  ☐ 标定板已固定在墙上/桌面"
echo "  ☐ 相机和IMU刚性连接"
echo "  ☐ 光照充足且稳定"
echo "  ☐ 标定板完全可见且平整"
echo ""
echo "运动要求："
echo "  - 移动相机+IMU组合体,保持标定板静止"
echo "  - 缓慢平滑运动，避免急停急转"
echo "  - 保持标定板在视野内"
echo "  - 包含6自由度运动"
echo "  - 总时长:90-120秒"
echo ""

read -p "确认所有准备工作完成,按Enter开始录制..."

echo "开始录制数据包..."
# timeout 120s ros2 bag record -o /data/ductcleanrob/src/data/bag/camera_imu /imu/data /camera/color/image_raw
# ros2 bag record -o /data/ductcleanrob/data/bag/camera_imu_03 /imu/data /camera/color/image_raw /camera/gyro_accel/sample
# ros2 bag record -o /data/ductcleanrob/data/bag/camera_ir_04 /camera/left_ir/image_raw /camera/right_ir/image_raw
# ros2 bag record -o /data/ductcleanrob/data/bag/camera_laser_01 /scan /camera/color/image_raw

ros2 bag record -o /data/ductcleanrob/src/data/bag/camera_imu_01 /imu/data /camera/color/image_raw /scan

echo ""
echo "数据采集完成！"
echo "文件保存为: camera_imu_01"
echo ""
echo "数据统计："
ros2 bag info /data/ductcleanrob/data/bag/camera_imu_01