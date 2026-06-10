std_msgs/Int8MultiArray clean_area # 清洗的区域
bool    debug # 是否开启debug
bool    re_measurement # 是否重新测量计算清晰区域
bool    auto_mode # 是否自动模式
bool    pause  # 是否暂停
bool    query_confirm # 查询确认
bool    go_back # 一键返航
std_msgs/Header header
float64 arm_pitch_speed_set        #机械臂俯仰角速度                类型：float64                默认值：0.40f （rad/s）
float64 arm_yaw_speed_set          #机械臂偏航角速度                类型：float64                默认值：0.25f （rad/s
float64 forward_speed
float64 tao_m1_set                  #机械臂偏航输出力矩设定                        类型：float64                默认值：0.040f 
float64 tao_m2_min          #机械臂偏航输出力矩最小值                        类型：float64                默认值：0.002f 
float64 tao_m2_max         #机械臂偏航输出力矩最大值                        类型：float64                默认值：0.010f 
