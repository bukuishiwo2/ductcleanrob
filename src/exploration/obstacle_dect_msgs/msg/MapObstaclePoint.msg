# MapObstaclePoint.msg
std_msgs/Header header      # 消息体时间戳
bool flag_obstacle          # 判断前方是否存在障碍物
geometry_msgs/Point map_pt  # map坐标系下的障碍物坐标点
geometry_msgs/Point base_pt # base坐标系下的障碍物坐标点
float64 base_min_distance   # 最近障碍物点离机器人base系的欧式距离
float64 obstacle_width      # 凸出风口侧面的宽度