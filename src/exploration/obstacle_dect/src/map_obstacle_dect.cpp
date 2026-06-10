/**
 * @file map_obstacle_dect.cpp
 * @brief 基于占用栅格地图的前方障碍物检测节点
 *
 * 功能概述：
 *   在机器人正前方定义一个可配置的矩形检测区域，扫描占用栅格地图中超过阈值的栅格，
 *   识别为障碍物，计算最近障碍物点及障碍物宽度，发布给下游避障模块。
 *   同时管理 RTAB-Map 的启动/暂停，并根据避障状态动态调整检测矩形尺寸。
 *
 * 核心算法：
 *   1. 通过 TF 获取 map->base_footprint 变换
 *   2. 将矩形四角从 base 坐标系投影到 map 坐标系，取包围盒减少遍历范围
 *   3. 遍历包围盒内栅格，逐点判断是否在矩形内且占用值超过阈值
 *   4. 对检测到的障碍物点，按 Y 轴最大值选取最近点，计算障碍物宽度
 *
 * 话题订阅：
 *   - "grid_prob_map"：占用栅格地图
 *   - "output/sbus/operation_mode"：操作模式
 *   - "odom_info"：RTAB-Map 里程计状态
 *   - "robot/control/slambutton"：RTAB-Map 启停控制
 *   - "map/local_obstacles_info"：局部避障状态（用于动态调整检测矩形）
 *   - "/robot/control/robot_control"：机器人控制信息
 *
 * 话题发布：
 *   - "map_obstacle_dect/front_obstacles"：障碍物可视化 Marker（RViz）
 *   - "map_obstacle_dect/front_obstacles_point"：最近障碍物点信息（供避障模块使用）
 *
 * 参数：
 *   - map_topic：地图话题名，默认 "grid_prob_map"
 *   - rect_length：检测矩形长度（m），默认 2.0
 *   - rect_left_width：检测矩形左侧宽度（m），默认 0.1
 *   - rect_right_width：检测矩形右侧宽度（m），默认 0.30
 *   - occ_thresh：占用阈值，默认 40
 *   - stride：扫描步长（跳格数），默认 1
 *   - filter_obstacle_points：过滤障碍物点数阈值，默认 15
 *   - frequency：检测频率（Hz），默认 10
 *   - debug：调试模式开关，默认 false
 */

#include "obstacle_dect/map_obstacle_dect.hpp"

namespace ductcleanrob_explore
{
/**
 * @brief 构造函数：初始化节点参数、TF、订阅/发布、定时器
 */
mapObstacleDect::mapObstacleDect() : Node("map_obstacle_dect_node"){
    // 初始化 TF 缓冲区和监听器
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    // 声明 ROS 参数
    this->declare_parameter("map_topic", "grid_prob_map");        // 地图话题
    this->declare_parameter("rect_length", 2.0);                  // 矩形长度（m）
    this->declare_parameter("rect_left_width", 0.1);              // 矩形左侧宽度（m）
    this->declare_parameter("rect_right_width", 0.30);            // 矩形右侧宽度（m）
    this->declare_parameter("occ_thresh", 40);                    // 占用阈值
    this->declare_parameter("stride", 1);                         // 扫描步长
    this->declare_parameter("filter_obstacle_points", 15);        // 过滤障碍物点数阈值
    this->declare_parameter("debug", false);                      // 调试模式

    // 读取参数
    this->get_parameter("map_topic", map_topic_);
    this->get_parameter("rect_length", rect_length_);
    this->get_parameter("rect_left_width", rect_left_width_);
    this->get_parameter("rect_right_width", rect_right_width_);
    this->get_parameter("occ_thresh", occ_thresh_);
    this->get_parameter("filter_obstacle_points", filter_obstacle_points_);
    this->get_parameter("stride", stride_);
    this->get_parameter("debug", debug_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

    // 订阅占用栅格地图
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "grid_prob_map", qos, std::bind(&mapObstacleDect::mapCallback, this, std::placeholders::_1));

    // 订阅操作模式（1=左巡线，2=直行，3=右巡线）
    operation_mode_sub_ = create_subscription<std_msgs::msg::Int32>(
      "output/sbus/operation_mode", qos, std::bind(&mapObstacleDect::operationModeCallback,
        this, std::placeholders::_1));

    // 订阅 RTAB-Map 里程计状态，用于检测里程计是否丢失
    rtabOdom_sub_ = create_subscription<rtabmap_msgs::msg::OdomInfo>(
      "odom_info", qos, std::bind(&mapObstacleDect::rtabOdomInfoCallback,
        this, std::placeholders::_1));

    // 发布前方障碍物可视化 Marker（RViz）
    front_obs_pub_ = create_publisher<visualization_msgs::msg::Marker>(
      "map_obstacle_dect/front_obstacles", qos);

    // 发布前方最近障碍物点信息，供下游避障模块使用
    map_obs_pt_pub_ = create_publisher<obstacle_dect_msgs::msg::MapObstaclePoint>(
      "map_obstacle_dect/front_obstacles_point", qos);

    // 订阅 RTAB-Map 启停控制信号（debug 模式下使用）
    rtabmap_mode_sub_ = create_subscription<std_msgs::msg::Bool>(
      "robot/control/slambutton", qos, std::bind(&mapObstacleDect::rtabmapModeCallback,
        this, std::placeholders::_1));

    // 订阅局部避障状态，用于动态调整检测矩形尺寸
    local_obstacles_info_sub_ = create_subscription<obstacle_dect_msgs::msg::LocalObstaclesInfo>(
      "map/local_obstacles_info", qos, std::bind(&mapObstacleDect::localObsInfoCallback,
        this, std::placeholders::_1));

    // 订阅机器人控制信息（自动/手动模式、清洁区域等）
    robot_control_sub_ = this->create_subscription<obstacle_dect_msgs::msg::RobotControl>(
      "/robot/control/robot_control", qos, std::bind(&mapObstacleDect::robotControlCallback,
      this, std::placeholders::_1));

    // 创建 RTAB-Map 服务客户端
    rtabmap_map_client_       = this->create_client<std_srvs::srv::Empty>("rtabmap/reset");
    rtabmap_odom_client_      = this->create_client<std_srvs::srv::Empty>("reset_odom");
    rtabmap_pause_client_     = this->create_client<std_srvs::srv::Empty>("rtabmap/pause");
    rtabmap_resume_client_    = this->create_client<std_srvs::srv::Empty>("rtabmap/resume");
    rtabmap_odom_pause_client_  = this->create_client<std_srvs::srv::Empty>("pause_odom");
    rtabmap_odom_resume_client_ = this->create_client<std_srvs::srv::Empty>("resume_odom");

    // 设置检测频率并创建定时器
    frequency_ = this->declare_parameter("frequency", 10.0);
    auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(1.0 / frequency_));
    front_scan_timer_ = this->create_wall_timer(
        period, std::bind(&mapObstacleDect::dectFrontRectTimerCb, this));

    // 初始化时间变量
    last_avoiding_time_       = rclcpp::Time(0, 0, this->get_clock()->get_clock_type()); // 上次避障时间
    last_local_avoiding_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type()); // 上次局部避障时间
    manual_mode_start_time_   = rclcpp::Time(0);                                         // 手动模式开始时间

    // 初始化机器人检测宽度（与参数一致）
    robot_left_width_  = rect_left_width_;
    robot_right_width_ = rect_right_width_;

    RCLCPP_INFO(this->get_logger(), "mapObstacleDect setup success! 😊");

    // debug 模式下打开 CSV 文件记录障碍物点数据
    if(debug_){
      obstacles_point_csv_file_.open("/data/ductcleanrob/src/data/map_obstacles_point.csv", std::ios::app);
      if(!obstacles_point_csv_file_.is_open()){
        RCLCPP_INFO(this->get_logger(), "Unable to open obstacles_point.csv");
      } else{
          if(obstacles_point_csv_file_.tellp() == 0){
            // 写入 CSV 表头
            obstacles_point_csv_file_ << "time, map_pt: x, map_pt: y, base_pt: x, base_pt: y, base_min_distance" << std::endl;
          }
      }
    }
}

/**
 * @brief 析构函数：关闭 debug CSV 文件
 */
mapObstacleDect::~mapObstacleDect(){
    if(debug_){
        if(obstacles_point_csv_file_.is_open()){
            obstacles_point_csv_file_.close();
        }
    }
}

/**
 * @brief RTAB-Map 启停控制回调（仅 debug 模式生效）
 *
 * 收到 true 时初始化 RTAB-Map（重置并恢复），收到 false 时暂停。
 * @param msg Bool 消息，true=启动，false=暂停
 */
void mapObstacleDect::rtabmapModeCallback(const std_msgs::msg::Bool::SharedPtr msg){
    if(!robot_control_info_.debug) return; // 非 debug 模式直接返回
    if (msg->data){
        if(!rtabmap_init_){
            rtabmap_init_ = msg->data;
            initRTABMap(); // 初始化 RTAB-Map
        }
    }else if(msg->data==false){
        if(rtabmap_init_){
            rtabmap_init_ = msg->data;
            pauseRTABMap(); // 暂停 RTAB-Map
        }
    }
}

/**
 * @brief 初始化 RTAB-Map：先恢复再重置地图和里程计
 */
void mapObstacleDect::initRTABMap(){
    rtabmapRequest(rtabmap_resume_client_);      // 恢复 RTAB-Map
    rtabmapRequest(rtabmap_odom_resume_client_); // 恢复里程计
    rtabmapRequest(rtabmap_map_client_);         // 重置地图
    rtabmapRequest(rtabmap_odom_client_);        // 重置里程计
    rtabmapRequest(rtabmap_map_client_);         // 再次重置地图（确保清空）
    RCLCPP_WARN(this->get_logger(), "initRTABMap");
}

/**
 * @brief 暂停 RTAB-Map 和里程计
 */
void mapObstacleDect::pauseRTABMap(){
    rtabmapRequest(rtabmap_pause_client_);      // 暂停 RTAB-Map
    rtabmapRequest(rtabmap_odom_pause_client_); // 暂停里程计
    RCLCPP_WARN(this->get_logger(), "pauseRTABMap");
}

/**
 * @brief 定时器回调：触发一次障碍物检测
 */
void mapObstacleDect::dectFrontRectTimerCb(){
    start();
}

/**
 * @brief 地图回调：缓存最新占用栅格地图
 * @param map 占用栅格地图消息
 */
void mapObstacleDect::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr map){
    map_ = map;
}

/**
 * @brief RTAB-Map 里程计状态回调：更新里程计是否丢失
 * @param msg OdomInfo 消息
 */
void mapObstacleDect::rtabOdomInfoCallback(const rtabmap_msgs::msg::OdomInfo::SharedPtr msg){
    odom_info_lost_ = msg->lost; // 里程计是否丢失
    odom_info_init_ = true;      // 标记里程计已初始化
}

/**
 * @brief 向指定 RTAB-Map 服务客户端发送空请求（异步）
 * @param client 服务客户端
 */
void mapObstacleDect::rtabmapRequest(rclcpp::Client<std_srvs::srv::Empty>::SharedPtr client){
    auto request = std::make_shared<std_srvs::srv::Empty::Request>();
    client->async_send_request(request);
}

/**
 * @brief 局部避障状态回调：根据避障状态动态调整检测矩形尺寸
 *
 * 避障中：缩小矩形（长度 0.6m，左右宽各 0.13m），避免误检
 * 避障结束超过 2s：恢复原始矩形尺寸
 *
 * @param msg 局部避障状态消息
 */
void mapObstacleDect::localObsInfoCallback(const obstacle_dect_msgs::msg::LocalObstaclesInfo::SharedPtr msg){
    local_avoiding_ = msg->local_avoiding;
    if(local_avoiding_){
        if((this->now() - last_local_avoiding_time_).seconds() > 1.5){
            // 避障期间缩小检测矩形，防止误触发
            rect_length_       = 0.6;
            robot_left_width_  = 0.13;
            robot_right_width_ = 0.13;
        }
        last_avoiding_time_ = this->now();
    }else{
        if((this->now() - last_avoiding_time_).seconds() > 2.0){
            if(operation_mode_==1){ // 左巡线模式
                rect_length_       = 0.8;
                robot_left_width_  = rect_left_width_;
                robot_right_width_ = rect_right_width_;
            }else if(operation_mode_==3){ // 右巡线模式（左右宽度互换）
                rect_length_       = 0.8;
                robot_left_width_  = rect_right_width_;
                robot_right_width_ = rect_left_width_;
            }
            last_local_avoiding_time_ = this->now();
        }
    }
}

/**
 * @brief 操作模式回调：更新操作模式，里程计丢失时自动重置
 * @param msg 操作模式消息
 */
void mapObstacleDect::operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg){
    operation_mode_ = msg->data;
    // 里程计丢失且处于有效操作模式时，自动重置 RTAB-Map
    if(odom_info_lost_ && operation_mode_>=1 && operation_mode_<=3){
        initRTABMap();
        RCLCPP_INFO(this->get_logger(), "odom_reset");
    }
}

/**
 * @brief 机器人控制信息回调：更新控制参数和清洁区域状态
 *
 * 检查所有清洁区域是否均为 9（表示空），更新 clean_area_empty_ 标志。
 * @param msg 机器人控制消息
 */
void mapObstacleDect::robotControlCallback(const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg){
    bool is_all_nines = true;
    size_t count = std::min(msg->clean_area.data.size(), (size_t)4); // 最多处理 4 个清洁区域
    if (count != 4) {
        is_all_nines = false; // 区域数量不足 4 个，不全为 9
    }
    for(size_t i=0; i<msg->clean_area.data.size(); i++){
        robot_control_info_.clean_area[i] = msg->clean_area.data[i];
        if(robot_control_info_.clean_area[i]!=9){
            is_all_nines = false; // 有区域不为 9
        }
    }
    clean_area_empty_ = is_all_nines; // 所有区域均为 9 时表示清洁区域为空

    robot_control_info_.debug         = msg->debug;
    robot_control_info_.re_measurement = msg->re_measurement;
    robot_control_info_.auto_mode     = msg->auto_mode;
    robot_control_info_.pause         = msg->pause;
    robot_control_init_ = true; // 标记控制信息已初始化
}

/**
 * @brief 主检测入口：根据模式决定是否执行障碍物检测
 *
 * debug 模式：操作模式 1~3 时直接检测
 * 非 debug 模式：
 *   - 自动模式：检测并管理 RTAB-Map 启动
 *   - 手动模式：清零障碍物信息，超过 1s 后暂停 RTAB-Map
 */
void mapObstacleDect::start(){
    if(!robot_control_init_) return; // 控制信息未初始化，跳过

    if(robot_control_info_.debug){ // debug 模式
        if(operation_mode_ < 1 || operation_mode_ >3){
            setMapObsPtsInfo(false, 0., 0., 0., 0., 0., 0.);
            return;
        }
        if (!map_ || map_->data.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Map not ready, skip front-rect scan.");
            return;
        }
        findObsAndVisual();
    }else{ // 非 debug 模式
        if(robot_control_info_.auto_mode){ // 自动模式
            if(operation_mode_==5){ // 操作模式 5 时不检测
                setMapObsPtsInfo(false, 0., 0., 0., 0., 0., 0.);
                return;
            }
            manual_mode_start_time_ = rclcpp::Time(0); // 清除手动模式计时

            // 从暂停状态恢复时重新初始化 RTAB-Map
            if(rtabmap_pause_init){
                initRTABMap();
                rtabmap_pause_init = false;
            }
            if (!map_ || map_->data.empty()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Map not ready, skip front-rect scan.");
                return;
            }
            findObsAndVisual();
        }else{ // 手动模式
            setMapObsPtsInfo(false, 0., 0., 0., 0., 0., 0.);
            if(!rtabmap_pause_init){
                if (manual_mode_start_time_.nanoseconds() == 0) {
                    manual_mode_start_time_ = this->now(); // 记录进入手动模式的时间
                }
                double elapsed_time = (this->now() - manual_mode_start_time_).seconds();
                if(elapsed_time>1.0){ // 手动模式超过 1s 后暂停 RTAB-Map
                    pauseRTABMap();
                    rtabmap_pause_init = true;
                }
            }
        }
    }
}

/**
 * @brief 查找障碍物并可视化
 *
 * 在前方矩形内查找障碍物点，过滤点数过少的噪声，
 * 找到最近障碍物点后发布信息并在 RViz 中可视化。
 */
void mapObstacleDect::findObsAndVisual(){
    std::vector<geometry_msgs::msg::Point> obstacles;
    bool findObstacles = findObstaclesInFrontRect(rect_length_, robot_left_width_, robot_right_width_,
                                                   obstacles, occ_thresh_, stride_);
    if (findObstacles) {
        visualizeFrontRectObstacles(obstacles, rect_length_, robot_left_width_, robot_right_width_);
        if(obstacles.size()<=filter_obstacle_points_) return; // 点数过少，视为噪声过滤

        geometry_msgs::msg::Point min_map_pt, min_base_pt;
        float obstacle_width;
        if(findMinDistanceObstacle(obstacles, min_map_pt, min_base_pt, obstacle_width)){
            visualizeMinDistancePoint(min_map_pt);
            setMapObsPtsInfo(findObstacles, min_map_pt.x, min_map_pt.y, min_base_pt.x, min_base_pt.y,
              float(std::hypot(min_base_pt.x, min_base_pt.y)), obstacle_width);
        }else{
            return;
        }
    } else {
        visualizeFrontRectObstacles({}, rect_length_, robot_left_width_, robot_right_width_);
    }
}

/**
 * @brief 构建并发布障碍物点信息消息
 *
 * @param flag_obstacle  是否检测到障碍物
 * @param map_pt_x       障碍物在 map 坐标系下的 x（m）
 * @param map_pt_y       障碍物在 map 坐标系下的 y（m）
 * @param base_pt_x      障碍物在 base 坐标系下的 x（m）
 * @param base_pt_y      障碍物在 base 坐标系下的 y（m）
 * @param min_dist       障碍物到机器人的最小距离（m）
 * @param width          障碍物宽度（m）
 */
void mapObstacleDect::setMapObsPtsInfo(bool flag_obstacle, float map_pt_x, float map_pt_y, float base_pt_x,
  float base_pt_y, float min_dist, float width){
    obstacle_dect_msgs::msg::MapObstaclePoint mop_msg;
    mop_msg.header.frame_id    = "map";
    mop_msg.header.stamp       = this->get_clock()->now();
    mop_msg.flag_obstacle      = flag_obstacle;
    mop_msg.map_pt.x           = map_pt_x;
    mop_msg.map_pt.y           = map_pt_y;
    mop_msg.base_pt.x          = base_pt_x;
    mop_msg.base_pt.y          = base_pt_y;
    mop_msg.base_min_distance  = min_dist;
    mop_msg.obstacle_width     = width;
    map_obs_pt_pub_->publish(std::move(mop_msg));
}

/**
 * @brief 将栅格坐标转换为世界坐标（取栅格中心）
 *
 * @param gx 栅格 X 索引
 * @param gy 栅格 Y 索引
 * @return 世界坐标系下的点
 */
geometry_msgs::msg::Point mapObstacleDect::cellCenterToWorld(int gx, int gy) const {
    geometry_msgs::msg::Point p;
    const auto &info = map_->info;
    p.x = (gx + 0.5) * info.resolution + info.origin.position.x;
    p.y = (gy + 0.5) * info.resolution + info.origin.position.y;
    p.z = 0.0;
    return p;
}

/**
 * @brief 从四元数提取偏航角（yaw）
 *
 * @param q 旋转四元数
 * @return 偏航角（弧度）
 */
double mapObstacleDect::yawFromQuat(const geometry_msgs::msg::Quaternion &q) {
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp); // map->base 旋转的偏航角
}

/**
 * @brief 在机器人前方矩形区域内查找障碍物点
 *
 * 算法步骤：
 *   1. 通过 TF 获取 map->base_footprint 变换（平移 + 偏航角）
 *   2. 将矩形四角从 base 坐标系转换到 map 坐标系，取包围盒
 *   3. 遍历包围盒内所有栅格（按 stride 步长跳格）
 *   4. 占用值超过阈值的栅格，再精确判断是否在矩形内
 *   5. 满足条件的栅格中心点加入结果列表
 *
 * @param length_m      矩形长度（m）
 * @param left_width_m  矩形左侧宽度（m）
 * @param right_width_m 矩形右侧宽度（m）
 * @param pts_in_map    输出：检测到的障碍物点（map 坐标系）
 * @param occ_thresh    占用阈值
 * @param stride        扫描步长（跳格数）
 * @return 是否检测到障碍物
 */
bool mapObstacleDect::findObstaclesInFrontRect(double length_m, double left_width_m, double right_width_m,
    std::vector<geometry_msgs::msg::Point> &pts_in_map, int8_t occ_thresh, int stride)
{
    pts_in_map.clear();
    if (!map_ || map_->data.empty()) {
        RCLCPP_ERROR(get_logger(), "Map not ready.");
        return false;
    }

    // 1) 获取 map->base_footprint 变换
    geometry_msgs::msg::TransformStamped map_to_base;
    try {
        map_to_base = tf_buffer_->lookupTransform(
            map_->header.frame_id, "base_footprint", tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
        RCLCPP_ERROR(get_logger(), "TF map->base_footprint failed: %s", ex.what());
        return false;
    }

    const auto &T  = map_to_base.transform;
    const double tx  = T.translation.x;
    const double ty  = T.translation.y;
    const double yaw = yawFromQuat(T.rotation);
    const double c   = std::cos(yaw), s = std::sin(yaw);

    // 2) base->map 坐标转换 lambda
    // v_map = t + R^T * v_base（R 为 map->base 旋转矩阵）
    auto base2map = [&](double xb, double yb) {
        geometry_msgs::msg::Point p;
        p.x = tx + c * xb - s * yb;
        p.y = ty + s * xb + c * yb;
        p.z = 0.0;
        return p;
    };

    // 矩形四角（base 坐标系）转换到 map 坐标系
    const auto p00 = base2map(0.0,      -right_width_m); // 近端右角
    const auto p01 = base2map(0.0,       left_width_m);  // 近端左角
    const auto p10 = base2map(length_m, -right_width_m); // 远端右角
    const auto p11 = base2map(length_m,  left_width_m);  // 远端左角

    const auto &info = map_->info;
    const int W    = static_cast<int>(info.width);
    const int H    = static_cast<int>(info.height);
    const double res = info.resolution;

    // 世界坐标转栅格索引
    auto world2grid = [&](double wx, double wy, int &gx, int &gy) {
        gx = static_cast<int>(std::floor((wx - info.origin.position.x) / res));
        gy = static_cast<int>(std::floor((wy - info.origin.position.y) / res));
    };

    // 计算四角的栅格坐标，取包围盒
    int gx0, gy0, gx1, gy1, gx2, gy2, gx3, gy3;
    world2grid(p00.x, p00.y, gx0, gy0);
    world2grid(p01.x, p01.y, gx1, gy1);
    world2grid(p10.x, p10.y, gx2, gy2);
    world2grid(p11.x, p11.y, gx3, gy3);

    int gx_min = std::max(0,     std::min(std::min(gx0, gx1), std::min(gx2, gx3)));
    int gx_max = std::min(W - 1, std::max(std::max(gx0, gx1), std::max(gx2, gx3)));
    int gy_min = std::max(0,     std::min(std::min(gy0, gy1), std::min(gy2, gy3)));
    int gy_max = std::min(H - 1, std::max(std::max(gy0, gy1), std::max(gy2, gy3)));

    // 3) 遍历包围盒内栅格：先判占用值，再精确判断是否在矩形内
    for (int gy = gy_min; gy <= gy_max; gy += std::max(1, stride)) {
        for (int gx = gx_min; gx <= gx_max; gx += std::max(1, stride)) {
            const int idx    = gy * W + gx;
            const int8_t occ = map_->data[idx];
            if (occ <= occ_thresh) continue; // 占用值未超过阈值，跳过

            geometry_msgs::msg::Point pm = cellCenterToWorld(gx, gy);

            // map->base 坐标转换，判断是否在矩形内（x∈[0,L]，y∈[-right, left]）
            const double dx = pm.x - tx;
            const double dy = pm.y - ty;
            const double xb =  c * dx + s * dy;
            const double yb = -s * dx + c * dy;

            if (xb >= 0.0 && xb <= length_m && yb <= left_width_m && yb >= -right_width_m) {
                pts_in_map.push_back(pm);
            }
        }
    }

    return !pts_in_map.empty();
}

/**
 * @brief 在 RViz 中可视化前方矩形区域及障碍物点
 *
 * 发布两个 Marker：
 *   - POINTS（id=0）：蓝色点云，显示检测到的障碍物点
 *   - LINE_STRIP（id=1）：绿色矩形框，显示检测区域边界
 *
 * @param pts         障碍物点列表（map 坐标系）
 * @param length_m    矩形长度（m）
 * @param left_width_m  矩形左侧宽度（m）
 * @param right_width_m 矩形右侧宽度（m）
 */
void mapObstacleDect::visualizeFrontRectObstacles(const std::vector<geometry_msgs::msg::Point>& pts,
    double length_m, double left_width_m, double right_width_m)
{
    if (!map_) return;

    // 障碍物点 Marker（蓝色点云）
    visualization_msgs::msg::Marker m_pts;
    m_pts.header.frame_id = map_->header.frame_id;
    m_pts.header.stamp    = this->now();
    m_pts.ns     = "front_rect_obstacles";
    m_pts.id     = 0;
    m_pts.type   = visualization_msgs::msg::Marker::POINTS;
    m_pts.action = visualization_msgs::msg::Marker::ADD;
    m_pts.scale.x = map_->info.resolution * 2; // 点大小为两倍分辨率
    m_pts.scale.y = map_->info.resolution * 2;
    m_pts.color.r = 0.0f; m_pts.color.g = 0.0f; m_pts.color.b = 1.0f; m_pts.color.a = 1.0f; // 蓝色
    m_pts.points  = pts;

    // 获取 TF 用于绘制矩形框
    geometry_msgs::msg::TransformStamped map_to_base;
    try {
        map_to_base = tf_buffer_->lookupTransform(map_->header.frame_id, "base_footprint", tf2::TimePointZero);
    }catch(const tf2::TransformException &ex){
        RCLCPP_ERROR(this->get_logger(), "Could not transform from map to base_footprint");
        return;
    }

    // 矩形框 Marker（绿色折线）
    visualization_msgs::msg::Marker m_box;
    m_box.header.frame_id = map_->header.frame_id;
    m_box.header.stamp    = this->now();
    m_box.ns          = "front_rect_box";
    m_box.id          = 1;
    m_box.type        = visualization_msgs::msg::Marker::LINE_STRIP;
    m_box.action      = visualization_msgs::msg::Marker::ADD;
    m_box.frame_locked = true; // 随 TF 更新位置
    m_box.scale.x     = 0.02; // 线宽
    m_box.color.r = 0.0f; m_box.color.g = 1.0f; m_box.color.b = 6.6f; m_box.color.a = 1.0f; // 绿色

    if (!map_to_base.header.frame_id.empty()) {
        const auto &T  = map_to_base.transform;
        const double tx  = T.translation.x, ty = T.translation.y;
        const double yaw = yawFromQuat(T.rotation);
        const double c   = std::cos(yaw), s = std::sin(yaw);

        // base->map 坐标转换
        auto base2map = [&](double xb, double yb) {
            geometry_msgs::msg::Point p;
            p.x = tx + c * xb - s * yb;
            p.y = ty + s * xb + c * yb;
            p.z = 0.0;
            return p;
        };

        // 矩形四角顺序：近端右 -> 近端左 -> 远端左 -> 远端右 -> 回到起点（闭合）
        m_box.points.push_back(base2map(0.0,      -right_width_m));
        m_box.points.push_back(base2map(0.0,       left_width_m));
        m_box.points.push_back(base2map(length_m,  left_width_m));
        m_box.points.push_back(base2map(length_m, -right_width_m));
        m_box.points.push_back(m_box.points.front()); // 闭合矩形
    }

    front_obs_pub_->publish(m_pts);
    front_obs_pub_->publish(m_box);
}

/**
 * @brief 从障碍物点列表中找到最近点及障碍物宽度
 *
 * 选取规则：在 base 坐标系下，Y 值最大的点（最靠近机器人侧面）；
 * Y 值相同时取 X 值更小的点（更近）。
 * 障碍物宽度 = X 最大点的 x - 最近点的 x。
 *
 * @param pts_in_map    障碍物点列表（map 坐标系）
 * @param min_map_pt    输出：最近点（map 坐标系）
 * @param min_base_pt   输出：最近点（base 坐标系）
 * @param obstacle_width 输出：障碍物宽度（m）
 * @return 是否成功找到最近点
 */
bool mapObstacleDect::findMinDistanceObstacle(const std::vector<geometry_msgs::msg::Point>& pts_in_map,
  geometry_msgs::msg::Point& min_map_pt, geometry_msgs::msg::Point& min_base_pt, float& obstacle_width){
  if (pts_in_map.empty() || !map_) return false;

  geometry_msgs::msg::TransformStamped base_from_map;
  try {
    // 以 base_footprint 为度量坐标系计算最近距离
    base_from_map = tf_buffer_->lookupTransform("base_footprint", map_->header.frame_id, tf2::TimePointZero);
  } catch (const tf2::TransformException &ex) {
    RCLCPP_ERROR(this->get_logger(), "TF map->base_footprint failed in min-distance: %s", ex.what());
    return false;
  }

  min_map_pt = pts_in_map.front();
  geometry_msgs::msg::Point max_map_pt_x  = pts_in_map.front(); // X 最大点（map 坐标系）
  geometry_msgs::msg::Point max_base_pt_x = pts_in_map.front(); // X 最大点（base 坐标系）
  double min_dist_sq = std::numeric_limits<double>::infinity();
  double max_x       = -std::numeric_limits<double>::infinity();

  bool   has_best = false;
  double best_y   = -std::numeric_limits<double>::infinity(); // 当前最佳点的 y_base
  double best_x   =  std::numeric_limits<double>::infinity(); // 当前最佳点的 x_base

  for (const auto& pm : pts_in_map) {
    geometry_msgs::msg::Point pb;
    try {
      tf2::doTransform(pm, pb, base_from_map); // 转换到 base 坐标系
    } catch (const tf2::TransformException &ex) {
      continue;
    }

    // 选取规则：Y 最大；Y 相同（容差 1e-6）时取 X 更小的点
    const double eps_y = 1e-6;
    bool better =
        (!has_best) ||
        (pb.y > best_y + eps_y) ||
        (std::abs(pb.y - best_y) <= eps_y && pb.x < best_x);

    if (better) {
      has_best    = true;
      best_y      = pb.y;
      best_x      = pb.x;
      min_base_pt = pb;
      min_map_pt  = pm;
    }

    // 记录 X 最大的点，用于计算障碍物宽度
    if (pb.x > max_x) {
      max_base_pt_x = pb;
      max_map_pt_x  = pm;
      max_x         = pb.x;
    }
  }

  obstacle_width = max_base_pt_x.x - min_base_pt.x; // 障碍物宽度 = X最大 - X最小
  return true;
}

/**
 * @brief 用最小二乘法拟合障碍物点的直线并返回斜率（当前未使用，预留）
 *
 * @param pts_in_map 障碍物点列表（map 坐标系）
 * @return {是否成功, 斜率}
 */
std::pair<bool, double> mapObstacleDect::fitLineAndGetSlope(const std::vector<geometry_msgs::msg::Point>& pts_in_map) const {
  if (pts_in_map.empty()) {
    RCLCPP_WARN(this->get_logger(), "无法拟合直线: 点集为空");
    return {false, 0.0};
  }
  if (pts_in_map.size() < 2) {
    RCLCPP_WARN(this->get_logger(), "无法拟合直线: 点数少于2个");
    return {false, 0.0};
  }

  size_t N = pts_in_map.size();
  double sum_x = 0.0, sum_y = 0.0, sum_x2 = 0.0, sum_xy = 0.0;

  // 最小二乘法累加
  for (const auto& pt : pts_in_map) {
    sum_x  += pt.x;
    sum_y  += pt.y;
    sum_x2 += pt.x * pt.x;
    sum_xy += pt.x * pt.y;
  }

  double denominator = N * sum_x2 - sum_x * sum_x;
  if (std::abs(denominator) < 1e-10) {
    // 所有点 X 坐标相同（垂直线），斜率无穷大
    RCLCPP_WARN(this->get_logger(), "无法拟合直线: 所有点的x坐标相同（垂直线）");
    return {false, std::numeric_limits<double>::infinity()};
  }

  double slope     = (N * sum_xy - sum_x * sum_y) / denominator;
  double intercept = (sum_y - slope * sum_x) / N;

  RCLCPP_INFO(this->get_logger(), "拟合直线: y = %.6f * x + %.6f, 斜率: %.6f", slope, intercept, slope);
  return {true, slope};
}

/**
 * @brief 从障碍物点中选取前边缘代表点，并判断障碍物在左/右/混合侧（当前未使用，预留）
 *
 * 选取规则：
 *   - 全在左侧：取 y_base 最小的点（最靠近中线）
 *   - 全在右侧：取 y_base 最大的点（最靠近中线）
 *   - 左右混合：取 |y_base| 最小的点
 *
 * @param pts_in_map    障碍物点列表（map 坐标系）
 * @param chosen_in_map 输出：选取的代表点（map 坐标系）
 * @param side          输出：障碍物侧面分类（LEFT/RIGHT/MIXED/UNKNOWN）
 * @return 是否成功选取
 */
bool mapObstacleDect::pickFrontEdgeObstacle(
    const std::vector<geometry_msgs::msg::Point>& pts_in_map,
    geometry_msgs::msg::Point& chosen_in_map,
    Side& side)
{
  side = Side::UNKNOWN;
  if (pts_in_map.empty() || !map_) return false;

  int n_left = 0, n_right = 0;
  double best_left_y  =  std::numeric_limits<double>::infinity();  // 左侧取最小 y_base（最靠近中线）
  double best_right_y = -std::numeric_limits<double>::infinity();  // 右侧取最大 y_base（最靠近中线）
  geometry_msgs::msg::Point best_left_pt, best_right_pt;

  for (const auto& pm : pts_in_map) {
    auto tf = tf_buffer_->lookupTransform("base_footprint", map_->header.frame_id, tf2::TimePointZero);
    const double tx = tf.transform.translation.x;
    const double ty = tf.transform.translation.y;
    const auto& q   = tf.transform.rotation;
    tf2::Quaternion qq(q.x, q.y, q.z, q.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(qq).getRPY(roll, pitch, yaw);
    const double c = std::cos(yaw), s = std::sin(yaw);

    // map->base 坐标转换，计算 y_base（>0 左侧，<0 右侧）
    const double dx = pm.x - tx, dy = pm.y - ty;
    const double yb = -s*dx + c*dy;

    if (yb >= 0.0) { // 左侧
      ++n_left;
      if (yb < best_left_y) { best_left_y = yb; best_left_pt = pm; }
    } else { // 右侧
      ++n_right;
      if (yb > best_right_y) { best_right_y = yb; best_right_pt = pm; }
    }
  }

  if (n_left > 0 && n_right == 0) { // 全部在左侧
    side = Side::LEFT;
    chosen_in_map = best_left_pt; // 取最小 y_base（最靠近中线）
    return true;
  }
  if (n_right > 0 && n_left == 0) { // 全部在右侧
    side = Side::RIGHT;
    chosen_in_map = best_right_pt; // 取最大 y_base（最靠近中线）
    return true;
  }

  // 左右混合：选 |y_base| 最小的点
  if (n_left + n_right > 0) {
    side = Side::MIXED;
    if (n_left > 0 && n_right > 0) {
      if (best_left_y <= std::abs(best_right_y)) chosen_in_map = best_left_pt;
      else                                       chosen_in_map = best_right_pt;
    } else if (n_left > 0) {
      chosen_in_map = best_left_pt;
    } else {
      chosen_in_map = best_right_pt;
    }
    return true;
  }

  side = Side::UNKNOWN;
  return false;
}

/**
 * @brief 在 RViz 中可视化选取的障碍物代表点（球体 Marker，id=2）
 *
 * 颜色：左侧蓝色，右侧黄色，混合白色
 *
 * @param p_in_map 代表点（map 坐标系）
 * @param side     障碍物侧面分类
 */
void mapObstacleDect::visualizePickedObstacle(const geometry_msgs::msg::Point& p_in_map, Side side)
{
  if (!map_) return;

  visualization_msgs::msg::Marker m;
  m.header.frame_id    = map_->header.frame_id;
  m.header.stamp       = this->now();
  m.ns                 = "front_rect_obstacles";
  m.id                 = 2; // 避免与点云(0)和矩形框(1)冲突
  m.type               = visualization_msgs::msg::Marker::SPHERE;
  m.action             = visualization_msgs::msg::Marker::ADD;
  m.pose.position      = p_in_map;
  m.pose.orientation.w = 1.0;
  m.scale.x = 0.18; m.scale.y = 0.18; m.scale.z = 0.18;

  if      (side == Side::LEFT)  { m.color.r = 0.0f; m.color.g = 0.4f; m.color.b = 1.0f; m.color.a = 1.0f; } // 蓝色
  else if (side == Side::RIGHT) { m.color.r = 1.0f; m.color.g = 0.8f; m.color.b = 0.0f; m.color.a = 1.0f; } // 黄色
  else                          { m.color.r = 1.0f; m.color.g = 1.0f; m.color.b = 1.0f; m.color.a = 1.0f; } // 白色

  front_obs_pub_->publish(m);
}

/**
 * @brief 在 RViz 中可视化最近障碍物点（蓝色球体 Marker，id=3）
 *
 * @param p_in_map 最近障碍物点（map 坐标系）
 */
void mapObstacleDect::visualizeMinDistancePoint(const geometry_msgs::msg::Point& p_in_map)
{
  if (!map_) return;

  visualization_msgs::msg::Marker m;
  m.header.frame_id    = map_->header.frame_id;
  m.header.stamp       = this->now();
  m.ns                 = "front_rect_obstacles";
  m.id                 = 3; // 避免与点云(0)、矩形框(1)、代表点(2)冲突
  m.type               = visualization_msgs::msg::Marker::SPHERE;
  m.action             = visualization_msgs::msg::Marker::ADD;
  m.pose.position      = p_in_map;
  m.pose.orientation.w = 1.0;
  m.scale.x = 0.18; m.scale.y = 0.18; m.scale.z = 0.18;
  m.color.r = 0.0f; m.color.g = 0.0f; m.color.b = 1.0f; m.color.a = 1.0f; // 蓝色

  front_obs_pub_->publish(m);
}

/**
 * @brief 将点从源坐标系变换到目标坐标系
 *
 * @param p_in_map       输入点（源坐标系）
 * @param tf_point       输出点（目标坐标系）
 * @param frame_id       源坐标系 ID
 * @param target_frame_id 目标坐标系 ID
 * @return 变换是否成功
 */
bool mapObstacleDect::transformPoint(const geometry_msgs::msg::Point& p_in_map,
  geometry_msgs::msg::Point& tf_point, std::string frame_id, std::string target_frame_id) const{
  try {
    tf2::doTransform(p_in_map, tf_point,
      tf_buffer_->lookupTransform(target_frame_id, frame_id, tf2::TimePointZero));
  } catch (tf2::TransformException &ex) {
    RCLCPP_ERROR(this->get_logger(), "Transform exception: %s", ex.what());
    return false;
  }
  return true;
}

} // namespace ductcleanrob_explore

/**
 * @brief 节点入口：初始化 ROS，创建并运行 mapObstacleDect 节点
 */
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::SingleThreadedExecutor executor;
  auto map_obstacle_dect = std::make_shared<ductcleanrob_explore::mapObstacleDect>();
  executor.add_node(map_obstacle_dect);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
