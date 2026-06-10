/**
 * @file map_obstacle_unified.cpp
 * @brief 合并障碍物检测与局部避障状态机的统一节点
 *
 * 本文件将原 map_obstacle_dect.cpp 和 map_obstacle_avoiding.cpp 两个节点实现合并，
 * 由单一进程、同一 SingleThreadedExecutor 同时运行两个 ROS2 节点：
 *
 *   1. ductcleanrob_explore::mapObstacleDect（障碍物检测）
 *      - 在机器人正前方矩形区域内扫描占用栅格地图
 *      - 识别障碍物，计算最近点及宽度，发布给下游
 *      - 根据避障状态动态调整检测矩形尺寸
 *      - RTAB-Map 生命周期管理已移至独立的 slam_manager_node
 *
 *   2. MapObstacleAvoiding（局部避障状态机）
 *      - 订阅检测节点发布的障碍物信息
 *      - 驱动三阶段避障状态机（NORMAL / AVOIDING / RESUME）
 *      - 计算可通过宽度，广播避障状态给 driving_control
 *
 * 话题连接（节点间内部通信）：
 *   mapObstacleDect  →  "map_obstacle_dect/front_obstacles_point"  →  MapObstacleAvoiding
 *   MapObstacleAvoiding  →  直接调用 mapObstacleDect::localObsInfoCallback()（同进程，无需订阅）
 *   MapObstacleAvoiding  →  "map/local_obstacles_info"（仍保留发布，供外部节点使用）
 */

#include "obstacle_dect/map_obstacle_unified.hpp"

// ============================================================
//
//  Part 1: ductcleanrob_explore::mapObstacleDect 实现
//
// ============================================================
namespace ductcleanrob_explore
{

/**
 * @brief 构造函数：初始化节点参数、TF、订阅/发布、定时器
 */
mapObstacleDect::mapObstacleDect() : Node("map_obstacle_dect_node")
{
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    this->declare_parameter("map_topic",               "/grid_prob_map");
    this->declare_parameter("rect_length",             2.0);
    this->declare_parameter("rect_left_width",         0.1);
    this->declare_parameter("rect_right_width",        0.30);
    this->declare_parameter("occ_thresh",              40);
    this->declare_parameter("stride",                  1);
    this->declare_parameter("filter_obstacle_points",  5);
    this->declare_parameter("debug",                   false);

    this->get_parameter("map_topic",              map_topic_);
    this->get_parameter("rect_length",            rect_length_);
    this->get_parameter("rect_left_width",        rect_left_width_);
    this->get_parameter("rect_right_width",       rect_right_width_);
    this->get_parameter("occ_thresh",             occ_thresh_);
    this->get_parameter("filter_obstacle_points", filter_obstacle_points_);
    this->get_parameter("stride",                 stride_);
    this->get_parameter("debug",                  debug_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        map_topic_, qos,
        std::bind(&mapObstacleDect::mapCallback, this, std::placeholders::_1));

    operation_mode_sub_ = create_subscription<std_msgs::msg::Int32>(
        "output/sbus/operation_mode", qos,
        std::bind(&mapObstacleDect::operationModeCallback, this, std::placeholders::_1));

    front_obs_pub_ = create_publisher<visualization_msgs::msg::Marker>(
        "map_obstacle_dect/front_obstacles", qos);

    map_obs_pt_pub_ = create_publisher<obstacle_dect_msgs::msg::MapObstaclePoint>(
        "map_obstacle_dect/front_obstacles_point", qos);

    robot_control_sub_ = this->create_subscription<obstacle_dect_msgs::msg::RobotControl>(
        "/robot/control/robot_control", qos,
        std::bind(&mapObstacleDect::robotControlCallback, this, std::placeholders::_1));

    frequency_ = this->declare_parameter("frequency", 10.0);
    auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(1.0 / frequency_));
    front_scan_timer_ = this->create_wall_timer(
        period, std::bind(&mapObstacleDect::dectFrontRectTimerCb, this));

    last_avoiding_time_       = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    last_local_avoiding_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

    robot_left_width_  = rect_left_width_;
    robot_right_width_ = rect_right_width_;

    RCLCPP_INFO(this->get_logger(), "mapObstacleDect setup success! 😊");

    if (debug_) {
        obstacles_point_csv_file_.open(
            "/data/ductcleanrob/src/data/map_obstacles_point.csv", std::ios::app);
        if (!obstacles_point_csv_file_.is_open()) {
            RCLCPP_INFO(this->get_logger(), "Unable to open obstacles_point.csv");
        } else {
            if (obstacles_point_csv_file_.tellp() == 0) {
                obstacles_point_csv_file_
                    << "time, map_pt: x, map_pt: y, base_pt: x, base_pt: y, base_min_distance"
                    << std::endl;
            }
        }
    }
}

/**
 * @brief 析构函数：关闭 debug CSV 文件
 */
mapObstacleDect::~mapObstacleDect()
{
    if (debug_) {
        if (obstacles_point_csv_file_.is_open()) {
            obstacles_point_csv_file_.close();
        }
    }
}

/**
 * @brief 定时器回调：触发一次障碍物检测
 */
void mapObstacleDect::dectFrontRectTimerCb()
{
    start();
}

/**
 * @brief 地图回调：缓存最新占用栅格地图
 */
void mapObstacleDect::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr map)
{
    map_ = map;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
        "[DECT][map] frame=%s res=%.3f size=%ux%u origin=(%.2f,%.2f) stamp=%.3f",
        map_->header.frame_id.c_str(), map_->info.resolution,
        map_->info.width, map_->info.height,
        map_->info.origin.position.x, map_->info.origin.position.y,
        rclcpp::Time(map_->header.stamp).seconds());
}

/**
 * @brief 局部避障状态回调：根据避障状态动态调整检测矩形尺寸
 *
 * 避障中：缩小矩形（长度 0.6m，左右宽各 0.13m），避免误检
 * 避障结束超过 2s：恢复原始矩形尺寸
 */
void mapObstacleDect::localObsInfoCallback(bool local_avoiding)
{
    local_avoiding_ = local_avoiding;
    if (local_avoiding_) {
        if ((this->now() - last_local_avoiding_time_).seconds() > 1.5) {
            rect_length_       = 0.6;
            robot_left_width_  = 0.13;
            robot_right_width_ = 0.13;
            RCLCPP_INFO(get_logger(),
                "[DECT][rect] shrink (avoiding) L=%.2f wL=%.2f wR=%.2f",
                rect_length_, robot_left_width_, robot_right_width_);
        }
        last_avoiding_time_ = this->now();
    } else {
        if ((this->now() - last_avoiding_time_).seconds() > 2.0) {
            if (operation_mode_ == 1) {
                rect_length_       = 0.8;
                robot_left_width_  = rect_left_width_;
                robot_right_width_ = rect_right_width_;
                RCLCPP_INFO(get_logger(),
                    "[DECT][rect] restore (mode=1) L=%.2f wL=%.2f wR=%.2f",
                    rect_length_, robot_left_width_, robot_right_width_);
            } else if (operation_mode_ == 3) {
                rect_length_       = 0.8;
                robot_left_width_  = rect_right_width_;
                robot_right_width_ = rect_left_width_;
                RCLCPP_INFO(get_logger(),
                    "[DECT][rect] restore (mode=3) L=%.2f wL=%.2f wR=%.2f",
                    rect_length_, robot_left_width_, robot_right_width_);
            }
            last_local_avoiding_time_ = this->now();
        }
    }
}

/**
 * @brief 操作模式回调：更新操作模式
 */
void mapObstacleDect::operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
    operation_mode_ = msg->data;
}

/**
 * @brief 机器人控制信息回调：更新控制参数和清洁区域状态
 */
void mapObstacleDect::robotControlCallback(
    const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg)
{
    bool is_all_nines = true;
    size_t count = std::min(msg->clean_area.data.size(), (size_t)4);
    if (count != 4) {
        is_all_nines = false;
    }
    for (size_t i = 0; i < msg->clean_area.data.size(); i++) {
        robot_control_info_.clean_area[i] = msg->clean_area.data[i];
        if (robot_control_info_.clean_area[i] != 9) {
            is_all_nines = false;
        }
    }
    clean_area_empty_ = is_all_nines;

    robot_control_info_.debug          = msg->debug;
    robot_control_info_.re_measurement = msg->re_measurement;
    robot_control_info_.auto_mode      = msg->auto_mode;
    robot_control_info_.pause          = msg->pause;
    robot_control_init_ = true;
}

/**
 * @brief 主检测入口：根据模式决定是否执行障碍物检测
 *
 * SLAM 的启停/重置由独立的 slam_manager_node 负责，本节点只做障碍物检测。
 */
void mapObstacleDect::start()
{
    if (!robot_control_init_) return;

    if (robot_control_info_.debug) {
        if (operation_mode_ < 1 || operation_mode_ > 3) {
            setMapObsPtsInfo(false, 0., 0., 0., 0., 0., 0.);
            return;
        }
        if (!map_ || map_->data.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "Map not ready, skip front-rect scan.");
            return;
        }
        findObsAndVisual();
    } else {
        if (robot_control_info_.auto_mode) {
            if (operation_mode_ == 5) {
                setMapObsPtsInfo(false, 0., 0., 0., 0., 0., 0.);
                return;
            }
            if (!map_ || map_->data.empty()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Map not ready, skip front-rect scan.");
                return;
            }
            findObsAndVisual();
        } else {
            setMapObsPtsInfo(false, 0., 0., 0., 0., 0., 0.);
        }
    }
}

/**
 * @brief 查找障碍物并可视化
 */
void mapObstacleDect::findObsAndVisual()
{
    std::vector<geometry_msgs::msg::Point> obstacles;
    bool findObstacles = findObstaclesInFrontRect(
        rect_length_, robot_left_width_, robot_right_width_,
        obstacles, occ_thresh_, stride_);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "[DECT][scan] rect L=%.2f wL=%.2f wR=%.2f thresh=%d filter=%d found=%d pts=%zu",
        rect_length_, robot_left_width_, robot_right_width_,
        static_cast<int>(occ_thresh_), filter_obstacle_points_,
        findObstacles ? 1 : 0, obstacles.size());

    if (findObstacles) {
        visualizeFrontRectObstacles(obstacles, rect_length_,
                                    robot_left_width_, robot_right_width_);
        if (static_cast<int>(obstacles.size()) <= filter_obstacle_points_) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                "[DECT][filter] dropped pts=%zu <= filter=%d",
                obstacles.size(), filter_obstacle_points_);
            return;
        }

        geometry_msgs::msg::Point min_map_pt, min_base_pt;
        float obstacle_width;
        if (findMinDistanceObstacle(obstacles, min_map_pt, min_base_pt, obstacle_width)) {
            visualizeMinDistancePoint(min_map_pt);
            const float dist = float(std::hypot(min_base_pt.x, min_base_pt.y));
            setMapObsPtsInfo(findObstacles,
                min_map_pt.x, min_map_pt.y,
                min_base_pt.x, min_base_pt.y,
                dist, obstacle_width);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                "[DECT][publish] base=(%.2f,%.2f) hypot=%.2f x_span=%.2f pts=%zu",
                min_base_pt.x, min_base_pt.y, dist, obstacle_width, obstacles.size());
        }
    } else {
        visualizeFrontRectObstacles({}, rect_length_,
                                    robot_left_width_, robot_right_width_);
    }
}

/**
 * @brief 构建并发布障碍物点信息消息
 */
void mapObstacleDect::setMapObsPtsInfo(bool flag_obstacle,
    float map_pt_x, float map_pt_y,
    float base_pt_x, float base_pt_y,
    float min_dist, float width)
{
    obstacle_dect_msgs::msg::MapObstaclePoint mop_msg;
    mop_msg.header.frame_id   = "map";
    mop_msg.header.stamp      = this->get_clock()->now();
    mop_msg.flag_obstacle     = flag_obstacle;
    mop_msg.map_pt.x          = map_pt_x;
    mop_msg.map_pt.y          = map_pt_y;
    mop_msg.base_pt.x         = base_pt_x;
    mop_msg.base_pt.y         = base_pt_y;
    mop_msg.base_min_distance = min_dist;
    mop_msg.obstacle_width    = width;
    map_obs_pt_pub_->publish(std::move(mop_msg));
}

/**
 * @brief 将栅格坐标转换为世界坐标（取栅格中心）
 */
geometry_msgs::msg::Point mapObstacleDect::cellCenterToWorld(int gx, int gy) const
{
    geometry_msgs::msg::Point p;
    const auto& info = map_->info;
    p.x = (gx + 0.5) * info.resolution + info.origin.position.x;
    p.y = (gy + 0.5) * info.resolution + info.origin.position.y;
    p.z = 0.0;
    return p;
}

/**
 * @brief 从四元数提取偏航角（yaw）
 */
double mapObstacleDect::yawFromQuat(const geometry_msgs::msg::Quaternion& q)
{
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

/**
 * @brief 在机器人前方矩形区域内查找障碍物点
 *
 * 算法步骤：
 *   1. 通过 TF 获取 map->base_footprint 变换（平移 + 偏航角）
 *   2. 将矩形四角投影到 map 坐标系，取包围盒减少遍历范围
 *   3. 遍历包围盒内栅格，按步长跳格
 *   4. 占用值超过阈值的栅格再精确判断是否在矩形内
 */
bool mapObstacleDect::findObstaclesInFrontRect(
    double length_m, double left_width_m, double right_width_m,
    std::vector<geometry_msgs::msg::Point>& pts_in_map,
    int8_t occ_thresh, int stride)
{
    pts_in_map.clear();
    if (!map_ || map_->data.empty()) {
        RCLCPP_ERROR(get_logger(), "Map not ready.");
        return false;
    }
    

    geometry_msgs::msg::TransformStamped map_to_base;
    try {
        map_to_base = tf_buffer_->lookupTransform(
            map_->header.frame_id, "base_footprint", tf2::TimePointZero);
    } catch (const tf2::TransformException& ex) {
        RCLCPP_ERROR(get_logger(), "TF map->base_footprint failed: %s", ex.what());
        return false;
    }

    const auto&  T   = map_to_base.transform;
    const double tx  = T.translation.x;
    const double ty  = T.translation.y;
    const double yaw = yawFromQuat(T.rotation);
    const double c   = std::cos(yaw);
    const double s   = std::sin(yaw);

    auto base2map = [&](double xb, double yb) {
        geometry_msgs::msg::Point p;
        p.x = tx + c * xb - s * yb;
        p.y = ty + s * xb + c * yb;
        p.z = 0.0;
        return p;
    };

    const auto p00 = base2map(0.0,      -right_width_m);
    const auto p01 = base2map(0.0,       left_width_m);
    const auto p10 = base2map(length_m, -right_width_m);
    const auto p11 = base2map(length_m,  left_width_m);

    const auto&  info = map_->info;
    const int    W    = static_cast<int>(info.width);
    const int    H    = static_cast<int>(info.height);
    const double res  = info.resolution;

    auto world2grid = [&](double wx, double wy, int& gx, int& gy) {
        gx = static_cast<int>(std::floor((wx - info.origin.position.x) / res));
        gy = static_cast<int>(std::floor((wy - info.origin.position.y) / res));
    };

    int gx0, gy0, gx1, gy1, gx2, gy2, gx3, gy3;
    world2grid(p00.x, p00.y, gx0, gy0);
    world2grid(p01.x, p01.y, gx1, gy1);
    world2grid(p10.x, p10.y, gx2, gy2);
    world2grid(p11.x, p11.y, gx3, gy3);

    int gx_min = std::max(0,     std::min(std::min(gx0, gx1), std::min(gx2, gx3)));
    int gx_max = std::min(W - 1, std::max(std::max(gx0, gx1), std::max(gx2, gx3)));
    int gy_min = std::max(0,     std::min(std::min(gy0, gy1), std::min(gy2, gy3)));
    int gy_max = std::min(H - 1, std::max(std::max(gy0, gy1), std::max(gy2, gy3)));

    for (int gy = gy_min; gy <= gy_max; gy += std::max(1, stride)) {
        for (int gx = gx_min; gx <= gx_max; gx += std::max(1, stride)) {
            const int    idx = gy * W + gx;
            const int8_t occ = map_->data[idx];
            if (occ <= occ_thresh) continue;

            geometry_msgs::msg::Point pm = cellCenterToWorld(gx, gy);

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
 */
void mapObstacleDect::visualizeFrontRectObstacles(
    const std::vector<geometry_msgs::msg::Point>& pts,
    double length_m, double left_width_m, double right_width_m)
{
    if (!map_) return;

    visualization_msgs::msg::Marker m_pts;
    m_pts.header.frame_id = map_->header.frame_id;
    m_pts.header.stamp    = this->now();
    m_pts.ns     = "front_rect_obstacles";
    m_pts.id     = 0;
    m_pts.type   = visualization_msgs::msg::Marker::POINTS;
    m_pts.action = visualization_msgs::msg::Marker::ADD;
    m_pts.scale.x = map_->info.resolution * 2;
    m_pts.scale.y = map_->info.resolution * 2;
    m_pts.color.r = 0.0f; m_pts.color.g = 0.0f;
    m_pts.color.b = 1.0f; m_pts.color.a = 1.0f;
    m_pts.points  = pts;

    geometry_msgs::msg::TransformStamped map_to_base;
    try {
        map_to_base = tf_buffer_->lookupTransform(
            map_->header.frame_id, "base_footprint", tf2::TimePointZero);
    } catch (const tf2::TransformException& ex) {
        RCLCPP_ERROR(this->get_logger(),
            "Could not transform from map to base_footprint");
        return;
    }

    visualization_msgs::msg::Marker m_box;
    m_box.header.frame_id = map_->header.frame_id;
    m_box.header.stamp    = this->now();
    m_box.ns          = "front_rect_box";
    m_box.id          = 1;
    m_box.type        = visualization_msgs::msg::Marker::LINE_STRIP;
    m_box.action      = visualization_msgs::msg::Marker::ADD;
    m_box.frame_locked = true;
    m_box.scale.x     = 0.02;
    m_box.color.r = 0.0f; m_box.color.g = 1.0f;
    m_box.color.b = 6.6f; m_box.color.a = 1.0f;

    if (!map_to_base.header.frame_id.empty()) {
        const auto&  T   = map_to_base.transform;
        const double tx  = T.translation.x;
        const double ty  = T.translation.y;
        const double yaw = yawFromQuat(T.rotation);
        const double c   = std::cos(yaw);
        const double s   = std::sin(yaw);

        auto base2map = [&](double xb, double yb) {
            geometry_msgs::msg::Point p;
            p.x = tx + c * xb - s * yb;
            p.y = ty + s * xb + c * yb;
            p.z = 0.0;
            return p;
        };

        m_box.points.push_back(base2map(0.0,      -right_width_m));
        m_box.points.push_back(base2map(0.0,       left_width_m));
        m_box.points.push_back(base2map(length_m,  left_width_m));
        m_box.points.push_back(base2map(length_m, -right_width_m));
        m_box.points.push_back(m_box.points.front());
    }

    front_obs_pub_->publish(m_pts);
    front_obs_pub_->publish(m_box);
}

/**
 * @brief 从障碍物点列表中找到最近点及障碍物宽度
 *
 * 选取规则：在 base 坐标系下，Y 值最大的点；Y 相同时取 X 更小的点。
 * 障碍物宽度 = X 最大点的 x - 最近点的 x。
 */
bool mapObstacleDect::findMinDistanceObstacle(
    const std::vector<geometry_msgs::msg::Point>& pts_in_map,
    geometry_msgs::msg::Point& min_map_pt,
    geometry_msgs::msg::Point& min_base_pt,
    float& obstacle_width)
{
    if (pts_in_map.empty() || !map_) return false;

    geometry_msgs::msg::TransformStamped base_from_map;
    try {
        base_from_map = tf_buffer_->lookupTransform(
            "base_footprint", map_->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException& ex) {
        RCLCPP_ERROR(this->get_logger(),
            "TF map->base_footprint failed in min-distance: %s", ex.what());
        return false;
    }

    min_map_pt = pts_in_map.front();
    geometry_msgs::msg::Point max_base_pt_x = pts_in_map.front();
    double max_x    = -std::numeric_limits<double>::infinity();
    double min_x    =  std::numeric_limits<double>::infinity();
    bool   has_best = false;
    double best_d2  =  std::numeric_limits<double>::infinity();

    for (const auto& pm : pts_in_map) {
        geometry_msgs::msg::Point pb;
        try {
            tf2::doTransform(pm, pb, base_from_map);
        } catch (const tf2::TransformException&) {
            continue;
        }

        const double d2 = pb.x * pb.x + pb.y * pb.y;
        if (!has_best || d2 < best_d2) {
            has_best    = true;
            best_d2     = d2;
            min_base_pt = pb;
            min_map_pt  = pm;
        }

        if (pb.x > max_x) {
            max_base_pt_x = pb;
            max_x         = pb.x;
        }
        if (pb.x < min_x) {
            min_x = pb.x;
        }
    }

    obstacle_width = max_x - min_x;
    return true;
}

/**
 * @brief 用最小二乘法拟合障碍物点的直线并返回斜率（预留，当前未在主流程中调用）
 */
std::pair<bool, double> mapObstacleDect::fitLineAndGetSlope(
    const std::vector<geometry_msgs::msg::Point>& pts_in_map) const
{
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

    for (const auto& pt : pts_in_map) {
        sum_x  += pt.x;
        sum_y  += pt.y;
        sum_x2 += pt.x * pt.x;
        sum_xy += pt.x * pt.y;
    }

    double denominator = N * sum_x2 - sum_x * sum_x;
    if (std::abs(denominator) < 1e-10) {
        RCLCPP_WARN(this->get_logger(), "无法拟合直线: 所有点的x坐标相同（垂直线）");
        return {false, std::numeric_limits<double>::infinity()};
    }

    double slope     = (N * sum_xy - sum_x * sum_y) / denominator;
    double intercept = (sum_y - slope * sum_x) / N;
    RCLCPP_INFO(this->get_logger(),
        "拟合直线: y = %.6f * x + %.6f, 斜率: %.6f", slope, intercept, slope);
    return {true, slope};
}

/**
 * @brief 从障碍物点中选取前边缘代表点，并判断障碍物在左/右/混合侧（预留，当前未在主流程中调用）
 */
bool mapObstacleDect::pickFrontEdgeObstacle(
    const std::vector<geometry_msgs::msg::Point>& pts_in_map,
    geometry_msgs::msg::Point& chosen_in_map,
    Side& side)
{
    side = Side::UNKNOWN;
    if (pts_in_map.empty() || !map_) return false;

    int    n_left = 0, n_right = 0;
    double best_left_y  =  std::numeric_limits<double>::infinity();
    double best_right_y = -std::numeric_limits<double>::infinity();
    geometry_msgs::msg::Point best_left_pt, best_right_pt;

    for (const auto& pm : pts_in_map) {
        auto tf = tf_buffer_->lookupTransform(
            "base_footprint", map_->header.frame_id, tf2::TimePointZero);
        const double tx = tf.transform.translation.x;
        const double ty = tf.transform.translation.y;
        const auto&  q  = tf.transform.rotation;
        tf2::Quaternion qq(q.x, q.y, q.z, q.w);
        double roll, pitch, yaw;
        tf2::Matrix3x3(qq).getRPY(roll, pitch, yaw);
        const double c = std::cos(yaw), s = std::sin(yaw);

        const double dx = pm.x - tx, dy = pm.y - ty;
        const double yb = -s * dx + c * dy;

        if (yb >= 0.0) {
            ++n_left;
            if (yb < best_left_y) { best_left_y = yb; best_left_pt = pm; }
        } else {
            ++n_right;
            if (yb > best_right_y) { best_right_y = yb; best_right_pt = pm; }
        }
    }

    if (n_left > 0 && n_right == 0) {
        side = Side::LEFT; chosen_in_map = best_left_pt; return true;
    }
    if (n_right > 0 && n_left == 0) {
        side = Side::RIGHT; chosen_in_map = best_right_pt; return true;
    }
    if (n_left + n_right > 0) {
        side = Side::MIXED;
        if (n_left > 0 && n_right > 0) {
            chosen_in_map = (best_left_y <= std::abs(best_right_y))
                            ? best_left_pt : best_right_pt;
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
 */
void mapObstacleDect::visualizePickedObstacle(
    const geometry_msgs::msg::Point& p_in_map, Side side)
{
    if (!map_) return;

    visualization_msgs::msg::Marker m;
    m.header.frame_id    = map_->header.frame_id;
    m.header.stamp       = this->now();
    m.ns                 = "front_rect_obstacles";
    m.id                 = 2;
    m.type               = visualization_msgs::msg::Marker::SPHERE;
    m.action             = visualization_msgs::msg::Marker::ADD;
    m.pose.position      = p_in_map;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.18; m.scale.y = 0.18; m.scale.z = 0.18;

    if      (side == Side::LEFT)  { m.color.r = 0.0f; m.color.g = 0.4f; m.color.b = 1.0f; m.color.a = 1.0f; }
    else if (side == Side::RIGHT) { m.color.r = 1.0f; m.color.g = 0.8f; m.color.b = 0.0f; m.color.a = 1.0f; }
    else                          { m.color.r = 1.0f; m.color.g = 1.0f; m.color.b = 1.0f; m.color.a = 1.0f; }

    front_obs_pub_->publish(m);
}

/**
 * @brief 在 RViz 中可视化最近障碍物点（蓝色球体 Marker，id=3）
 */
void mapObstacleDect::visualizeMinDistancePoint(const geometry_msgs::msg::Point& p_in_map)
{
    if (!map_) return;

    visualization_msgs::msg::Marker m;
    m.header.frame_id    = map_->header.frame_id;
    m.header.stamp       = this->now();
    m.ns                 = "front_rect_obstacles";
    m.id                 = 3;
    m.type               = visualization_msgs::msg::Marker::SPHERE;
    m.action             = visualization_msgs::msg::Marker::ADD;
    m.pose.position      = p_in_map;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.18; m.scale.y = 0.18; m.scale.z = 0.18;
    m.color.r = 0.0f; m.color.g = 0.0f; m.color.b = 1.0f; m.color.a = 1.0f;

    front_obs_pub_->publish(m);
}

/**
 * @brief 将点从源坐标系变换到目标坐标系
 */
bool mapObstacleDect::transformPoint(
    const geometry_msgs::msg::Point& p_in_map,
    geometry_msgs::msg::Point& tf_point,
    std::string frame_id, std::string target_frame_id) const
{
    try {
        tf2::doTransform(p_in_map, tf_point,
            tf_buffer_->lookupTransform(target_frame_id, frame_id, tf2::TimePointZero));
    } catch (tf2::TransformException& ex) {
        RCLCPP_ERROR(this->get_logger(), "Transform exception: %s", ex.what());
        return false;
    }
    return true;
}

} // namespace ductcleanrob_explore

// ============================================================
//
//  Part 2: MapObstacleAvoiding 实现
//
// ============================================================

/**
 * @brief 构造函数：初始化节点参数、订阅/发布、定时器
 * @param node_name  ROS 节点名称
 * @param dect_node  同进程内的 mapObstacleDect 实例，用于直接回调避免话题订阅开销
 */
MapObstacleAvoiding::MapObstacleAvoiding(std::string node_name,
    std::shared_ptr<ductcleanrob_explore::mapObstacleDect> dect_node)
    : Node(node_name), dect_node_(dect_node)
{
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    this->declare_parameter("map_obstacle_topic",
        "map_obstacle_dect/front_obstacles_point");
    this->declare_parameter("odom_topic",           "rtabmap/odom");
    this->declare_parameter("min_dist",             0.36);
    this->declare_parameter("robot_whole_length",   0.95);
    this->declare_parameter("frequency",            30.0);
    this->declare_parameter("robot_length",         0.60);
    this->declare_parameter<std::string>("obstacle_count_topic", "obstacle_count");

    // ─── 底部空洞（depression_detector）输入话题 ─────────────────────────
    // 仅用于创建 subscription；空洞消息进入后与栅格走完全相同的回调与状态机
    this->declare_parameter<std::string>("depression_obstacle_topic",
        "depth/depression_obstacle_point");

    // ─── 空洞优先窗口（秒） ──────────────────────────────────────────────
    // 栅格通道收到 flag_obstacle=true 时，若距上次空洞激活时间 < 该窗口
    // 则丢弃栅格消息，让空洞通道独占状态机（避免栅格抢跑把 AVOIDING 锁在
    // 错误的障碍数据上）。
    this->declare_parameter<double>("depression_priority_window_s", 0.3);

    // ─── 栅格触发静默期（秒） ────────────────────────────────────────────
    // 栅格首次想"NORMAL→AVOIDING"时挂起 N 秒，等待空洞通道是否要发声。
    // 期内空洞 flag=true 抢断 → 作废栅格挂起；期满未抢断 → 用最新栅格帧提交。
    this->declare_parameter<double>("grid_trigger_grace_period_s", 0.15);

    this->get_parameter("map_obstacle_topic",            map_obstacle_topic_);
    this->get_parameter("odom_topic",                    odom_topic_);
    this->get_parameter("min_dist",                      min_dist_);
    this->get_parameter("robot_length",                  robot_length_);
    this->get_parameter("robot_whole_length",            robot_whole_length_);
    this->get_parameter("frequency",                     frequency_);
    this->get_parameter("obstacle_count_topic",          obstacle_count_topic_);
    this->get_parameter("depression_obstacle_topic",     depression_obstacle_topic_);
    this->get_parameter("depression_priority_window_s",  depression_priority_window_s_);
    this->get_parameter("grid_trigger_grace_period_s",   grid_trigger_grace_period_s_);

    // 初始化为"很久以前"，让首帧栅格能照常通过
    last_depression_active_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    pending_grid_trigger_time_   = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1));

    // 栅格通道：经 mapObsPointCallback 做空洞优先门控后再进状态机
    map_obs_pt_sub_ = this->create_subscription<obstacle_dect_msgs::msg::MapObstaclePoint>(
        map_obstacle_topic_, qos,
        std::bind(&MapObstacleAvoiding::mapObsPointCallback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, qos,
        std::bind(&MapObstacleAvoiding::odom_callback, this, std::placeholders::_1));

    operation_mode_sub_ = this->create_subscription<std_msgs::msg::Int32>(
        "output/sbus/operation_mode", qos,
        std::bind(&MapObstacleAvoiding::operation_mode_callback, this, std::placeholders::_1));

    local_obstacles_info_pub_ =
        this->create_publisher<obstacle_dect_msgs::msg::LocalObstaclesInfo>(
            "map/local_obstacles_info", qos);

    obstacle_count_pub_ = this->create_publisher<std_msgs::msg::Int32>(
        obstacle_count_topic_, qos);

    obstacle_info_sub_ = this->create_subscription<obstacle_dect_msgs::msg::ObstacleInfo>(
        "sidesObsMinDist", qos,
        std::bind(&MapObstacleAvoiding::obstacleInfoCallback, this, std::placeholders::_1));

    arm_clean_info_sub_ = this->create_subscription<obstacle_dect_msgs::msg::ArmCleanInfo>(
        "arm_clean_info", qos,
        std::bind(&MapObstacleAvoiding::armCleanInfoCallback, this, std::placeholders::_1));

    // 订阅 depression_detector 发布的"底部空洞"障碍点。
    // 与栅格通道走独立 topic 避免 publisher 互相覆盖；
    // 经 depressionObsPointCallback 刷新激活时间戳后透传，状态机逻辑同栅格。
    depression_obs_pt_sub_ = this->create_subscription<obstacle_dect_msgs::msg::MapObstaclePoint>(
        depression_obstacle_topic_, qos,
        std::bind(&MapObstacleAvoiding::depressionObsPointCallback, this, std::placeholders::_1));

    auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(1.0 / frequency_));
    local_obstacles_info_pub_timer_ = this->create_wall_timer(
        period, std::bind(&MapObstacleAvoiding::localObstaclesInfoPubCallback, this));

    setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);

    RCLCPP_INFO(this->get_logger(), "mapObstacleAvoiding node running! 😊");
}

/**
 * @brief 析构函数：清零避障状态后销毁节点
 */
MapObstacleAvoiding::~MapObstacleAvoiding()
{
    setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);
    RCLCPP_INFO(this->get_logger(), "mapObstacleAvoiding node is destroy ~ 😊");
}

/**
 * @brief 机械臂清洁信息回调：根据旋转圈数动态切换机器人有效长度
 *
 * 机械臂旋转 2 圈时使用 robot_whole_length_，否则使用 robot_length_。
 */
void MapObstacleAvoiding::armCleanInfoCallback(
    const obstacle_dect_msgs::msg::ArmCleanInfo::SharedPtr msg)
{
    R_L_ = (msg->rotation_counts == 2) ? robot_whole_length_ : robot_length_;
}

/**
 * @brief 定时器回调：定时发布当前局部避障状态
 */
void MapObstacleAvoiding::localObstaclesInfoPubCallback()
{
    obstacle_dect_msgs::msg::LocalObstaclesInfo info;
    info.min_distance_pt.x    = pts_.x;
    info.min_distance_pt.y    = pts_.y;
    info.rtab_odom_x          = pts_.current_odom_x;
    info.rtab_odom_y          = pts_.current_odom_y;
    info.obstacle_width       = pts_.obstacle_width;
    info.local_througth_width = pts_.local_througth_width;
    info.local_avoiding       = pts_.local_avoiding;
    local_obstacles_info_pub_->publish(std::move(info));

    // 同进程内直接通知 mapObstacleDect，无需经过话题订阅
    if (dect_node_) {
        dect_node_->localObsInfoCallback(pts_.local_avoiding);
    }
}

/**
 * @brief 左右侧障碍距离回调：更新左右侧最近障碍距离
 */
void MapObstacleAvoiding::obstacleInfoCallback(
    const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg)
{
    if (operation_mode_ < 1 || operation_mode_ > 3) return;
    left_min_dist_  = msg->left_obs_min_dist;
    right_min_dist_ = msg->right_obs_min_dist;

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "[AVOID][sides] left=%.2f right=%.2f mode=%d",
        left_min_dist_, right_min_dist_, operation_mode_);
}

/**
 * @brief 统一设置局部避障状态信息（所有状态切换均通过此函数完成）
 */
void MapObstacleAvoiding::setLocalAvoidInfo(
    float x, float y, float odom_x, float odom_y,
    float obstacle_width, float local_througth_width,
    bool local_avoiding, Phase avoidance_phase)
{
    pts_.x                    = x;
    pts_.y                    = y;
    pts_.current_odom_x       = odom_x;
    pts_.current_odom_y       = odom_y;
    pts_.obstacle_width       = obstacle_width;
    pts_.local_througth_width = local_througth_width;
    pts_.local_avoiding       = local_avoiding;
    avoidance_phase_          = avoidance_phase;
}

/**
 * @brief 里程计回调：更新当前机器人位置
 */
void MapObstacleAvoiding::odom_callback(const nav_msgs::msg::Odometry::SharedPtr _msg)
{
    odom_x_ = _msg->pose.pose.position.x;
    odom_y_ = _msg->pose.pose.position.y;
}

/**
 * @brief 操作模式回调：更新当前操作模式
 */
void MapObstacleAvoiding::operation_mode_callback(
    const std_msgs::msg::Int32::SharedPtr operation_mode)
{
    operation_mode_ = operation_mode->data;
}

/**
 * @brief 栅格通道入口：两层门控后再分派至 obstacle_point_callback。
 *
 * 第 1 层（空洞激活门）：
 *   只要空洞通道仍激活（depression 上一次 flag=true 距 now 在
 *   depression_priority_window_s_ 之内），栅格消息**无条件丢弃**（不论
 *   栅格自身 flag_obstacle 为 true 还是 false），让状态机完全由空洞驱动；
 *   同时清掉任何挂起的栅格触发候选。
 *
 * 第 2 层（栅格触发静默期）：
 *   即使空洞当前没激活，栅格首次想"NORMAL→AVOIDING"时不立即生效，而是
 *   把消息缓存为"挂起的触发候选"并打上时间戳；后续：
 *     - 静默期内（< grid_trigger_grace_period_s_）若空洞 flag=true 上来，
 *       depressionObsPointCallback 会作废挂起并由空洞自己进 AVOIDING；
 *     - 静默期满（≥ grid_trigger_grace_period_s_）由 30Hz 定时器
 *       localObstaclesInfoPubCallback 提交挂起 msg；
 *     - 期间栅格条件破坏（flag=false 或 base_x ≥ min_dist）→ 作废挂起。
 *
 *   非"NORMAL→AVOIDING"路径（已在 AVOIDING/RESUME 中、或栅格 flag=false）
 *   仍然透传至 obstacle_point_callback，因为这些路径不会下发新的横移指令，
 *   只用于状态机退出检查。
 *
 * 设计动机：
 *   栅格检测器（mapObstacleDect）10Hz、空洞检测器（depression_detector）50Hz；
 *   若栅格抢先把 NORMAL 锁死成 AVOIDING，30Hz 发布定时器立刻把
 *   local_avoiding=true(栅格数据) 发给下游 driving_action_module，
 *   下游 L266-272 的"靠墙横移"分支会立即下发 linear.y 指令 → 车已开始向
 *   错误方向横移；等空洞夺权时已经救不回横移误差。静默期保证下游永远不会
 *   收到"未被空洞先确认过"的栅格 AVOIDING 数据。
 */
void MapObstacleAvoiding::mapObsPointCallback(
    const obstacle_dect_msgs::msg::MapObstaclePoint::SharedPtr mop_msg)
{
    // ── 第 1 层门控：空洞激活窗口内，全丢 ──────────────────────────────
    if (last_depression_active_time_.nanoseconds() != 0 &&
        (this->now() - last_depression_active_time_).seconds() < depression_priority_window_s_)
    {
        if (pending_grid_msg_) {
            RCLCPP_INFO(get_logger(),
                "[AVOID][gate] depression active → discard pending grid trigger");
            pending_grid_msg_.reset();
            pending_grid_trigger_time_ =
                rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        }
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "[AVOID][gate] suppress grid msg — depression active within %.2fs "
            "(grid flag=%d base=(%.2f,%.2f) span=%.2f)",
            depression_priority_window_s_,
            mop_msg->flag_obstacle ? 1 : 0,
            mop_msg->base_pt.x, mop_msg->base_pt.y, mop_msg->obstacle_width);
        return;
    }

    // ── 第 2 层门控：栅格 NORMAL→AVOIDING 触发静默期 ───────────────────
    const bool would_trigger_normal_to_avoiding =
        mop_msg->flag_obstacle &&
        mop_msg->base_pt.x < min_dist_ &&
        avoidance_phase_ == Phase::NORMAL;

    if (would_trigger_normal_to_avoiding) {
        if (!pending_grid_msg_) {
            // 首次挂起：开始静默期
            pending_grid_msg_ = mop_msg;
            pending_grid_trigger_time_ = this->now();
            RCLCPP_INFO(get_logger(),
                "[AVOID][grace] hold grid NORMAL→AVOIDING for %.2fs "
                "(grid base=(%.2f,%.2f) span=%.2f) — waiting for depression",
                grid_trigger_grace_period_s_,
                mop_msg->base_pt.x, mop_msg->base_pt.y, mop_msg->obstacle_width);
            return;
        }

        const double elapsed =
            (this->now() - pending_grid_trigger_time_).seconds();
        if (elapsed < grid_trigger_grace_period_s_) {
            // 静默期内，刷新挂起为最新帧（用最新数据提交）
            pending_grid_msg_ = mop_msg;
            return;
        }

        // 静默期已过 —— 直接在这里提交（避免依赖定时器再延迟一拍）
        RCLCPP_INFO(get_logger(),
            "[AVOID][grace] commit grid trigger after %.3fs (no depression preempt)",
            elapsed);
        pending_grid_msg_.reset();
        pending_grid_trigger_time_ =
            rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        obstacle_point_callback(mop_msg);
        return;
    }

    // 不再满足触发条件（flag=false / base_x≥min_dist / 已在 AVOIDING）→ 作废挂起
    if (pending_grid_msg_) {
        RCLCPP_INFO(get_logger(),
            "[AVOID][grace] cancel pending grid trigger "
            "(flag=%d base_x=%.2f phase=%d)",
            mop_msg->flag_obstacle ? 1 : 0,
            mop_msg->base_pt.x, static_cast<int>(avoidance_phase_));
        pending_grid_msg_.reset();
        pending_grid_trigger_time_ =
            rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    }

    // 透传：用于 AVOIDING/RESUME 阶段的退出检查、或 flag=false 的 NORMAL 维持
    obstacle_point_callback(mop_msg);
}

/**
 * @brief 空洞通道入口：刷新激活时间戳后透传至 obstacle_point_callback。
 *
 * 仅在 flag_obstacle=true 时刷新 last_depression_active_time_，因为
 * depression_detector 实际只会在确认存在空洞时才发布消息（见
 * depression_detector.cpp 中 found_danger 分支），但仍保留显式判断
 * 以防上游策略后续变化。
 *
 * 上升沿夺权（takeover）：
 *   若空洞从"静默"切换到"激活"（rising edge）且此时状态机已处于
 *   AVOIDING/RESUME，则一定是栅格通道抢先触发的避障 —— 状态机里残留
 *   的是栅格的 base_pt / current_odom_x / obstacle_width，空洞数据后续
 *   即使进来也只会撞 AVOIDING 分支的"退出条件检查"，无法覆盖障碍物
 *   信息（见 obstacle_point_callback L1016-1027 注释）。
 *
 *   做法：把状态机强制清回 NORMAL，再调 obstacle_point_callback。
 *   后者读到 flag=true && phase==NORMAL && base_x<min_dist 时会重新触发
 *   NORMAL→AVOIDING，并用空洞的 base_pt / odom / obstacle_width 重写状态。
 *   这样即使是栅格先触发的避障，只要空洞一上线就会被夺权，下游消费的
 *   也是空洞数据。
 */
void MapObstacleAvoiding::depressionObsPointCallback(
    const obstacle_dect_msgs::msg::MapObstaclePoint::SharedPtr mop_msg)
{
    if (mop_msg->flag_obstacle) {
        // 抢断：作废所有挂起的栅格触发候选。这是空洞优先策略的关键 ——
        // 一旦空洞 flag=true，栅格在静默期里挂起的那帧就不能再生效，
        // 让下面 obstacle_point_callback 用空洞自己的数据从 NORMAL 干净起步。
        if (pending_grid_msg_) {
            RCLCPP_INFO(get_logger(),
                "[AVOID][grace] depression preempt → discard pending grid trigger "
                "(grid base was (%.2f,%.2f) span=%.2f, depression base=(%.2f,%.2f) span=%.2f)",
                pending_grid_msg_->base_pt.x, pending_grid_msg_->base_pt.y,
                pending_grid_msg_->obstacle_width,
                mop_msg->base_pt.x, mop_msg->base_pt.y, mop_msg->obstacle_width);
            pending_grid_msg_.reset();
            pending_grid_trigger_time_ =
                rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        }

        const bool was_inactive =
            last_depression_active_time_.nanoseconds() == 0 ||
            (this->now() - last_depression_active_time_).seconds() >= depression_priority_window_s_;

        if (was_inactive && avoidance_phase_ != Phase::NORMAL) {
            // 1) 回滚 obstacle_count_：栅格抢先触发 NORMAL→AVOIDING 时已经
            //    obstacle_count_++ 并发布（见 obstacle_point_callback），
            //    若不回滚，下面空洞重新触发还会再 ++ 一次，造成同一次实际
            //    避障被计两次（下游 RobotDataUploadTcpNode 会重复上报到 TCP）。
            const int rolled_back_count = (obstacle_count_ > 0) ? (obstacle_count_ - 1)
                                                                : 0;
            if (obstacle_count_ != rolled_back_count) {
                obstacle_count_ = rolled_back_count;
                std_msgs::msg::Int32 corrected;
                corrected.data = obstacle_count_;
                obstacle_count_pub_->publish(corrected);
            }

            RCLCPP_WARN(get_logger(),
                "[AVOID][takeover] depression rising → override grid-set state "
                "(prev phase=%d, prev pts: x=%.2f y=%.2f span=%.2f odom=(%.2f,%.2f), "
                "new depression base=(%.2f,%.2f) span=%.2f, "
                "obstacle_count rolled back to %d)",
                static_cast<int>(avoidance_phase_),
                pts_.x, pts_.y, pts_.obstacle_width,
                pts_.current_odom_x, pts_.current_odom_y,
                mop_msg->base_pt.x, mop_msg->base_pt.y, mop_msg->obstacle_width,
                obstacle_count_);

            // 2) 清空栅格写入的所有共享状态：base 系坐标、odom 起点、
            //    obstacle_width / through_width / local_avoiding，并把 phase
            //    回到 NORMAL，让下面 obstacle_point_callback 用空洞数据
            //    重新触发 NORMAL→AVOIDING。
            setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);

            // 3) 强制立刻发布一帧 LocalObstaclesInfo（local_avoiding=false）。
            //
            //    关键：takeover 与"重新触发 AVOIDING"发生在同一次 callback 内，
            //    若不主动发一帧 reset，30Hz 发布定时器只会发布"AVOIDING(空洞数据)"
            //    给下游，下游（DrivingActionModule）从未看到 local_avoiding 的
            //    true→false 跳变，于是：
            //      - local_avoid_direction_ 卡在栅格首次锁定的值（mode==2 时方向错）
            //      - align_flag_ / lateral_flag_ 不会按"避障刚结束"的语义复位
            //
            //    手动调用 localObstaclesInfoPubCallback() 复用现成发布路径，
            //    顺带通过 dect_node_->localObsInfoCallback(false) 通知栅格检测器
            //    退出"收缩矩形"模式；紧接着 obstacle_point_callback 会把 pts_
            //    重新写成空洞数据，下一次 30Hz 定时再把 AVOIDING(空洞) 发出去。
            //    这样下游 driving_action_module.Driving() 流程是：
            //      Cycle N : local_avoiding=true(grid)  → 进 avoiding 块，锁方向
            //      Cycle N+1: local_avoiding=false       → 出 avoiding 块，命中 L290
            //                                              → local_avoid_direction_ = 0
            //      Cycle N+2: local_avoiding=true(dep)  → 重新进 avoiding 块，
            //                                              用空洞数据重锁方向
            localObstaclesInfoPubCallback();
        }

        last_depression_active_time_ = this->now();
    }
    obstacle_point_callback(mop_msg);
}

/**
 * @brief 前方障碍物点回调：核心状态机逻辑
 *
 * 状态转移规则：
 *
 * 无障碍（flag_obstacle == false）：
 *   - AVOIDING → 检查行驶距离是否超过阈值，超过则转 RESUME
 *   - RESUME   → 转 NORMAL
 *   - NORMAL   → 保持 NORMAL
 *
 * 有障碍（flag_obstacle == true）：
 *   - NORMAL 且距离 < min_dist → 触发避障，转 AVOIDING
 *   - AVOIDING → 检查行驶距离是否超过阈值，超过则转 RESUME
 *   - 其他     → 重置为 NORMAL
 *
 * 避障结束判断：|odom_x_ - pts_.current_odom_x| > R_L_ + obstacle_width + 0.1
 */
void MapObstacleAvoiding::obstacle_point_callback(
    const obstacle_dect_msgs::msg::MapObstaclePoint::SharedPtr mop_msg)
{
    if (operation_mode_ < 1 || operation_mode_ > 3) {
        setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);
        if (operation_mode_ == 0) {
            obstacle_count_ = 0;
        }
        return;
    }

    bool flag_obstacle = mop_msg->flag_obstacle;

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "[AVOID][input] flag=%d base=(%.2f,%.2f) hypot=%.2f x_span=%.2f phase=%d "
        "min_dist=%.2f mode=%d odom_x=%.2f",
        flag_obstacle ? 1 : 0,
        mop_msg->base_pt.x, mop_msg->base_pt.y,
        mop_msg->base_min_distance, mop_msg->obstacle_width,
        static_cast<int>(avoidance_phase_),
        min_dist_, operation_mode_, odom_x_);

    if (!flag_obstacle) {
        if (avoidance_phase_ == Phase::AVOIDING) {
            double running_odom = odom_x_ - pts_.current_odom_x;
            double thresh = R_L_ + pts_.obstacle_width + 0.1;
            if (std::fabs(running_odom) > thresh) {
                RCLCPP_WARN(get_logger(),
                    "[AVOID][trans] AVOIDING -> RESUME (no obs) "
                    "run=%.2f thresh=%.2f (R_L=%.2f x_span=%.2f)",
                    running_odom, thresh, R_L_, pts_.obstacle_width);
                setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::RESUME);
            }
        } else if (avoidance_phase_ == Phase::RESUME) {
            RCLCPP_INFO(get_logger(), "[AVOID][trans] RESUME -> NORMAL");
            setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);
        } else {
            setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);
        }
    } else {
        if (mop_msg->base_pt.x < min_dist_ && avoidance_phase_ == Phase::NORMAL) {
            RCLCPP_WARN(get_logger(),
                "[AVOID][trigger] NORMAL -> AVOIDING base_x=%.2f < min_dist=%.2f "
                "base_y=%.2f x_span=%.2f mode=%d sides L=%.2f R=%.2f odom_x=%.2f",
                mop_msg->base_pt.x, min_dist_,
                mop_msg->base_pt.y, mop_msg->obstacle_width,
                operation_mode_, left_min_dist_, right_min_dist_, odom_x_);
            RCLCPP_INFO(this->get_logger(), "用于测试自动掉头前，是否进入避障");

            obstacle_count_++;
            std_msgs::msg::Int32 obstacle_count_msg;
            obstacle_count_msg.data = obstacle_count_;
            obstacle_count_pub_->publish(obstacle_count_msg);
            //local_througth_width = left_min_dist_ - mop_msg->base_pt.y - 0.03
            if (operation_mode_ == 1) {
                setLocalAvoidInfo(
                    mop_msg->base_pt.x, mop_msg->base_pt.y,
                    odom_x_, odom_y_,
                    mop_msg->obstacle_width,
                    left_min_dist_ - mop_msg->base_pt.y - 0.03,
                    true, Phase::AVOIDING);
                RCLCPP_INFO(this->get_logger(),
                    "左巡线, obstacle_width: %f, througth_width: %f",
                    mop_msg->obstacle_width,
                    left_min_dist_ - mop_msg->base_pt.y - 0.03);
            } else if (operation_mode_ == 3) {
                setLocalAvoidInfo(
                    mop_msg->base_pt.x, mop_msg->base_pt.y,
                    odom_x_, odom_y_,
                    mop_msg->obstacle_width,
                    right_min_dist_ + mop_msg->base_pt.y + 0.03,
                    true, Phase::AVOIDING);
                RCLCPP_INFO(this->get_logger(),
                    "右巡线, obstacle_width: %f, througth_width: %f",
                    mop_msg->obstacle_width,
                    right_min_dist_ + mop_msg->base_pt.y + 0.03);
            }
        } else if (avoidance_phase_ == Phase::AVOIDING) {
            double running_odom = odom_x_ - pts_.current_odom_x;
            double thresh = R_L_ + pts_.obstacle_width + 0.12;
            if (std::fabs(running_odom) > thresh) {
                RCLCPP_WARN(get_logger(),
                    "[AVOID][trans] AVOIDING -> RESUME (with obs) "
                    "run=%.2f thresh=%.2f (R_L=%.2f x_span=%.2f)",
                    running_odom, thresh, R_L_, pts_.obstacle_width);
                setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::RESUME);
                RCLCPP_INFO(this->get_logger(),
                    "AVOIDING is %d, success!", flag_obstacle);
            }
        } else {
            setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);
        }
    }
}

// ============================================================
//  main：单进程启动两个节点
// ============================================================

/**
 * @brief 节点入口：在同一进程内同时运行 mapObstacleDect 和 MapObstacleAvoiding 两个节点
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::executors::SingleThreadedExecutor executor;

    auto map_obstacle_dect     = std::make_shared<ductcleanrob_explore::mapObstacleDect>();
    auto map_obstacle_avoiding = std::make_shared<MapObstacleAvoiding>("map_obstacle_avoiding",
                                                                        map_obstacle_dect);

    executor.add_node(map_obstacle_dect);
    executor.add_node(map_obstacle_avoiding);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
