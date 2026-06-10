/**
 * @file map_obstacle_avoiding.cpp
 * @brief 基于地图的局部障碍物避障状态机节点
 *
 * 功能概述：
 *   接收上游 map_obstacle_dect 节点发布的前方障碍物信息，驱动三阶段避障状态机，
 *   计算可通过宽度，并将避障状态广播给其他模块（如 driving_control）。
 *
 * 状态机阶段（Phase）：
 *   - NORMAL  ：正常行驶，无障碍或障碍距离足够远
 *   - AVOIDING：已触发避障，记录障碍物信息，等待机器人行驶足够距离后退出
 *   - RESUME  ：过渡阶段，避障完成后清零信息，下一帧回到 NORMAL
 *
 * 避障触发条件：
 *   障碍物距离 base_pt.x < min_dist（默认 0.32m）且当前处于 NORMAL 阶段
 *
 * 避障结束条件：
 *   机器人行驶距离 > robot_length + obstacle_width + 0.1m
 *   （robot_length 根据机械臂状态动态切换：旋转2圈时用 robot_whole_length）
 *
 * 话题订阅：
 *   - map_obstacle_topic（默认 "map_obstacle_dect/front_obstacles_point"）：前方障碍物点信息
 *   - odom_topic（默认 "rtabmap/odom"）：里程计，用于计算行驶距离
 *   - "output/sbus/operation_mode"：操作模式（1=左巡线，3=右巡线）
 *   - "sidesObsMinDist"：左右侧最近障碍距离（来自 laser_warning_node）
 *   - "arm_clean_info"：机械臂清洁信息，用于切换机器人有效长度
 *
 * 话题发布：
 *   - "map/local_obstacles_info"：局部避障状态信息，供 map_obstacle_dect 和 driving_control 使用
 *   - obstacle_count_topic（默认 "obstacle_count"）：累计触发避障次数
 *
 * 参数：
 *   - map_obstacle_topic：上游障碍物话题名
 *   - odom_topic：里程计话题名
 *   - min_dist：触发避障的最小距离阈值（m），默认 0.32
 *   - robot_length：机器人有效长度（m），默认 0.60
 *   - robot_whole_length：机器人含机械臂的完整长度（m），默认 0.95
 *   - frequency：状态发布频率（Hz），默认 30
 *   - obstacle_count_topic：避障计数发布话题名
 */

#include <obstacle_dect/map_obstacle_avoiding.hpp>

/**
 * @brief 构造函数：初始化节点参数、订阅/发布、定时器
 * @param node_name ROS 节点名称
 */
MapObstacleAvoiding::MapObstacleAvoiding(std::string node_name)
    : Node(node_name)
{
    // 初始化 TF 缓冲区和监听器（当前未直接使用，预留扩展）
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    // 声明参数及默认值
    this->declare_parameter("map_obstacle_topic", "map_obstacle_dect/front_obstacles_point");
    this->declare_parameter("odom_topic", "rtabmap/odom");
    this->declare_parameter("min_dist", 0.32);              // 触发避障的距离阈值（m）
    this->declare_parameter("robot_whole_length", 0.95);    // 含机械臂的完整机器人长度（m）
    this->declare_parameter("frequency", 30);               // 状态发布频率（Hz）
    this->declare_parameter("robot_length", 0.60);          // 机器人基础长度（m）
    this->declare_parameter<std::string>("obstacle_count_topic", "obstacle_count");

    // 读取参数
    this->get_parameter("map_obstacle_topic", map_obstacle_topic_);
    this->get_parameter("odom_topic", odom_topic_);
    this->get_parameter("min_dist", min_dist_);
    this->get_parameter("robot_length", robot_length_);
    this->get_parameter("robot_whole_length", robot_whole_length_);
    this->get_parameter("frequency", frequency_);
    this->get_parameter("obstacle_count_topic", obstacle_count_topic_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1));

    // 订阅前方障碍物点信息（来自 map_obstacle_dect 节点）
    map_obs_pt_sub_ = this->create_subscription<obstacle_dect_msgs::msg::MapObstaclePoint>(
        map_obstacle_topic_, qos,
        std::bind(&MapObstacleAvoiding::obstacle_point_callback, this, std::placeholders::_1));

    // 订阅里程计，用于计算机器人已行驶距离
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, qos,
        std::bind(&MapObstacleAvoiding::odom_callback, this, std::placeholders::_1));

    // 订阅操作模式（1=左巡线，2=直行，3=右巡线）
    operation_mode_sub_ = this->create_subscription<std_msgs::msg::Int32>(
        "output/sbus/operation_mode", qos,
        std::bind(&MapObstacleAvoiding::operation_mode_callback, this, std::placeholders::_1));

    // 发布局部避障状态信息，供 map_obstacle_dect 和 driving_control 订阅
    local_obstacles_info_pub_ = this->create_publisher<obstacle_dect_msgs::msg::LocalObstaclesInfo>(
        "map/local_obstacles_info", qos);

    // 发布累计避障触发次数（用于调试/统计）
    obstacle_count_pub_ = this->create_publisher<std_msgs::msg::Int32>(obstacle_count_topic_, qos);

    // 订阅左右侧最近障碍距离（来自 laser_warning_node），用于计算可通过宽度
    obstacle_info_sub_ = this->create_subscription<obstacle_dect_msgs::msg::ObstacleInfo>(
        "sidesObsMinDist", qos,
        std::bind(&MapObstacleAvoiding::obstacleInfoCallback, this, std::placeholders::_1));

    // 订阅机械臂清洁信息，根据旋转圈数切换机器人有效长度
    arm_clean_info_sub_ = this->create_subscription<obstacle_dect_msgs::msg::ArmCleanInfo>(
        "arm_clean_info", qos,
        std::bind(&MapObstacleAvoiding::armCleanInfoCallback, this, std::placeholders::_1));

    // 定时器：按 frequency_ 频率定时发布局部避障状态
    auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(1.0 / frequency_));
    local_obstacles_info_pub_timer_ = this->create_wall_timer(
        period, std::bind(&MapObstacleAvoiding::localObstaclesInfoPubCallback, this));

    // 初始化避障状态为 NORMAL（无避障）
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
 * 机械臂旋转 2 圈时，机器人整体占用更长空间，需使用 robot_whole_length_；
 * 否则使用基础长度 robot_length_。
 * R_L_ 用于判断避障结束时机器人是否已完全通过障碍物。
 *
 * @param msg 机械臂清洁信息消息
 */
void MapObstacleAvoiding::armCleanInfoCallback(const obstacle_dect_msgs::msg::ArmCleanInfo::SharedPtr msg)
{
    if (msg->rotation_counts == 2)
    {
        R_L_ = robot_whole_length_; // 机械臂展开，使用完整长度
    }
    else
    {
        R_L_ = robot_length_;       // 机械臂收起，使用基础长度
    }
}

/**
 * @brief 定时器回调：定时发布当前局部避障状态
 *
 * 将内部 pts_ 结构体的数据打包成 LocalObstaclesInfo 消息发布，
 * 供 map_obstacle_dect（动态调整检测矩形）和 driving_control（决策绕行）使用。
 */
void MapObstacleAvoiding::localObstaclesInfoPubCallback()
{
    obstacle_dect_msgs::msg::LocalObstaclesInfo info;
    info.min_distance_pt.x    = pts_.x;                   // 障碍物在 base 坐标系下的 x
    info.min_distance_pt.y    = pts_.y;                   // 障碍物在 base 坐标系下的 y
    info.rtab_odom_x          = pts_.current_odom_x;      // 触发避障时的里程计 x
    info.rtab_odom_y          = pts_.current_odom_y;      // 触发避障时的里程计 y
    info.obstacle_width       = pts_.obstacle_width;      // 障碍物宽度（m）
    info.local_througth_width = pts_.local_througth_width;// 可通过宽度（m）
    info.local_avoiding       = pts_.local_avoiding;      // 是否正在避障
    local_obstacles_info_pub_->publish(std::move(info));
}

/**
 * @brief 左右侧障碍距离回调：更新左右侧最近障碍距离
 *
 * 数据来自 laser_warning_node，用于计算避障时的可通过宽度：
 *   - 左巡线：可通过宽度 = left_min_dist - base_pt.y - 0.03
 *   - 右巡线：可通过宽度 = right_min_dist + base_pt.y + 0.03
 *
 * @param msg 左右侧障碍距离消息
 */
void MapObstacleAvoiding::obstacleInfoCallback(const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg)
{
    // 仅在有效操作模式（1~3）下更新
    if (operation_mode_ < 1 || operation_mode_ > 3) return;
    left_min_dist_  = msg->left_obs_min_dist;
    right_min_dist_ = msg->right_obs_min_dist;
}

/**
 * @brief 统一设置局部避障状态信息
 *
 * 所有状态切换都通过此函数完成，保证状态一致性。
 *
 * @param x                 障碍物在 base 坐标系下的 x（m）
 * @param y                 障碍物在 base 坐标系下的 y（m）
 * @param odom_x            触发避障时的里程计 x（m）
 * @param odom_y            触发避障时的里程计 y（m）
 * @param obstacle_width    障碍物宽度（m）
 * @param local_througth_width 可通过宽度（m）
 * @param local_avoiding    是否正在避障
 * @param avoidance_phase   当前避障阶段
 */
void MapObstacleAvoiding::setLocalAvoidInfo(float x, float y, float odom_x, float odom_y,
    float obstacle_width, float local_througth_width, bool local_avoiding, Phase avoidance_phase)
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
 * @param _msg 里程计消息
 */
void MapObstacleAvoiding::odom_callback(const nav_msgs::msg::Odometry::SharedPtr _msg)
{
    odom_x_ = _msg->pose.pose.position.x;
    odom_y_ = _msg->pose.pose.position.y;
}

/**
 * @brief 操作模式回调：更新当前操作模式
 * @param operation_mode 操作模式消息（1=左巡线，2=直行，3=右巡线）
 */
void MapObstacleAvoiding::operation_mode_callback(const std_msgs::msg::Int32::SharedPtr operation_mode)
{
    operation_mode_ = operation_mode->data;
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
 *     - 记录当前里程计位置、障碍物宽度、可通过宽度
 *     - 累计 obstacle_count_ 并发布
 *   - AVOIDING → 检查行驶距离是否超过阈值，超过则转 RESUME
 *   - 其他     → 重置为 NORMAL
 *
 * 避障结束判断：
 *   |odom_x_ - pts_.current_odom_x| > R_L_ + obstacle_width + 0.1
 *   即机器人已行驶超过（机器人长度 + 障碍物宽度 + 0.1m）
 *
 * @param mop_msg 前方障碍物点消息
 */
void MapObstacleAvoiding::obstacle_point_callback(
    const obstacle_dect_msgs::msg::MapObstaclePoint::SharedPtr mop_msg)
{
    // 操作模式不在 1~3 范围内时，清零状态并返回
    if (operation_mode_ < 1 || operation_mode_ > 3)
    {
        setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);
        if (operation_mode_ == 0)
        {
            obstacle_count_ = 0; // 模式为 0 时重置避障计数
        }
        return;
    }

    bool flag_obstacle = mop_msg->flag_obstacle; // 是否检测到障碍物

    if (!flag_obstacle)
    {
        // ---- 无障碍分支 ----
        if (avoidance_phase_ == Phase::AVOIDING)
        {
            // 正在避障中，检查是否已行驶足够距离
            double running_odom = odom_x_ - pts_.current_odom_x;
            if (std::fabs(running_odom) > (R_L_ + pts_.obstacle_width + 0.1))
            {
                // 已通过障碍物，进入 RESUME 过渡阶段
                setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::RESUME);
            }
        }
        else if (avoidance_phase_ == Phase::RESUME)
        {
            // RESUME 阶段：下一帧直接回到 NORMAL
            setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);
        }
        else if (avoidance_phase_ == Phase::NORMAL)
        {
            // 正常状态，保持清零
            setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);
        }
    }
    else
    {
        // ---- 有障碍分支 ----
        if (mop_msg->base_pt.x < min_dist_ && avoidance_phase_ == Phase::NORMAL)
        {
            // 障碍物距离小于阈值且当前为正常状态 → 触发避障
            RCLCPP_INFO(this->get_logger(), "用于测试自动掉头前，是否进入避障");

            // 累计避障触发次数并发布
            obstacle_count_++;
            std_msgs::msg::Int32 obstacle_count_msg;
            obstacle_count_msg.data = obstacle_count_;
            obstacle_count_pub_->publish(obstacle_count_msg);

            if (operation_mode_ == 1)
            {
                // 左巡线模式：可通过宽度 = 左侧空间 - 障碍物到机器人中心的 y 偏移 - 安全余量
                setLocalAvoidInfo(
                    mop_msg->base_pt.x, mop_msg->base_pt.y,
                    odom_x_, odom_y_,
                    mop_msg->obstacle_width,
                    left_min_dist_ - mop_msg->base_pt.y - 0.03,
                    true, Phase::AVOIDING);
                RCLCPP_INFO(this->get_logger(), "左巡线, obstacle_width: %f, througth_width: %f",
                    mop_msg->obstacle_width, left_min_dist_ - mop_msg->base_pt.y - 0.03);
            }
            else if (operation_mode_ == 3)
            {
                // 右巡线模式：可通过宽度 = 右侧空间 + 障碍物到机器人中心的 y 偏移 + 安全余量
                setLocalAvoidInfo(
                    mop_msg->base_pt.x, mop_msg->base_pt.y,
                    odom_x_, odom_y_,
                    mop_msg->obstacle_width,
                    right_min_dist_ + mop_msg->base_pt.y + 0.03,
                    true, Phase::AVOIDING);
                RCLCPP_INFO(this->get_logger(), "右巡线, obstacle_width: %f, througth_width: %f",
                    mop_msg->obstacle_width, right_min_dist_ + mop_msg->base_pt.y + 0.03);
            }
        }
        else if (avoidance_phase_ == Phase::AVOIDING)
        {
            // 仍在避障中，检查是否已行驶足够距离（即使前方仍有障碍也可能已绕过）
            double running_odom = odom_x_ - pts_.current_odom_x;
            if (std::fabs(running_odom) > (R_L_ + pts_.obstacle_width + 0.1))
            {
                setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::RESUME);
                RCLCPP_INFO(this->get_logger(), "AVOIDING is %d, success!", flag_obstacle);
            }
        }
        else
        {
            // 其他情况（如 RESUME 阶段收到障碍物）：重置为 NORMAL
            setLocalAvoidInfo(0., 0., 0., 0., 0., 0., false, Phase::NORMAL);
        }
    }
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::executors::SingleThreadedExecutor executor;
    auto map_obstacle_avoiding = std::make_shared<MapObstacleAvoiding>("map_obstacle_avoiding");
    executor.add_node(map_obstacle_avoiding);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
