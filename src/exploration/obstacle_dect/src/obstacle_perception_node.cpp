/**
 * @file obstacle_perception_node.cpp
 * @brief 统一激光雷达障碍物感知节点实现
 *
 * 整合原 laser_warning_node 与 obstacle_dect_sides_node 的全部功能：
 *   1. 将激光雷达扫描数据按角度分配到六个区域（前方急停/前方/左侧/右侧/左臂/右臂）
 *   2. 计算各区域最近障碍物距离
 *   3. 对左右侧点云做最小二乘直线拟合，估计管道壁偏转角
 *   4. 对偏转角做自适应滤波（One Euro Filter 变体）平滑输出
 *
 * 类声明见 obstacle_dect/obstacle_perception_node.hpp
 */

#include "obstacle_dect/obstacle_perception_node.hpp"

#include <chrono>
#include <string>

namespace obstacle_dect {

// ─────────────────────────────────────────────────────────────────────────────
//  构造函数
// ─────────────────────────────────────────────────────────────────────────────

ObstaclePerceptionNode::ObstaclePerceptionNode(const rclcpp::NodeOptions& options)
    : Node("obstacle_perception_node", options)
{
    declareParams();//  声明参数
    loadParams();//加载参数
    rebuildClassifier();//重构激光雷达扫描点角度分区器的结构体
    rebuildEstimators();//重构管道壁偏转角估计器
    setupInterfaces();//定时发送topic数据

    RCLCPP_INFO(get_logger(),
        "ObstaclePerceptionNode started. lidar=%s, front=%.1f°, sides=%.1f°",
        lidar_type_.c_str(),
        front_laser_angle_,
        sides_laser_angle_);
}

// ─────────────────────────────────────────────────────────────────────────────
//  参数声明与加载
// ─────────────────────────────────────────────────────────────────────────────

void ObstaclePerceptionNode::declareParams()
{
    // 话题
    declare_parameter("scan_topic",               "/scan");
    declare_parameter("output_topic",             "/obstacle/perception");
    declare_parameter("bridge_topic",             "/sidesObsMinDist");
    declare_parameter("debug_left_scan_topic",    "/debug/left_obstacle_scan");
    declare_parameter("debug_right_scan_topic",   "/debug/right_obstacle_scan");
    declare_parameter("debug_front_scan_topic",   "/debug/front_obstacle_scan");

    // 硬件
    declare_parameter("lidar_type", std::string("sllidar"));

    // 角度（总角度，内部取半角使用）
    declare_parameter("front_laser_angle",  62.0);
    declare_parameter("front_stop_angle",   20.0);
    declare_parameter("sides_laser_angle",  20.0);
    declare_parameter("arm_laser_angle",     4.0);

    // 本体偏移补偿
    declare_parameter("front_body_offset", 0.0);
    declare_parameter("sides_body_offset", 0.0);

    // 管道角度标定偏置
    declare_parameter("left_angle_offset",  3.0);
    declare_parameter("right_angle_offset", 3.0);

    // 斜率滤波器
    declare_parameter("slope_filter_freq",        30.0);
    declare_parameter("slope_filter_min_cutoff",   1.6);
    declare_parameter("slope_filter_beta",         0.08);
    declare_parameter("slope_filter_dcutoff",      1.8);

    // 分支识别带：感知层只决定"采集哪段角度的原始 (alpha, perp_dist)"，
    //            开/合判定 + 动态基线全部移到 branch_detector_node 完成。
    declare_parameter("enable_branch_zone",       true);
    declare_parameter("branch_front_offset_deg",  45.0);
    declare_parameter("branch_rear_offset_deg",   45.0);

    // 节点控制
    declare_parameter("frequency",     10);
    declare_parameter("enable_bridge", true);
    declare_parameter("debug",         false);
}

void ObstaclePerceptionNode::loadParams()
{
    get_parameter("scan_topic",   scan_topic_);
    get_parameter("output_topic", output_topic_);
    get_parameter("bridge_topic", bridge_topic_);
    get_parameter("debug_left_scan_topic",  dbg_left_topic_);
    get_parameter("debug_right_scan_topic", dbg_right_topic_);
    get_parameter("debug_front_scan_topic", dbg_front_topic_);

    get_parameter("lidar_type",         lidar_type_);
    get_parameter("front_laser_angle",  front_laser_angle_);
    get_parameter("front_stop_angle",   front_stop_angle_);
    get_parameter("sides_laser_angle",  sides_laser_angle_);
    get_parameter("arm_laser_angle",    arm_laser_angle_);
    get_parameter("front_body_offset",  front_body_offset_);
    get_parameter("sides_body_offset",  sides_body_offset_);
    get_parameter("left_angle_offset",  left_angle_offset_);
    get_parameter("right_angle_offset", right_angle_offset_);
    get_parameter("slope_filter_freq",        slope_freq_);
    get_parameter("slope_filter_min_cutoff",  slope_min_cutoff_);
    get_parameter("slope_filter_beta",        slope_beta_);
    get_parameter("slope_filter_dcutoff",     slope_dcutoff_);

    get_parameter("enable_branch_zone",        branch_enable_);
    get_parameter("branch_front_offset_deg",   branch_front_offset_);
    get_parameter("branch_rear_offset_deg",    branch_rear_offset_);

    get_parameter("frequency",     frequency_);
    get_parameter("enable_bridge", enable_bridge_);
    get_parameter("debug",         debug_);
}

void ObstaclePerceptionNode::rebuildClassifier()
{
    ZoneConfig cfg;
    cfg.lidar_type            = lidar_type_;
    cfg.front_half_angle      = static_cast<float>(front_laser_angle_ / 2.0);
    cfg.front_stop_half_angle = static_cast<float>(front_stop_angle_  / 2.0);
    cfg.sides_half_angle      = static_cast<float>(sides_laser_angle_ / 2.0);
    cfg.arm_half_angle        = static_cast<float>(arm_laser_angle_   / 2.0);
    cfg.front_body_offset     = static_cast<float>(front_body_offset_);
    cfg.sides_body_offset     = static_cast<float>(sides_body_offset_);

    cfg.enable_branch_zone        = branch_enable_;
    cfg.branch_front_offset_deg   = static_cast<float>(branch_front_offset_);
    cfg.branch_rear_offset_deg    = static_cast<float>(branch_rear_offset_);

    classifier_.setConfig(cfg);
}

void ObstaclePerceptionNode::rebuildEstimators()
{
    left_estimator_  = WallAngleEstimator(slope_freq_, slope_min_cutoff_,
                                          slope_beta_, slope_dcutoff_);
    right_estimator_ = WallAngleEstimator(slope_freq_, slope_min_cutoff_,
                                          slope_beta_, slope_dcutoff_);
}

// ─────────────────────────────────────────────────────────────────────────────
//  ROS 接口初始化
// ─────────────────────────────────────────────────────────────────────────────

void ObstaclePerceptionNode::setupInterfaces()
{
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

    scan_sub_ = create_subscription<LaserScan>(
        scan_topic_, qos,
        std::bind(&ObstaclePerceptionNode::scanCallback, this,
                  std::placeholders::_1));

    obstacle_pub_ = create_publisher<ObstacleInfo>(output_topic_, qos);

    if (enable_bridge_) {
        bridge_pub_ = create_publisher<ObstacleInfo>(bridge_topic_, qos);
    }

    if (debug_) {
        left_scan_pub_  = create_publisher<LaserScan>(dbg_left_topic_,  qos);
        right_scan_pub_ = create_publisher<LaserScan>(dbg_right_topic_, qos);
        front_scan_pub_ = create_publisher<LaserScan>(dbg_front_topic_, qos);
    }

    param_timer_ = create_wall_timer(
        std::chrono::milliseconds(1000 / frequency_),
        std::bind(&ObstaclePerceptionNode::updateDynamicParams, this));
}

// ─────────────────────────────────────────────────────────────────────────────
//  动态参数更新（定时器回调）
// ─────────────────────────────────────────────────────────────────────────────

void ObstaclePerceptionNode::updateDynamicParams()
{
    const double prev_front  = front_laser_angle_;
    const double prev_stop   = front_stop_angle_;
    const double prev_sides  = sides_laser_angle_;
    const double prev_arm    = arm_laser_angle_;
    const double prev_fo     = front_body_offset_;
    const double prev_so     = sides_body_offset_;
    const bool   prev_b_en   = branch_enable_;
    const double prev_b_fo   = branch_front_offset_;
    const double prev_b_ro   = branch_rear_offset_;

    get_parameter("front_laser_angle",  front_laser_angle_);
    get_parameter("front_stop_angle",   front_stop_angle_);
    get_parameter("sides_laser_angle",  sides_laser_angle_);
    get_parameter("arm_laser_angle",    arm_laser_angle_);
    get_parameter("front_body_offset",  front_body_offset_);
    get_parameter("sides_body_offset",  sides_body_offset_);
    get_parameter("left_angle_offset",  left_angle_offset_);
    get_parameter("right_angle_offset", right_angle_offset_);

    get_parameter("enable_branch_zone",        branch_enable_);
    get_parameter("branch_front_offset_deg",   branch_front_offset_);
    get_parameter("branch_rear_offset_deg",    branch_rear_offset_);

    if (prev_front != front_laser_angle_ ||
        prev_stop  != front_stop_angle_  ||
        prev_sides != sides_laser_angle_ ||
        prev_arm   != arm_laser_angle_   ||
        prev_fo    != front_body_offset_ ||
        prev_so    != sides_body_offset_ ||
        prev_b_en  != branch_enable_         ||
        prev_b_fo  != branch_front_offset_   ||
        prev_b_ro  != branch_rear_offset_) {
        rebuildClassifier();
        RCLCPP_INFO(get_logger(), "ZoneConfig updated.");
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  核心回调：扫描数据处理
// ─────────────────────────────────────────────────────────────────────────────

void ObstaclePerceptionNode::scanCallback(const LaserScan::SharedPtr msg)
{
    // 1. 分区 + 最近距离
    const ZoneResult zones = classifier_.classify(
        msg->ranges, msg->angle_min, msg->angle_increment);

    // 2. 管道壁偏转角估计（左右独立滤波）
    const double left_angle_raw  = left_estimator_.estimate(zones.left_points);
    const double right_angle_raw = right_estimator_.estimate(zones.right_points);

    // 3. 构造输出消息
    ObstacleInfo out;
    out.front_stop_min_dist = zones.front_stop_min_dist;
    out.front_obs_min_dist  = zones.front_min_dist;
    out.left_obs_min_dist   = zones.left_min_dist;
    out.right_obs_min_dist  = zones.right_min_dist;
    out.left_arm_min_dist   = zones.left_arm_min_dist;
    out.right_arm_min_dist  = zones.right_arm_min_dist;

    // 角度标定：保留与原 obstacle_dect_sides_node 相同的符号约定
    //   left:  published = offset - raw  （取反后加偏置）
    //   right: published = raw + offset  （直接加偏置）
    out.left_angle_k  = static_cast<float>(left_angle_offset_  - left_angle_raw);
    out.right_angle_k = static_cast<float>(right_angle_raw + right_angle_offset_);

    // 分支识别带原始数据：直接把 (alpha, perp_dist) 数组移交给消息
    // 用 std::move 避免一次拷贝；zones 是局部变量，移动后不再使用其分支字段。
    out.branch_left_alphas      = std::move(zones.branch_left_alphas);
    out.branch_left_perp_dists  = std::move(zones.branch_left_perp_dists);
    out.branch_right_alphas     = std::move(zones.branch_right_alphas);
    out.branch_right_perp_dists = std::move(zones.branch_right_perp_dists);

    // 4. 发布
    obstacle_pub_->publish(out);
    if (enable_bridge_ && bridge_pub_) {
        bridge_pub_->publish(out);
    }

    // 5. Debug 日志与可视化
    if (debug_) {
        publishDebugScans(msg, zones);
        RCLCPP_INFO(get_logger(),
            "front=%.3f  stop=%.3f  left=%.3f  right=%.3f  "
            "L_arm=%.3f  R_arm=%.3f  L_k=%.2f°  R_k=%.2f°",
            out.front_obs_min_dist, out.front_stop_min_dist,
            out.left_obs_min_dist,  out.right_obs_min_dist,
            out.left_arm_min_dist,  out.right_arm_min_dist,
            out.left_angle_k,       out.right_angle_k);

        // 分支带原始数据规模 + 各侧 perp_dist 中位数（粗看是否在合理量级）
        auto median_perp = [](const std::vector<float>& v) -> double {
            std::vector<float> finite;
            finite.reserve(v.size());
            for (float x : v) {
                if (std::isfinite(x)) finite.push_back(x);
            }
            if (finite.empty()) return -1.0;  // 全 inf：用 -1 表示"无中位数"
            const size_t mid = finite.size() / 2;
            std::nth_element(finite.begin(), finite.begin() + mid, finite.end());
            return static_cast<double>(finite[mid]);
        };
        RCLCPP_INFO(get_logger(),
            "[BranchRaw] L: rays=%zu med_perp=%.2fm | R: rays=%zu med_perp=%.2fm",
            out.branch_left_alphas.size(),
            median_perp(out.branch_left_perp_dists),
            out.branch_right_alphas.size(),
            median_perp(out.branch_right_perp_dists));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
//  Debug 辅助：发布分区后的子扫描数据
// ─────────────────────────────────────────────────────────────────────────────

void ObstaclePerceptionNode::publishDebugScans(const LaserScan::SharedPtr& src,
                                               const ZoneResult& zones) const
{
    auto makeFiltered = [&](const std::vector<float>& ranges,
                            const std::vector<int>&   indices) -> LaserScan {
        LaserScan out;
        out.header          = src->header;
        out.angle_increment = src->angle_increment;
        out.time_increment  = src->time_increment;
        out.scan_time       = src->scan_time;
        out.range_min       = src->range_min;
        out.range_max       = src->range_max;
        out.ranges          = ranges;
        if (!indices.empty()) {
            out.angle_min = static_cast<float>(
                src->angle_min + indices.front() * src->angle_increment);
            out.angle_max = static_cast<float>(
                src->angle_min + indices.back()  * src->angle_increment);
        } else {
            out.angle_min = src->angle_min;
            out.angle_max = src->angle_max;
        }
        return out;
    };

    if (!zones.left_ranges.empty()) {
        left_scan_pub_->publish(makeFiltered(zones.left_ranges,  zones.left_indices));
    }
    if (!zones.right_ranges.empty()) {
        right_scan_pub_->publish(makeFiltered(zones.right_ranges, zones.right_indices));
    }
    if (!zones.front_ranges.empty()) {
        front_scan_pub_->publish(makeFiltered(zones.front_ranges, zones.front_indices));
    }
}

}  // namespace obstacle_dect

// ─────────────────────────────────────────────────────────────────────────────

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<obstacle_dect::ObstaclePerceptionNode>());
    rclcpp::shutdown();
    return 0;
}
