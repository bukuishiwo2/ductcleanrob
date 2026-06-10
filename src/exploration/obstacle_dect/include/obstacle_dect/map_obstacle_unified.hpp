/**
 * @file map_obstacle_unified.hpp
 * @brief 合并障碍物检测（mapObstacleDect）与局部避障状态机（MapObstacleAvoiding）的统一头文件
 *
 * 包含两个 ROS2 节点类：
 *   - ductcleanrob_explore::mapObstacleDect  ：基于占用栅格地图的前方障碍物检测
 *   - MapObstacleAvoiding                   ：三阶段局部避障状态机
 *
 * 两者通过话题 "map_obstacle_dect/front_obstacles_point" 互联，避障状态则由
 * MapObstacleAvoiding 直接调用 mapObstacleDect::localObsInfoCallback() 传递（同进程直连）。
 * 统一由 map_obstacle_unified 节点进程承载，使用同一个 SingleThreadedExecutor 运行。
 */

#ifndef MAP_OBSTACLE_UNIFIED_HPP
#define MAP_OBSTACLE_UNIFIED_HPP

// ============================================================
//  通用标准库头文件
// ============================================================
#include <cmath>
#include <memory>
#include <chrono>
#include <vector>
#include <fstream>
#include <limits>
#include <utility>

// ============================================================
//  ROS2 核心
// ============================================================
#include "rclcpp/rclcpp.hpp"

// ============================================================
//  消息 / 服务
// ============================================================
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "obstacle_dect_msgs/msg/map_obstacle_point.hpp"
#include "obstacle_dect_msgs/msg/obstacle_info.hpp"
#include "obstacle_dect_msgs/msg/local_obstacles_info.hpp"
#include "obstacle_dect_msgs/msg/arm_clean_info.hpp"
#include "obstacle_dect_msgs/msg/robot_control.hpp"

// ============================================================
//  TF2
// ============================================================
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

// ============================================================
//  共用结构体
// ============================================================

/**
 * @brief 存储避障状态点信息
 */
struct Points {
    float x                   = 0.f; ///< 障碍物在 base 坐标系下的 x（m）
    float y                   = 0.f; ///< 障碍物在 base 坐标系下的 y（m）
    float current_odom_x      = 0.f; ///< 触发避障时的里程计 x（m）
    float current_odom_y      = 0.f; ///< 触发避障时的里程计 y（m）
    float obstacle_width      = 0.f; ///< 障碍物宽度（m）
    float local_througth_width = 0.f; ///< 可通过宽度（m）
    bool  local_avoiding       = false; ///< 是否正在避障
};

// ============================================================
//  mapObstacleDect — 障碍物检测节点
// ============================================================
namespace ductcleanrob_explore
{

/**
 * @brief 基于占用栅格地图的前方障碍物检测节点
 *
 * 在机器人正前方定义可配置矩形检测区域，扫描超过阈值的栅格，
 * 识别障碍物并计算最近点及宽度，发布给下游避障模块，
 * 并根据避障状态动态调整检测矩形。
 * RTAB-Map 生命周期管理已移至独立的 SlamManagerNode。
 */
class mapObstacleDect : public rclcpp::Node
{
    struct robot_control_info {
        uint8_t clean_area[4];
        bool debug        = false;
        bool re_measurement = false;
        bool auto_mode    = false;
        bool pause        = false;
    };

public:
    mapObstacleDect();
    ~mapObstacleDect();

private:
    // ---------- 发布 ----------
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr              front_obs_pub_;
    rclcpp::Publisher<obstacle_dect_msgs::msg::MapObstaclePoint>::SharedPtr    map_obs_pt_pub_;

    // ---------- 订阅 ----------
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr              map_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr                      operation_mode_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::RobotControl>::SharedPtr     robot_control_sub_;

    // ---------- 定时器 ----------
    rclcpp::TimerBase::SharedPtr front_scan_timer_;

    // ---------- 变量 ----------
    std::string map_topic_;
    enum class Side { LEFT, RIGHT, MIXED, UNKNOWN };

    double rect_length_        = 0.;
    double frequency_          = 0.;
    double robot_left_width_   = 0.;
    double robot_right_width_  = 0.;
    double rect_left_width_    = 0.;
    double rect_right_width_   = 0.;
    int    occ_thresh_         = 40;
    int    stride_             = 1;
    int    operation_mode_     = 0;
    bool   debug_              = false;
    int    filter_obstacle_points_ = 0;
    bool   local_avoiding_     = false;
    bool   clean_area_empty_   = false;

    rclcpp::Time last_avoiding_time_;
    rclcpp::Time last_local_avoiding_time_;

    nav_msgs::msg::OccupancyGrid::SharedPtr map_;
    std::shared_ptr<tf2_ros::Buffer>              tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener>   tf_listener_;
    std::ofstream                                 obstacles_point_csv_file_;
    robot_control_info                            robot_control_info_;
    bool robot_control_init_ = false;

    // ---------- 回调 ----------
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr map);
    void operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg);
    void robotControlCallback(const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg);

public:
    void localObsInfoCallback(bool local_avoiding);

    // ---------- 功能函数 ----------
    void setMapObsPtsInfo(bool flag_obstacle, float map_pt_x, float map_pt_y,
                          float base_pt_x, float base_pt_y, float min_dist, float width);
    geometry_msgs::msg::Point cellCenterToWorld(int gx, int gy) const;
    void visualizeFrontRectObstacles(const std::vector<geometry_msgs::msg::Point>& pts,
                                     double length_m, double left_width_m, double right_width_m);
    double yawFromQuat(const geometry_msgs::msg::Quaternion& q);
    bool findObstaclesInFrontRect(double length_m, double left_width_m, double right_width_m,
                                  std::vector<geometry_msgs::msg::Point>& pts_in_map,
                                  int8_t occ_thresh, int stride);
    bool pickFrontEdgeObstacle(const std::vector<geometry_msgs::msg::Point>& pts_in_map,
                               geometry_msgs::msg::Point& chosen_in_map, Side& side);
    void visualizePickedObstacle(const geometry_msgs::msg::Point& p_in_map, Side side);
    bool findMinDistanceObstacle(const std::vector<geometry_msgs::msg::Point>& pts_in_map,
                                 geometry_msgs::msg::Point& min_map_pt,
                                 geometry_msgs::msg::Point& min_base_pt, float& obstacle_width);
    std::pair<bool, double> fitLineAndGetSlope(
        const std::vector<geometry_msgs::msg::Point>& pts_in_map) const;
    bool transformPoint(const geometry_msgs::msg::Point& p_in_map,
                        geometry_msgs::msg::Point& tf_point,
                        std::string frame_id, std::string target_frame_id) const;
    void visualizeMinDistancePoint(const geometry_msgs::msg::Point& p_in_map);
    void start();
    void findObsAndVisual();
    void dectFrontRectTimerCb();
};

} // namespace ductcleanrob_explore

// ============================================================
//  MapObstacleAvoiding — 局部避障状态机节点
// ============================================================

/**
 * @brief 基于地图的局部障碍物避障状态机节点
 *
 * 接收 mapObstacleDect 发布的前方障碍物信息，驱动三阶段避障状态机，
 * 计算可通过宽度，并将避障状态广播给其他模块（如 driving_control）。
 *
 * 状态机阶段（Phase）：
 *   - NORMAL  ：正常行驶
 *   - AVOIDING：触发避障，等待机器人行驶足够距离后退出
 *   - RESUME  ：过渡阶段，避障完成后清零，下一帧回到 NORMAL
 */
class MapObstacleAvoiding : public rclcpp::Node
{
public:
    explicit MapObstacleAvoiding(std::string node_name,
                                  std::shared_ptr<ductcleanrob_explore::mapObstacleDect> dect_node);
    ~MapObstacleAvoiding();

private:
    enum class Phase { NORMAL, AVOIDING, RESUME };

    // ---------- 参数 ----------
    std::string map_obstacle_topic_;
    std::string odom_topic_;
    std::string obstacle_count_topic_;

    double  robot_whole_length_ = 0.95; ///< 含机械臂的完整长度（m）
    double  robot_length_       = 0.60; ///< 机器人基础长度（m）
    float   min_dist_           = 0.f;  ///< 触发避障的距离阈值（m）
    double  frequency_          = 30.0; ///< 状态发布频率（Hz）

    // ---------- 底部空洞（depression_detector）输入 ----------
    /**
     * @brief 空洞消息话题名（默认 "depth/depression_obstacle_point"）。
     *        消息格式与栅格通道同构（MapObstaclePoint），订阅后直接送入
     *        obstacle_point_callback —— 即除了"订阅自不同 topic"以外，
     *        空洞与栅格在本节点内部走完全一致的状态机与发布逻辑。
     */
    std::string depression_obstacle_topic_;

    // ---------- 空洞优先级门控 ----------
    /**
     * @brief 空洞通道最近一次上报"有效障碍"（flag_obstacle=true）的时刻。
     *        depression_detector 仅在确实检测到空洞时才发布消息，因此该时间戳
     *        距 now() 在 depression_priority_window_s_ 之内即视为"空洞通道激活"。
     */
    rclcpp::Time last_depression_active_time_;

    /**
     * @brief 空洞优先窗口（秒）。窗口内若空洞通道仍激活，则栅格通道上报的
     *        flag_obstacle=true 一律丢弃，避免栅格抢先把状态机锁死在 AVOIDING
     *        从而吞掉真正应该处理的空洞数据。
     *        默认 0.3s（栅格 10Hz 周期 0.1s，给 3 倍冗余）。
     */
    double depression_priority_window_s_ = 0.3;

    /**
     * @brief 栅格触发静默期（秒）。
     *
     *        栅格首次想"NORMAL→AVOIDING"时不立即生效，而是 hold 一个挂起态等
     *        grid_trigger_grace_period_s_，期间：
     *          - 空洞 flag=true 上来：作废挂起，让空洞干净地进 AVOIDING
     *          - 期满未被空洞抢断：用最新的栅格帧补一次 obstacle_point_callback
     *
     *        默认 0.15s（空洞 50Hz 在此期间最多发 ~7 帧，足够触发夺权）。
     *
     *        没有这个静默期会出现：栅格抢跑触发 AVOIDING → 30Hz timer 立刻把
     *        local_avoiding=true(grid 数据) 发给下游 → driving_action_module
     *        进入 L266-272 的"靠墙横移"分支并下发 linear.y 指令 → 等空洞夺权
     *        时车已经向错误方向横移过了。
     */
    double grid_trigger_grace_period_s_ = 0.15;

    /**
     * @brief 当前挂起的栅格触发候选帧（栅格首次想触发时缓存的最新 msg）。
     *        非空表示有挂起；后续栅格帧会刷新它（取最新数据用于提交）。
     */
    obstacle_dect_msgs::msg::MapObstaclePoint::SharedPtr pending_grid_msg_;

    /**
     * @brief 挂起栅格触发的起始时刻；与 pending_grid_msg_ 配对。
     */
    rclcpp::Time pending_grid_trigger_time_;

    // ---------- 状态变量 ----------
    Phase  avoidance_phase_  = Phase::NORMAL;
    double odom_x_           = 0.;
    double odom_y_           = 0.;
    int    operation_mode_   = 0;
    float  left_min_dist_    = 0.f;
    float  right_min_dist_   = 0.f;
    float  R_L_              = 0.f; ///< 当前有效机器人长度（动态切换）
    int    obstacle_count_   = 0;
    Points pts_;

    // ---------- TF ----------
    std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    // ---------- 订阅 / 发布 ----------
    rclcpp::Subscription<obstacle_dect_msgs::msg::MapObstaclePoint>::SharedPtr  map_obs_pt_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::MapObstaclePoint>::SharedPtr  depression_obs_pt_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr                       operation_mode_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr                    odom_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::ObstacleInfo>::SharedPtr      obstacle_info_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::ArmCleanInfo>::SharedPtr      arm_clean_info_sub_;
    rclcpp::Publisher<obstacle_dect_msgs::msg::LocalObstaclesInfo>::SharedPtr   local_obstacles_info_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr                          obstacle_count_pub_;
    rclcpp::TimerBase::SharedPtr                                                local_obstacles_info_pub_timer_;

    // ---------- 同进程直连 ----------
    std::shared_ptr<ductcleanrob_explore::mapObstacleDect> dect_node_;

    // ---------- 回调 ----------
    void obstacle_point_callback(const obstacle_dect_msgs::msg::MapObstaclePoint::SharedPtr mop_msg);

    /**
     * @brief 栅格通道（map_obstacle_dect）订阅入口。
     *        命中"空洞激活窗口 && msg->flag_obstacle"时直接丢弃；否则透传至
     *        obstacle_point_callback()。
     */
    void mapObsPointCallback(const obstacle_dect_msgs::msg::MapObstaclePoint::SharedPtr mop_msg);

    /**
     * @brief 空洞通道（depression_detector）订阅入口。
     *        若 flag_obstacle=true，则刷新 last_depression_active_time_；
     *        随后无条件透传至 obstacle_point_callback()。
     */
    void depressionObsPointCallback(const obstacle_dect_msgs::msg::MapObstaclePoint::SharedPtr mop_msg);

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr _msg);
    void operation_mode_callback(const std_msgs::msg::Int32::SharedPtr operation_mode);
    void localObstaclesInfoPubCallback();
    void obstacleInfoCallback(const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg);
    void armCleanInfoCallback(const obstacle_dect_msgs::msg::ArmCleanInfo::SharedPtr msg);

    // ---------- 功能函数 ----------
    void setLocalAvoidInfo(float x, float y, float odom_x, float odom_y,
                           float obstacle_width, float local_througth_width,
                           bool local_avoiding, Phase avoidance_phase);
};

#endif // MAP_OBSTACLE_UNIFIED_HPP
