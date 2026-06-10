/**
 * @file slam_manager_node.hpp
 * @brief SLAM 管理节点 - 统一管理 RTAB-Map 的生命周期
 */

#ifndef OBSTACLE_DECT__SLAM_MANAGER_NODE_HPP
#define OBSTACLE_DECT__SLAM_MANAGER_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include "obstacle_dect_msgs/msg/robot_control.hpp"
#include "rtabmap_msgs/msg/odom_info.hpp"

namespace obstacle_dect {

class SlamManagerNode : public rclcpp::Node {
public:
    explicit SlamManagerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~SlamManagerNode() override = default;

private:
    void robotControlCallback(const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg);
    void rtabmapModeCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void odomInfoCallback(const rtabmap_msgs::msg::OdomInfo::SharedPtr msg);
    void operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg);

    void initRTABMap();
    void pauseRTABMap();
    void resetRTABMap();
    void rtabmapRequest(
        rclcpp::Client<std_srvs::srv::Empty>::SharedPtr client,
        const std::string& service_name);

    void statusTimerCallback();

    // 订阅
    rclcpp::Subscription<obstacle_dect_msgs::msg::RobotControl>::SharedPtr robot_control_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rtabmap_mode_sub_;
    rclcpp::Subscription<rtabmap_msgs::msg::OdomInfo>::SharedPtr odom_info_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr operation_mode_sub_;

    // 发布
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr slam_status_pub_;

    // 服务客户端
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_reset_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_pause_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_resume_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr odom_reset_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr odom_pause_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr odom_resume_client_;

    // 定时器
    rclcpp::TimerBase::SharedPtr status_timer_;

    // 状态变量
    bool auto_mode_;
    bool last_auto_mode_;
    bool debug_mode_;
    bool rtabmap_initialized_;
    bool rtabmap_paused_;
    bool odom_info_lost_;
    int  operation_mode_;

    // 参数
    double status_check_rate_;
};

}  // namespace obstacle_dect

#endif  // OBSTACLE_DECT__SLAM_MANAGER_NODE_HPP
