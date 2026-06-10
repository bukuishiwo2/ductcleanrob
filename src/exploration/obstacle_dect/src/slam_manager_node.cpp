/**
 * @file slam_manager_node.cpp
 * @brief SLAM 管理节点实现
 */

#include "obstacle_dect/slam_manager_node.hpp"

namespace obstacle_dect {

SlamManagerNode::SlamManagerNode(const rclcpp::NodeOptions& options)
    : Node("slam_manager_node", options),
      auto_mode_(false),
      last_auto_mode_(false),
      debug_mode_(false),
      rtabmap_initialized_(false),
      rtabmap_paused_(false),
      odom_info_lost_(false),
      operation_mode_(0),
      status_check_rate_(1.0) {

    declare_parameter("status_check_rate", 1.0);
    get_parameter("status_check_rate", status_check_rate_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

    // 订阅
    robot_control_sub_ = create_subscription<obstacle_dect_msgs::msg::RobotControl>(
        "/robot/control/robot_control", qos,
        std::bind(&SlamManagerNode::robotControlCallback, this, std::placeholders::_1));

    // debug 模式下的手动 SLAM 控制（与 map_obstacle_unified 保持相同话题）
    rtabmap_mode_sub_ = create_subscription<std_msgs::msg::Bool>(
        "robot/control/slambutton", qos,
        std::bind(&SlamManagerNode::rtabmapModeCallback, this, std::placeholders::_1));

    // 里程计状态：用于检测 odom 丢失并自动重置
    odom_info_sub_ = create_subscription<rtabmap_msgs::msg::OdomInfo>(
        "odom_info", qos,
        std::bind(&SlamManagerNode::odomInfoCallback, this, std::placeholders::_1));

    // 操作模式：odom 丢失时只在巡线模式（1-3）下触发重置
    operation_mode_sub_ = create_subscription<std_msgs::msg::Int32>(
        "output/sbus/operation_mode", qos,
        std::bind(&SlamManagerNode::operationModeCallback, this, std::placeholders::_1));

    // 发布
    slam_status_pub_ = create_publisher<std_msgs::msg::Int32>("/slam/status", qos);

    // 服务客户端
    rtabmap_reset_client_  = create_client<std_srvs::srv::Empty>("rtabmap/reset");
    rtabmap_pause_client_  = create_client<std_srvs::srv::Empty>("rtabmap/pause");
    rtabmap_resume_client_ = create_client<std_srvs::srv::Empty>("rtabmap/resume");
    odom_reset_client_     = create_client<std_srvs::srv::Empty>("reset_odom");
    odom_pause_client_     = create_client<std_srvs::srv::Empty>("pause_odom");
    odom_resume_client_    = create_client<std_srvs::srv::Empty>("resume_odom");

    status_timer_ = create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / status_check_rate_)),
        std::bind(&SlamManagerNode::statusTimerCallback, this));

    RCLCPP_INFO(get_logger(), "SLAM Manager Node initialized");
    RCLCPP_INFO(get_logger(), "  - status_check_rate: %.1f Hz", status_check_rate_);
    RCLCPP_INFO(get_logger(), "  - slambutton topic : robot/control/slambutton");
    RCLCPP_INFO(get_logger(), "  - U-turn RTAB-Map reset is handled by driving_control");
}

void SlamManagerNode::robotControlCallback(
    const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg) {

    debug_mode_ = msg->debug;
    bool new_auto_mode = msg->auto_mode;

    // 检测 auto_mode 变化
    if (new_auto_mode != last_auto_mode_) {
        RCLCPP_INFO(get_logger(), "Auto mode changed: %s -> %s",
                    last_auto_mode_ ? "true" : "false",
                    new_auto_mode ? "true" : "false");

        if (new_auto_mode) {
            RCLCPP_INFO(get_logger(), "Switching to auto mode, initializing RTAB-Map");
            resetRTABMap();
            //initRTABMap();
        } else {
            RCLCPP_INFO(get_logger(), "Switching to manual mode, pausing RTAB-Map");
            pauseRTABMap();
        }

        last_auto_mode_ = new_auto_mode;
    }

    auto_mode_ = new_auto_mode;

    // 处理 re_measurement 请求
    if (msg->re_measurement) {
        RCLCPP_INFO(get_logger(), "Re-measurement requested, resetting RTAB-Map");
        resetRTABMap();
    }
}

void SlamManagerNode::rtabmapModeCallback(const std_msgs::msg::Bool::SharedPtr msg) {
    if (!debug_mode_) {
        return;
    }

    if (msg->data) {
        RCLCPP_INFO(get_logger(), "[Debug] Manual RTAB-Map init requested");
        initRTABMap();
    } else {
        RCLCPP_INFO(get_logger(), "[Debug] Manual RTAB-Map pause requested");
        pauseRTABMap();
    }
}

void SlamManagerNode::initRTABMap() {
    if (rtabmap_initialized_ && !rtabmap_paused_) {
        RCLCPP_DEBUG(get_logger(), "RTAB-Map already initialized and running");
        return;
    }

    RCLCPP_INFO(get_logger(), "Initializing RTAB-Map...");
    rtabmapRequest(rtabmap_resume_client_, "rtabmap/resume");
    rtabmapRequest(odom_resume_client_,    "resume_odom");

    rtabmap_initialized_ = true;
    rtabmap_paused_ = false;
}

void SlamManagerNode::pauseRTABMap() {
    if (!rtabmap_initialized_ || rtabmap_paused_) {
        RCLCPP_DEBUG(get_logger(), "RTAB-Map already paused or not initialized");
        return;
    }

    RCLCPP_INFO(get_logger(), "Pausing RTAB-Map...");
    rtabmapRequest(rtabmap_pause_client_, "rtabmap/pause");
    rtabmapRequest(odom_pause_client_,    "pause_odom");

    rtabmap_paused_ = true;
}

void SlamManagerNode::resetRTABMap() {
    RCLCPP_INFO(get_logger(), "Resetting RTAB-Map (map + odom)...");

    rtabmapRequest(rtabmap_reset_client_, "rtabmap/reset");
    rtabmapRequest(odom_reset_client_, "reset_odom");
    rtabmapRequest(rtabmap_reset_client_, "rtabmap/reset");

    if (auto_mode_) {
        RCLCPP_INFO(get_logger(), "Re-initializing RTAB-Map after reset");
        rtabmap_initialized_ = false;
        rtabmap_paused_ = false;
        initRTABMap();
    } else {
        rtabmap_initialized_ = false;
        rtabmap_paused_ = true;
    }
}

void SlamManagerNode::rtabmapRequest(
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr client,
    const std::string& service_name) {

    if (!client) {
        RCLCPP_ERROR(get_logger(), "Service client for '%s' is null", service_name.c_str());
        return;
    }

    // 非阻塞检查服务是否可用（0ms 超时，避免在回调中长时间阻塞）
    if (!client->wait_for_service(std::chrono::milliseconds(0))) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Service '%s' not available, skipping", service_name.c_str());
        return;
    }

    // fire-and-forget：不在回调中等待响应，避免阻塞单线程 executor 导致超时
    auto request = std::make_shared<std_srvs::srv::Empty::Request>();
    client->async_send_request(request);
    RCLCPP_INFO(get_logger(), "Service '%s' called (async)", service_name.c_str());
}

void SlamManagerNode::odomInfoCallback(const rtabmap_msgs::msg::OdomInfo::SharedPtr msg) {
    bool lost = msg->lost;

    if (lost && !odom_info_lost_) {
        if (operation_mode_ >= 1 && operation_mode_ <= 3) {
            RCLCPP_WARN(get_logger(),
                "[SlamManager] Odom lost detected (mode=%d), resetting RTAB-Map", operation_mode_);
            resetRTABMap();
        }
    }

    odom_info_lost_ = lost;
}

void SlamManagerNode::operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg) {
    operation_mode_ = msg->data;
}

void SlamManagerNode::statusTimerCallback() {
    std_msgs::msg::Int32 status_msg;

    if (!rtabmap_initialized_) {
        status_msg.data = 0;  // 停止
    } else if (rtabmap_paused_) {
        status_msg.data = 2;  // 暂停
    } else {
        status_msg.data = 1;  // 运行
    }

    slam_status_pub_->publish(status_msg);

    RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 5000,
        "SLAM Status: %s, Auto Mode: %s",
        (status_msg.data == 0 ? "Stopped" : (status_msg.data == 1 ? "Running" : "Paused")),
        auto_mode_ ? "true" : "false");
}

}  // namespace obstacle_dect

// ==================== Main 函数 ====================

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<obstacle_dect::SlamManagerNode>();

    RCLCPP_INFO(node->get_logger(), "SLAM Manager Node started");

    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
