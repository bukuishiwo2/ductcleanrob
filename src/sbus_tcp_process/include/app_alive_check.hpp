#ifndef APP_ALIVE_CHECK_H
#define APP_ALIVE_CHECK_H

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/string.hpp"
#include <chrono>
#include <memory>


class AppAliveCheck : public rclcpp::Node {

public:
    AppAliveCheck();

private:
    // 订阅器和发布器
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tcp_sub_;
    rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr app_alive_pub_;
    
    // 定时器
    rclcpp::TimerBase::SharedPtr check_timer_;
    
    // 话题名称
    std::string tcp_topic_;
    std::string app_alive_topic_;
    
    // 状态变量: 1=初始状态(未收到数据), 2=连接正常, 3=连接断开
    int8_t connection_state_ = 1;
    int8_t previous_state_ = 1;  // 用于检测状态变化
    rclcpp::Time last_received_time_;
    
    // 回调函数
    void tcpCallback(const std_msgs::msg::String::SharedPtr msg);
    void checkConnectionStatus();
    void publishState();
};

#endif