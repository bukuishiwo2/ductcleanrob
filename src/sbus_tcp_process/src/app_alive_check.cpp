#include "app_alive_check.hpp"

AppAliveCheck::AppAliveCheck() : Node("app_alive_check_node")
{
    // 声明参数
    this->declare_parameter("tcp_topic", "/tcp");
    this->declare_parameter("app_alive_topic", "/app_alive");

    // 获取参数
    this->get_parameter("tcp_topic", tcp_topic_);
    this->get_parameter("app_alive_topic", app_alive_topic_);

    // 初始化时间
    last_received_time_ = this->now();

    // 创建订阅器
    tcp_sub_ = this->create_subscription<std_msgs::msg::String>(
        tcp_topic_,
        10,
        std::bind(&AppAliveCheck::tcpCallback, this, std::placeholders::_1)
    );

    // 创建发布器 (Int8 类型: 1=初始, 2=连接正常, 3=断开)
    app_alive_pub_ = this->create_publisher<std_msgs::msg::Int8>(
        app_alive_topic_,
        10
    );

    // 创建定时器，每100毫秒检查一次连接状态（每秒10次）
    check_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&AppAliveCheck::checkConnectionStatus, this)
    );

    RCLCPP_INFO(this->get_logger(), "AppAliveCheck node started");
    RCLCPP_INFO(this->get_logger(), "Subscribing to: %s", tcp_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Publishing to: %s (Int8: 1=初始, 2=连接正常, 3=断开)", app_alive_topic_.c_str());
}

void AppAliveCheck::tcpCallback(const std_msgs::msg::String::SharedPtr msg)
{
    // 更新最后接收时间
    last_received_time_ = this->now();
    
    // 如果是第一次收到数据，更新状态为连接正常
    if (connection_state_ == 1) {
        connection_state_ = 2;
        // RCLCPP_INFO(this->get_logger(), "First data received, state: 1 -> 2 (连接正常)");
    }
    // 如果之前是断开状态，恢复为连接正常
    else if (connection_state_ == 3) {
        connection_state_ = 2;
        // RCLCPP_INFO(this->get_logger(), "Connection restored, state: 3 -> 2 (连接正常)");
    }
}

void AppAliveCheck::checkConnectionStatus()
{
    // 计算距离上次接收数据的时间
    auto current_time = this->now();
    auto time_diff = (current_time - last_received_time_).seconds();
    
    // 如果超过3秒没有收到数据，判定为断连
    if (time_diff >= 3.0 && connection_state_ == 2) {
        connection_state_ = 3;
        RCLCPP_WARN(this->get_logger(), 
                    "No data for %.1f seconds, state: 2 -> 3 (连接断开)", 
                    time_diff);
       
    }
	publishState();
}

void AppAliveCheck::publishState()
{
    auto msg = std_msgs::msg::Int8();
    msg.data = connection_state_;
    app_alive_pub_->publish(msg);
    
    // RCLCPP_INFO(this->get_logger(), "Published state: %d", connection_state_);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<AppAliveCheck>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
