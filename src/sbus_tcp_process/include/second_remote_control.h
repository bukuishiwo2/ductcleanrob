#ifndef ROBOT_CONTROL_H
#define ROBOT_CONTROL_H

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int16.hpp"
#include "std_msgs/msg/string.hpp"
#include "obstacle_dect_msgs/msg/second_remote_control.hpp"
#include <jsoncpp/json/json.h>
#include <thread>


class SecondRemoteControl : public rclcpp::Node
{
    public:
        SecondRemoteControl();


    private:
        void tcpCallback(const std_msgs::msg::String::SharedPtr msg);
        
        // 将 [-1, 1] 范围的浮点数转换为 [15, 239] 范围的整数
        int16_t convertToSbusRange(double value) {
            // 限制输入范围在 [-1, 1]
            if (value < -1.0) value = -1.0;
            if (value > 1.0) value = 1.0;
            
            // 转换公式: output = (input + 1) * 112 + 15
            // -1 -> 15, 0 -> 127, 1 -> 239
            int16_t result = static_cast<int16_t>((value + 1.0) * 112.0 + 15.0);
            return result;
        }

        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tcp_sub_;

        rclcpp::Publisher<obstacle_dect_msgs::msg::SecondRemoteControl>::SharedPtr second_remote_control_pub_;

        std::string tcp_topic_;
        std::string second_remote_control_topic_;

        // bool is_second_control = false;
        int16_t left_x = 127;
        int16_t left_y = 127;
        int16_t right_x = 127;
        int16_t right_y = 127;
        int16_t little_left_x = 127;
        int16_t is_auto_drive = 15;

        obstacle_dect_msgs::msg::SecondRemoteControl data;
};
#endif