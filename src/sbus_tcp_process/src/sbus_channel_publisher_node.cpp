/*
 * Copyright 2024 Jens Willy Johannsen <jens@jwrobotics.com>, JW Robotics
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 * SBUS Channel Publisher Node
 *
 * 订阅SBUS数据并发布云台和开关通道话题
 * Subscribes: /sbus
 * Publishes: /sbus/gimbal_pitch, /sbus/gimbal_yaw, /sbus/arm_mode, /sbus/hollow_motor_left, /sbus/hollow_motor_right
 */

#include "rclcpp/rclcpp.hpp"
#include "sbus_tcp_process/msg/sbus.hpp"
#include "std_msgs/msg/int16.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/bool.hpp"
#include <vector>
#include <map>

class SbusChannelPublisher : public rclcpp::Node
{
public:
    SbusChannelPublisher() : Node("sbus_channel_publisher")
    {
        // 声明参数
        this->declare_parameter("target_channels", std::vector<int64_t>{3, 4, 6, 8, 13});
        this->declare_parameter("publish_gimbal", true);    // 是否发布云台归一化?(-1.0-1.0)
        this->declare_parameter("publish_switch", true);    // 是否发布开关布尔?
        this->declare_parameter("topic_prefix", "sbus");    // 话题前缀
        
        // 声明通道名称映射参数（默认基于功能的命名?
        // 使用字符串向量格?: ["channel:name", "channel:name", ...]
        std::vector<std::string> default_name_mappings = {
            "3:gimbal_pitch",       // 云台上下转动
            "4:gimbal_yaw",         // 云台左右转动
            "6:arm_mode",           // 机械臂自/手动开?
            "8:hollow_motor_left",  // 中空电机左转开?
            "13:hollow_motor_right" // 中空电机右转开?
        };
        this->declare_parameter("channel_name_mappings", default_name_mappings);

        // 获取参数
        std::vector<int64_t> target_channels_int64;
        this->get_parameter("target_channels", target_channels_int64);
        this->get_parameter("publish_gimbal", publish_gimbal_);
        this->get_parameter("publish_switch", publish_switch_);
        this->get_parameter("topic_prefix", topic_prefix_);
        
        // 获取通道名称映射
        std::vector<std::string> name_mappings;
        this->get_parameter("channel_name_mappings", name_mappings);
        for (const auto& mapping : name_mappings) {
            RCLCPP_INFO(this->get_logger(), "Processing mapping: '%s'", mapping.c_str());
            size_t colon_pos = mapping.find(':');
            if (colon_pos != std::string::npos) {
                int channel_num = std::stoi(mapping.substr(0, colon_pos));
                std::string channel_name = mapping.substr(colon_pos + 1);
                channel_names_[channel_num] = channel_name;
            }
        }

        // 转换int64_t到int
        for (auto ch : target_channels_int64) {
            target_channels_.push_back(static_cast<int>(ch));
        }

        // 定义QoS
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

        // 创建订阅?
        sbus_sub_ = this->create_subscription<sbus_tcp_process::msg::Sbus>(
            "/sbus", qos,
            std::bind(&SbusChannelPublisher::sbusCallback, this, std::placeholders::_1));

        // 为每个目标通道创建发布?
        for (int channel : target_channels_) {
            // 验证通道范围
            if (channel < 1 || channel > 16) {
                RCLCPP_WARN(this->get_logger(), "Invalid channel number: %d. Skipping.", channel);
                continue;
            }

            ChannelPublishers publishers;

            // 获取通道的功能名?
            std::string channel_name = "channel_" + std::to_string(channel);
            if (channel_names_.find(channel) != channel_names_.end()) {
                channel_name = channel_names_[channel];
            }

            // 云台归一化发布器（只为云台通道创建?
            if (publish_gimbal_ && (channel_name == "gimbal_pitch" || channel_name == "gimbal_yaw")) {
                std::string topic_name = topic_prefix_ + "/" + channel_name;  // 直接发布? /sbus/gimbal_pitch ? /sbus/gimbal_yaw
                publishers.gimbal_pub = this->create_publisher<std_msgs::msg::Float32>(topic_name, qos);
                // RCLCPP_INFO(this->get_logger(), "Created gimbal publisher for %s (channel %d)", topic_name.c_str(), channel);
            }

            // 开关布尔发布器（为开关通道创建?
            if (publish_switch_ && (channel_name == "arm_mode" || channel_name == "hollow_motor_left" || channel_name == "hollow_motor_right")) {
                std::string topic_name = topic_prefix_ + "/" + channel_name;
                publishers.switch_pub = this->create_publisher<std_msgs::msg::Bool>(topic_name, qos);
                
                // 初始化切换开关状?
                switch_states_[channel] = false;         // 开关初始状态为false
                last_raw_values_[channel] = 0;           // 通道初始值设?0
                initialized_channels_[channel] = false;  // 初始化标?
                
                // RCLCPP_INFO(this->get_logger(), "Created switch publisher for %s (channel %d)", topic_name.c_str(), channel);
            }

            channel_publishers_[channel] = publishers;
        }

        // RCLCPP_INFO(this->get_logger(), "SBUS Channel Publisher node started. Monitoring %zu channels.", target_channels_.size());
    }

private:
        // 结构体存储每个通道的发布器
    struct ChannelPublishers {
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr gimbal_pub; // 云台专用归一化发布器
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr switch_pub;    // 开关专用布尔发布器
    };

    // 成员变量
    rclcpp::Subscription<sbus_tcp_process::msg::Sbus>::SharedPtr sbus_sub_;
    std::map<int, ChannelPublishers> channel_publishers_;
    std::vector<int> target_channels_;
    std::map<int, std::string> channel_names_;  // 通道号到功能名称的映?
    bool publish_gimbal_;
    bool publish_switch_;
    
    // 开关状态跟踪（用于切换开关逻辑?
    std::map<int, bool> switch_states_;         // 当前开关状?(true/false)
    std::map<int, int16_t> last_raw_values_;   // 上次通道原始?
    std::map<int, bool> initialized_channels_;  // 通道是否已初始化标志
    std::string topic_prefix_;

    void sbusCallback(const sbus_tcp_process::msg::Sbus::SharedPtr msg)
    {
        // 检查失效保护状?
        if (msg->failsafe) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "SBUS in failsafe mode! Continue processing with caution.");
            // 不返回，继续处理数据但保持警?
        }

        // 为每个目标通道发布数据
        for (int channel : target_channels_) {
            auto it = channel_publishers_.find(channel);
            if (it == channel_publishers_.end()) {
                continue; // 跳过无效通道
            }

            int channel_index = channel - 1; // 转换为数组索引（0-15?
            const ChannelPublishers& publishers = it->second;

            // 发布云台归一化? (-1.0 ? 1.0)
            if (publish_gimbal_ && publishers.gimbal_pub) {
                auto gimbal_msg = std_msgs::msg::Float32();
                
                // 获取原始?
                int16_t raw_value = msg->raw_channels[channel_index];
                
                // 云台归一化参?
                // const int16_t CENTER_VALUE = 992;   // 中性?
                // const int16_t MIN_VALUE = 272;      // 最小?
                // const int16_t MAX_VALUE = 1712;     // 最大?
                const int16_t CENTER_VALUE = 1000;   // 中性?
                const int16_t MIN_VALUE = 280;      // 最小?
                const int16_t MAX_VALUE = 1720;     // 最大?
                
                // 计算归一化?
                float normalized_value = 0.0f;
                if (raw_value > CENTER_VALUE) {
                    // 正值范围：992-1712 映射? 0-1
                    normalized_value = static_cast<float>(raw_value - CENTER_VALUE) / static_cast<float>(MAX_VALUE - CENTER_VALUE);
                } else if (raw_value < CENTER_VALUE) {
                    // 负值范围：272-992 映射? -1-0
                    normalized_value = static_cast<float>(raw_value - CENTER_VALUE) / static_cast<float>(CENTER_VALUE - MIN_VALUE);
                }
                
                // 限制在[-1, 1]范围?
                normalized_value = std::max(-1.0f, std::min(1.0f, normalized_value));
                
                // 对于gimbal_yaw（通道4），反转符号（往右是负值）
                if (channel == 4) {  // gimbal_yaw 是通道4
                    normalized_value = -normalized_value;
                }
                
                gimbal_msg.data = normalized_value;
                publishers.gimbal_pub->publish(gimbal_msg);
            }

            // 发布开关布尔值（切换模式?
            if (publish_switch_ && publishers.switch_pub) {
                // 获取原始?
                int16_t raw_value = msg->raw_channels[channel_index];
                
                // 如果是第一次接收数据，初始化状?
                if (!initialized_channels_[channel]) {
                    switch_states_[channel] = false;  // 初始状态设为false
                    last_raw_values_[channel] = raw_value;  // 记录初始通道?
                    initialized_channels_[channel] = true;  // 标记为已初始?
                    RCLCPP_DEBUG(this->get_logger(), "Channel %d initialized with raw value: %d", 
                               channel, raw_value);
                    continue;  // 跳过第一次处理，避免启动时误触发
                }
                
                // 检测按键状态变?
                bool current_pressed = (raw_value > 1000);  // 大于1000认为是按下状?
                bool last_pressed = (last_raw_values_[channel] > 1000);
                
                // 只在按键从松开变为按下时切换开关状态（上升沿检测）
                if (!last_pressed && current_pressed) {
                    // 按键按下：切换开关状?
                    switch_states_[channel] = !switch_states_[channel];
                    
                    RCLCPP_DEBUG(this->get_logger(), "Button press detected on channel %d, switching state to: %s", 
                               channel, switch_states_[channel] ? "true" : "false");
                }
                
                // 更新上次通道?
                last_raw_values_[channel] = raw_value;
                
                // 发布当前开关状?
                auto switch_msg = std_msgs::msg::Bool();
                switch_msg.data = switch_states_[channel];
                publishers.switch_pub->publish(switch_msg);
            }
        }

        // 调试信息（降低频率输出）
        static int debug_counter = 0;
        if (++debug_counter % 50 == 0) { // ?50次输出一?
            RCLCPP_DEBUG(this->get_logger(), "Published channel data - gimbal_pitch:%d, gimbal_yaw:%d, arm_mode:%d, hollow_motor_left:%d, hollow_motor_right:%d",
                        msg->mapped_channels[2], msg->mapped_channels[3], msg->mapped_channels[5],
                        msg->mapped_channels[10], msg->mapped_channels[15]);
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SbusChannelPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
} 