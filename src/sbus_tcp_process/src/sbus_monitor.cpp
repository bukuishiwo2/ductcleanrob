#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <sstream>

#include "rclcpp/rclcpp.hpp"
// 包含你的自定义消息头文件
// 请根据实际生成的文件名调整，通常是 包名/msg/消息名.hpp
#include "sbus_tcp_process/msg/sbus.hpp"

using std::placeholders::_1;

class SbusMonitor : public rclcpp::Node
{
public:
  SbusMonitor()
  : Node("sbus_monitor_node"), initialized_(false)
  {
    // 订阅 /sbus 话题
    subscription_ = this->create_subscription<sbus_tcp_process::msg::Sbus>(
      "/sbus", 10, std::bind(&SbusMonitor::topic_callback, this, _1));

    RCLCPP_INFO(this->get_logger(), "SBUS Monitor Started. Waiting for data...");
  }

private:
  void topic_callback(const sbus_tcp_process::msg::Sbus::SharedPtr msg)
  {
    // 1. 如果是第一帧数据，建立基准
    if (!initialized_) {
      last_msg_ = *msg;
      initialized_ = true;
      RCLCPP_INFO(this->get_logger(), "Received first frame. Monitoring strictly for ANY change...");
      return;
    }

    std::stringstream ss;
    bool has_change = false;

    // 2. 逐个通道严格对比 (Assuming 16 channels)
    // 注意：根据你的 msg 定义，channels 可能是 std::vector 或 std::array
    // 这里使用 size() 来通用处理
    size_t channel_count = msg->raw_channels.size();
    
    for (size_t i = 0; i < channel_count; ++i) {
      if (msg->raw_channels[i] != last_msg_.raw_channels[i]) {
        ss << "\n  [CH " << i + 1 << "] " 
           << last_msg_.raw_channels[i] << " -> " << msg->raw_channels[i];
        has_change = true;
      }
    }

    // 3. 对比标志位
    if (msg->frame_lost != last_msg_.frame_lost) {
      ss << "\n  [FrameLost] " << (last_msg_.frame_lost ? "True" : "False") 
         << " -> " << (msg->frame_lost ? "True" : "False");
      has_change = true;
    }

    if (msg->failsafe != last_msg_.failsafe) {
      ss << "\n  [Failsafe] " << (last_msg_.failsafe ? "True" : "False") 
         << " -> " << (msg->failsafe ? "True" : "False");
      has_change = true;
    }

    // 4. 如果有变化，打印并更新
    if (has_change) {
      RCLCPP_WARN(this->get_logger(), "Diff Detected:%s", ss.str().c_str());
      // 更新基准，准备下一次对比
      last_msg_ = *msg; 
    }
  }

  rclcpp::Subscription<sbus_tcp_process::msg::Sbus>::SharedPtr subscription_;
  sbus_tcp_process::msg::Sbus last_msg_;
  bool initialized_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SbusMonitor>());
  rclcpp::shutdown();
  return 0;
}