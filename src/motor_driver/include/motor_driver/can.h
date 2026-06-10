#define _CAN_H_

#include "rclcpp/rclcpp.hpp"
#include "ros2_socketcan/socket_can_receiver.hpp"
#include "can_msgs/msg/frame.hpp"
#include "motor_driver/robstride.h"
#include "iostream"
#include <stdexcept>
#include <thread>
#include <memory>
#include <sstream>
#include <iomanip>

// can发送者工作空间
using namespace drivers::socketcan;
// 定时器时间参数工作空间
using namespace std::chrono_literals;
using namespace std;

#define robstride1_motor_canId 0x7f
#define robstride2_motor_canId 0x7e
#define robstride_ 0x02

namespace robstrideCan{
class canDriver:public rclcpp::Node 
{
private:
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_msgs_sub_;
    uint8_t CAN_RxDataFrame_[8] = {0};
    int error_code_ = 0;
    int frequency_=0;
    bool debug_;
    CanId receive_id{};
    uint32_t can_id = 0;
    std::chrono::nanoseconds interval_ns_;
    std::unique_ptr<SocketCanReceiver> receiver_;
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_msg_pub_;
	can_msgs::msg::Frame can_feedBack_frame;

public:
    canDriver(string node_name, string sub_topic, string pub_topic); // 初始化函数
    void canSender(const can_msgs::msg::Frame::SharedPtr msg); // 下发can命令
    void canReceiver(); // 接收can反馈信息
    void canRobStride_paraParse(uint32_t extendedID); // 解析RobStride电机扩展ID参数信息

}; // class
} // namespace