#ifndef ACMEMACH_H
#define ACMEMACH_H

#include "rclcpp/rclcpp.hpp"
#include <stdint.h>
#include "ros2_socketcan/socket_can_common.hpp"
#include "ros2_socketcan/socket_can_sender.hpp"
#include "ros2_socketcan/socket_can_receiver.hpp"
#include "can_msgs/msg/frame.hpp"
#include <chrono>
#include <fstream>
#include <thread>     
#include <functional> 

using namespace drivers::socketcan;
using namespace std::chrono_literals;

#define TWO_POW_20  (1<<20)

// 从机电机ID为0x01，默认主机ID为0x64（100）
#define motor_id    0x01
#define master_id   0x64
#define acme_motor_id    0x01

// 各种控制模式
#define torque_control_mode         0xf9
#define spe_tor_control_mode        0xfa
#define pos_spe_tor_control_mode    0xfb

// 启动电机机,电机按设定好的模式和位置,速度,力矩指令启动运行
#define motor_enable_cmd            0xfc

//停止电机,电机无对外输出力
#define motor_disable_cmd           0xfd

// 设定当前位置为机械零位
#define set_zero_pos_cmd            0xfe

#define Pos_max     1.0         //uint:round
#define Spe_max     58.639      //uint:rad/s
#define Cur_max     4.0         //uint:A

#define Pos_offset  0x8000
#define Spe_offset  0x800
#define Cur_offset  0x800


// class Acmemach_motor : public rclcpp::Node
class Acmemach_motor
{
private:
    uint16_t Master_CAN_ID; 

    uint16_t set_position;
    uint16_t set_speed;
    uint16_t set_torque;

    uint16_t set_pos_kp;
    uint16_t set_pos_kd;

    int32_t motor_position;
    int16_t motor_velocity;
    int16_t motor_current;

    unsigned char can_data_frame[8] = {0};  


    can_msgs::msg::Frame Acmemach_motor_frame;
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_msg_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender_;
    // std::shared_ptr<drivers::socketcan::SocketCanReceiver> can_receiver_;
    CanId can_id_;

    std::thread receive_thread_;

public:
    // Acmemach_motor(std::string node_name, uint8_t motor_canid, std::string pub_topic, std::string sub_topic);
    Acmemach_motor(uint8_t motor_canid);
    ~Acmemach_motor();

    void can_init();

    void control_cmd(uint8_t CAN_id, uint8_t cmd, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender);
    void control_mode_change(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender);
    void reset_mode_change(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender);
    void Set_mode(uint8_t CAN_id, uint16_t mode, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender);
    void Set_ZeroPos(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender);
    void motor_enable(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender);
    void motor_disable(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender);
    void motor_init(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender);
    void motor_control(uint8_t CAN_id, float pos, float vel, float tor, uint16_t kp, uint16_t kd, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender);
    void motor_parameters_analysis(float &pos, uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender, std::shared_ptr<drivers::socketcan::SocketCanReceiver> can_receiver);
    int32_t motor_parameters_analysis_abs_pos(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender, std::shared_ptr<drivers::socketcan::SocketCanReceiver> can_receiver);
};


#endif