#define _WHEEL_MOTOR_H_

#include "stdint.h"
#include <sstream>
#include <string>
#include <memory>
#include "math.h"
#include "iostream"
#include "serial_driver/serial_driver.hpp"
#include "rclcpp/rclcpp.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"

// 定时器时间参数工作空间
using namespace std::chrono_literals;
using namespace std;

#define LENGTH 10

#define WHEEL_JOINT1_ID 0x01
#define WHEEL_JOINT2_ID 0x02
#define WHEEL_JOINT3_ID 0x03
#define WHEEL_JOINT4_ID 0x04

#define V_MIN -330.0f
#define V_MAX 330.0f
#define I_MIN -8.0f
#define I_MAX 8.0f
#define P_MIN 0.0f
#define P_MAX 360.0f
#define SCALE_INT16_MAX 32767

//各种控制模式
#define electric_mode 0x01 // 电流开环模式
#define speed_mode 0x02 // 速度环模式
#define position_mode 0x03 // 位置环模式

// 通讯地址标识符
#define Communication_Type_Set_Mode 0xA0 // 对电机设置模式
#define Communication_Type_Control_Motor 0x64 // 对电机控制驱动
#define Communication_Type_Get_Motor 0x74 // 设置电机反馈方式 
#define Communication_Type_Set_ID1 0xAA // 设置电机ID head1
#define Communication_Type_Set_ID2 0x55 // 设置电机ID head2
#define Communication_Type_Set_ID3 0x53 // 设置电机ID head3
#define Communication_Type_Query_Motor 0xc8 // 查询电机参数 Query motor

const uint8_t CRC8Table[] = {  
    0, 94, 188, 226, 97, 63, 221, 131, 194, 156, 126, 32, 163, 253, 31, 65,  
    157, 195, 33, 127, 252, 162, 64, 30, 95, 1, 227, 189, 62, 96, 130, 220,  
    35, 125, 159, 193, 66, 28, 254, 160, 225, 191, 93, 3, 128, 222, 60, 98,  
    190, 224, 2, 92, 223, 129, 99, 61, 124, 34, 192, 158, 29, 67, 161, 255,  
    70, 24, 250, 164, 39, 121, 155, 197, 132, 218, 56, 102, 229, 187, 89, 7,  
    219, 133, 103, 57, 186, 228, 6, 88, 25, 71, 165, 251, 120, 38, 196, 154,  
    101, 59, 217, 135, 4, 90, 184, 230, 167, 249, 27, 69, 198, 152, 122, 36,  
    248, 166, 68, 26, 153, 199, 37, 123, 58, 100, 134, 216, 91, 5, 231, 185,  
    140, 210, 48, 110, 237, 179, 81, 15, 78, 16, 242, 172, 47, 113, 147, 205,  
    17, 79, 173, 243, 112, 46, 204, 146, 211, 141, 111, 49, 178, 236, 14, 80,  
    175, 241, 19, 77, 206, 144, 114, 44, 109, 51, 209, 143, 12, 82, 176, 238,  
    50, 108, 142, 208, 83, 13, 239, 177, 240, 174, 76, 18, 145, 207, 45, 115,  
    202, 148, 118, 40, 171, 245, 23, 73, 8, 86, 180, 234, 105, 55, 213, 139,  
    87, 9, 235, 181, 54, 104, 138, 212, 149, 203, 41, 119, 244, 170, 72, 22,  
    233, 183, 85, 11, 136, 214, 52, 106, 43, 117, 151, 201, 74, 20, 246, 168,  
    116, 42, 200, 150, 21, 75, 169, 247, 182, 232, 10, 84, 215, 137, 107, 53  
};

// Wheel_Motor电机
class Wheel_Motor : public rclcpp::Node
{
private:		
	uint8_t wheel_joint1_Id_;  // ID : 1(0x01)
	uint8_t wheel_joint2_Id_;  // ID : 2(0x02)
    uint8_t wheel_joint3_Id_;  // ID : 3(0x03)
    uint8_t wheel_joint4_Id_;  // ID : 4(0x04)

	vector<double> last_diff_position = {0.0, 0.0, 0.0, 0.0}, last_position = {0.0, 0.0, 0.0, 0.0};
	vector<std::string> joint_names_ = {"wheel_joint1", "wheel_joint2", "wheel_joint3", "wheel_joint4"};
	vector<double> joint_positions_ = {0.0, 0.0, 0.0, 0.0};
	vector<double> joint_velocity_ = {0.0, 0.0, 0.0, 0.0};
	vector<double> joint_effort_ = {0.0, 0.0, 0.0, 0.0};

    vector<uint8_t> TxDataFrame = vector<uint8_t>(LENGTH); // 发送数据帧
	vector<uint8_t> RxDataFrame = vector<uint8_t>(LENGTH); // 接收数据帧

	size_t TxDataSize_=0;
	const size_t RxDataSize_=0;
	string frame_id_;
	float wheels_separation_=0.;
	float wheel_distance_=0.;
	string cmd_vel_topic_;
	int motor_obtain_frequency_=0;
	int frequency_=20;
	string port_name_;
	float ms_to_rpm_=0.;
	float rpm_to_ms_=0.;
	bool debug_;
	float wheel_left_vel_=0., wheel_right_vel_=0.;
	bool use_mecanum_=false;
	float wheel_base_=0.0; // 前后轮距
	float track_width_=0.0; // 左右轮距
	float mWheel_motor1_=0., mWheel_motor2_=0., mWheel_motor3_=0., mWheel_motor4_=0.;
	size_t setMotorCounter_ = 0;

	shared_ptr<drivers::serial_driver::SerialDriver> serial_driver1_;
  	shared_ptr<drivers::common::IoContext> io_context_;

	/* joint_states 信息类型*/
	sensor_msgs::msg::JointState wheel_joint_states_;
	/* 创建 sensor_msgs::msg::JointState话题发布者 */
	rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
	/* 创建 cmd_vel 话题订阅者（唯一速度源，由 driving_control 仲裁后发布） */
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motor_brake_mode_sub_;
	/* 创建定时器 */
	rclcpp::TimerBase::SharedPtr joint_state_pub_timer_;
	bool motorBrakeMode_=false;
	uint16_t degree_to_uint16(float degree);

public:
    
	Wheel_Motor(std::string node_name, uint8_t wheel_joint1_Id, uint8_t wheel_joint2_Id, uint8_t wheel_joint3_Id, uint8_t wheel_joint4_Id); // wheel motor init and set can id

	void Control_Motor(uint16_t Speed, uint8_t ID, uint8_t Acce, uint8_t Brake_P); // driver wheel motor
	unsigned char CRC8_Table(unsigned char *p, int counter);
    void Get_Motor(uint8_t ID);
    void Set_MotorMode(uint8_t Mode, uint8_t ID);
    void Set_MotorID(uint8_t ID);
    void Query_Motor(uint8_t ID);
    void Send_Motor(uint8_t ID);
	void Obtain_Motor_Report(uint8_t ID, auto port);
	void init_Serial(void);
	void joint_state_pub_callback();
	
	void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg); // sub topic: cmd_vel
	void motorBrakeModeCallback(const std_msgs::msg::Bool::SharedPtr msg);
};