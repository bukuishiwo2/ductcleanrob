#define _WHEEL_MOTOR_H_

#include "stdint.h"
#include <sstream>
#include <string>
#include <memory>
#include "math.h"
#include "rclcpp/rclcpp.hpp"
#include "ros2_socketcan/socket_can_receiver.hpp"
#include "can_msgs/msg/frame.hpp"
#include "iostream"
#include <geometry_msgs/msg/twist.hpp>
#include "sensor_msgs/msg/joint_state.hpp"
#include <sensor_msgs/msg/joy.hpp>

// can发送者工作空间
using namespace drivers::socketcan;
// 定时器时间参数工作空间
using namespace std::chrono_literals;
using namespace std;

#define V_MIN -210.0f
#define V_MAX 210.0f
#define I_MIN -33.0f
#define I_MAX 33.0f
#define P_MIN 0.0f
#define P_MAX 360.0f
#define WHEEL_TRACK 0.35f // 轮距
#define WHEEL_D 0.18f  // 轮直径
#define PI 3.141592654f // 圆周率
#define MS_TO_RPM (60.0f / (WHEEL_D * PI)) // m/s --> RPM 单位换算
#define RPM_TO_MS (WHEEL_D * PI / 60.0f) // RPM --> m/s 单位换算
#define SCALE_INT16_MAX 32767

//各种控制模式
#define voltage_open_mode 0x00 // 电压开环模式
#define electric_mode 0x01 // 电流开环模式
#define speed_mode 0x02 // 速度环模式
#define position_mode 0x03 // 位置环模式
#define disenable_mode 0x09 // 失能电机模式
#define enable_mode 0x0a // 使能电机模式(默认使能)

// 通讯地址标识符
// Current CAN_ID: 1
#define Communication_Type_Control_1 0x32 // 对电机CAN_ID为 1 2 3 4 进行控制
#define Communication_Type_Control_2 0x33 // 对电机CAN_ID为 5 6 7 8 进行控制
#define Communication_Type_Set_Mode 0x105 // 对电机设置模式
#define Communication_Type_Set_Fb_Type 0x106 // 设置电机反馈方式 
#define Communication_Type_Query 0x107 // 反馈方式为查询方式时的查询操作
#define Communication_Type_Set_ID 0x108 // 设置电机ID
#define Communication_Type_Set_Terminal_Resister 0x109 // 电机CAN终端电阻选通设置 
#define Communication_Type_Set_Timeover_RW 0x10A // 通信超时读写操作设置
#define Communication_Type_Query_Version 0x10B // 电机固件版本查询
#define Communication_Type_Calibration 0x104 // 电机校验
// 反馈标识符
#define Communication_Type_Feedback_Nor 0x96 // 反馈内容：频率100HZ, 0x96+电机ID
#define Communication_Type_Feedback_Mode 0x200 // 反馈内容: 模式设置完成, 0x200+电机ID
#define Communication_Type_Feedback_Type 0x264 // 反馈内容: 主动方式上报or查询方式上报, 0x264+电机ID
#define Communication_Type_Feedback_Terminal_Resister 0x390 //反馈内容：通信超时读写操作设置, 0x390+电机ID 
#define Communication_Type_Feedback_Timeover_RW 0x2C8 // 反馈内容：超时时间设置, 0x2C8+电机ID
#define Communication_Type_Feedback_Version 0x32C // 反馈内容：固件版本信息, 0x32C+电机ID 

//Get the return value of motor Report
typedef struct report
{
	uint8_t ErrCode; //FeedBack ErrorCode of motor
	float FBSpeed; //FeedBack Speed of motor
	float ECurru; //FeedBack electric current of motor
	float Position; //FeedBack Position of motor
	uint8_t FBMode; //FeedBack Mode of motor
}reporter;

// 查询速度 查询转矩电流 查询电机温度 查询电机位置值 查询故障值 查询当前模式
static const uint8_t Query_List[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06};

// Wheel_Motor电机
class Wheel_Motor : public rclcpp::Node
{
private:		
	uint8_t joint_left_CanId;	// CAN ID : 1(0x01)
	uint8_t joint_right_CanId;  // CAN ID : 2(0x02)

	std::vector<double> last_diff_position = {0.0, 0.0}, last_position = {0.0, 0.0};
	std::vector<std::string> joint_names_ = {"wheel_joint1", "wheel_joint2"};
	std::vector<double> joint_positions_ = {0.0, 0.0};
	std::vector<double> joint_velocity_ = {0.0, 0.0};
	std::vector<double> joint_effort_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

	float (*Motor_Offset_MotoFunc)(float Motor_Tar);
	/* can_msgs 信息类型*/
	can_msgs::msg::Frame wheel_motor_frame;
	/* joint_states 信息类型*/
	sensor_msgs::msg::JointState wheel_joint_states_;
	/* 创建 sensor_msgs::msg::Joy话题订阅者 */
	rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
	/* 创建 can_msgs_frame话题发布者 */
	rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_msg_pub_;
	/* 创建 sensor_msgs::msg::JointState话题发布者 */
	rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
	/* 创建 motor_msgs_frame话题订阅者 */
	rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_msgs_sub_; // sub
	/* 创建 cmd_vel话题订阅者 */
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_; // sub

public:
	uint16_t CANStandardID; // CAN 标准帧 标识符
	uint8_t CAN_TxDataFrame[8]; // CAN 发送数据帧
	uint8_t CAN_RxDataFrame[8]; // CAN 接收数据帧
	uint8_t Temp=0; //FeedBack Temp of motor
    
	Wheel_Motor(std::string node_name, uint8_t joint_left_CanId, uint8_t joint_right_CanId, std::string pub_topic, std::string sub_topic); // wheel motor init and set can id
	void Get_Version(void); // get cur motor version information
	void Driver(uint16_t wheel_left_vel, uint16_t wheel_right_vel); // driver wheel motor
	void Motor_Calibration(void); // motor data frame calibrarion
	void Set_CAN_ID(uint8_t Set_CAN_ID); // set can id
	void Obtain_Motor_Report(can_msgs::msg::Frame::SharedPtr msg); // obtain motor report parameters informations
	void cmd_vel_callback(geometry_msgs::msg::Twist::SharedPtr msg); // sub topic: cmd_vel
	void joy_callback(sensor_msgs::msg::Joy::SharedPtr joy_msgs); // sub topic: joy
	void Set_Control_Mode(uint8_t mode_index); // set wheel motor control mode
	void Motor_Set_FeedBack(unsigned char FeedBack);
	Wheel_Motor(float (*Offset_MotoFunc)(float Motor_Tar) , uint8_t CAN_Id);
	void Get_Wheel_Motor_parameter(uint8_t CanId, uint8_t index1, uint8_t index2, uint8_t index3, uint8_t cus_index);
};