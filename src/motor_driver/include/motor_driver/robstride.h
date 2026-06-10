#ifndef _ROBSTRIDE_H_
#define _ROBSTRIDE_H_

#include "stdint.h"
#include <sstream>
#include <memory>
#include "math.h"
#include "rclcpp/rclcpp.hpp"
#include "can_msgs/msg/frame.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "iostream"
#include <cstdlib>
#include <sensor_msgs/msg/joy.hpp>
#include <chrono>
#include <deque>
#include <vector>
#include <numeric>
#include <algorithm>
#include <mutex>
#include <unordered_map>
#include <fstream>
#include <chrono>
#include <iomanip>

//std::ofstream torque_log_file;

// 定时器时间参数工作空间
using namespace std::chrono_literals;
using namespace std;

#define JOINT1_CAN_ID 0x7e // 关节电机CAN_ID 126
#define JOINT2_CAN_ID 0x7f // 关节电机CAN_ID 127

// 定义碰撞检测方向
enum class CollisionDirection { UP, LEFT, DOWN, RIGHT, NONE };

// 控制状态
enum class MoveState { UP, LEFT, DOWN, RIGHT, RIGHTUP, FINISHED };

#define P_MIN -12.5f
#define P_MAX 12.5f
#define V_MIN -44.0f 
#define V_MAX 44.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -17.0f
#define T_MAX 17.0f

#define Set_mode 	  'j' //设置控制模式
#define Set_parameter 'p' //设置参数
//各种控制模式
#define move_control_mode  0 //运控模式
#define Pos_control_mode   1 //位置模式
#define Speed_control_mode 2 //速度模式
#define Elect_control_mode 3 //电流模式
#define Set_Zero_mode      4 //零点模式
//通信地址
#define Communication_Type_Get_ID 0x00  //获取设备的ID和64位MCU唯一标识符`
#define Communication_Type_MotionControl 0x01  //运控模式用来向主机发送控制指令
#define Communication_Type_MotorRequest 0x02  //用来向主机反馈电机运行状态
#define Communication_Type_MotorEnable 0x03  //电机使能运行
#define Communication_Type_MotorStop 0x04  //电机停止运行
#define Communication_Type_SetPosZero 0x06  //设置电机机械零位
#define Communication_Type_Can_ID 0x07  //更改当前电机CAN_ID
#define Communication_Type_Control_Mode 0x12  //设置电机模式
#define Communication_Type_GetSingleParameter 0x11  //读取单个参数
#define Communication_Type_SetSingleParameter 0x12  //设定单个参数
#define Communication_Type_ErrorFeedback 0x15  //故障反馈帧
#define Communication_Type_Bitrate 0x17 //修改波特率

class data_read_write_one
{
	public:
		uint16_t index;
		float data;
};
static const uint16_t Index_List[] = {0X7005, 0X7006, 0X700A, 0X700B, 0X7010, 0X7011, 0X7014, 0X7016, 0X7017, 0X7018, 0x7019, 0x701A, 0x701B, 0x701C, 0x701D};
// 其中01为1M 02为500K 03为250K 04为125K
static const uint8_t Bitrate_List[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
//18通信类型可以写入的参数列表
//参数变量名  参数地址  描述  类型  字节数  单位/说明
class data_read_write
{
	
	public:
		data_read_write_one run_mode; //0:运控模式 1:位置模式 2:速度模式 3:电流模式 4:零点模式 uint8  1byte
		data_read_write_one iq_ref; //电流模式Iq指令  float 	4byte 	-23~23A
		data_read_write_one spd_ref; //转速模式转速指令  float 	4byte 	-30~30rad/s 
		data_read_write_one imit_torque; //转矩限制  float 	4byte 	0~12Nm  
		data_read_write_one cur_kp; //电流的 Kp  float 	4byte 	默认值 0.125  
		data_read_write_one cur_ki; //电流的 Ki  float 	4byte 	默认值 0.0158  
		data_read_write_one cur_filt_gain; //电流滤波系数filt_gain  float 	4byte 	0~1.0，默认值0.1  
		data_read_write_one loc_ref; //位置模式角度指令  float 	4byte 	rad  
		data_read_write_one limit_spd; //位置模式速度设置  float 	4byte 	0~30rad/s  
		data_read_write_one limit_cur; //速度位置模式电流设置  float 	4byte 	0~23A
		//以下只可读
		data_read_write_one mechPos; //负载端计圈机械角度  float 	4byte 	rad
		data_read_write_one iqf; //iq 滤波值  float 	4byte 	-23~23A
		data_read_write_one	mechVel; //负载端转速  float 	4byte 	-30~30rad/s 	
		data_read_write_one	VBUS; //母线电压  float 	4byte 	V	
		data_read_write_one	rotation; //圈数  int16 	2byte   圈数
		data_read_write(const uint16_t *index_list=Index_List);
};

class KalmanFilter {
	public:
		KalmanFilter(float q = 0.01, float r = 1.0, float p = 1.0, float initial_value = 0.0)
			: Q(q), R(r), P(p), X(initial_value) {}
	
		float update(float measurement) {
			// 预测更新
			P += Q;
	
			// 卡尔曼增益
			float K = P / (P + R);
	
			// 状态更新
			X = X + K * (measurement - X);
	
			// 协方差更新
			P = (1 - K) * P;
	
			return X;
		}
	
	private:
		float Q; // 过程噪声协方差
		float R; // 观测噪声协方差
		float P; // 估计误差协方差
		float X; // 估计值
	};
	
typedef struct
{
	float Angle;
	float Speed;
	float Torque;
	float Temp;
	int pattern; //电机模式（0复位1标定2运行）
}Motor_Pos_RobStrite_Info;

typedef struct
{
	int set_motor_mode;
	float set_current;
	float set_speed;
	float set_Torque;
	float set_angle;
	float set_limit_cur;
	float set_Kp;
	float set_Ki;
	float set_Kd;
}Motor_Set;

//RobStrite_Motor电机
class RobStrite_Motor : public rclcpp::Node
{
private:		
	uint8_t joint1_CanId;	// CAN ID   (默认126(0x7e) 可以通过上位机和通信类型1查看)
	uint8_t joint2_CanId;	// CAN ID   (默认127(0x7f) 可以通过上位机和通信类型1查看)
	uint16_t Master_CAN_ID;	// 主机ID  （会在初始化函数中设定为0x1F）
	float (*Motor_Offset_MotoFunc)(float Motor_Tar);

	std::vector<float> joint_positions_ = {0.0f, 0.0f};
	std::vector<float> joint_velocity_ = {0.0f, 0.0f};
	std::vector<float> joint_effort_ = {0.0f, 0.0f};
	uint8_t joint_param_select = 0;
	std::map<uint8_t, float> torque_map;
	std::map<uint8_t, float> speed_map;
	std::map<uint8_t, float> angle_map;
	std::deque<float> torque_buffer_joint1_;
    std::deque<float> torque_buffer_joint2_;
    std::mutex data_mutex_;

    rclcpp::TimerBase::SharedPtr data_collect_timer_;
    rclcpp::TimerBase::SharedPtr control_timer_;


	Motor_Set Motor_Set_All;		//设定值
	rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_msg_pub_; // pub
	rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_msgs_sub_; // can msgs sub
	can_msgs::msg::Frame robstrite_motor_frame;
	rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_; // joint_state sub
	/* 创建 sensor_msgs::msg::Joy话题订阅者 */
	rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_; // 手柄遥控
	rclcpp::TimerBase::SharedPtr timer_;  

	std::map<uint8_t, KalmanFilter> speed_filters;
	std::map<uint8_t, KalmanFilter> torque_filters;

	// 存储电机扭矩的容器
    std::deque<float> torque_joint1_history;
    std::deque<float> torque_joint2_history;

	// 存储电机角度的容器
    std::deque<float> angle_joint1_history;
    std::deque<float> angle_joint2_history;

	// 存储电机速度的容器
    std::deque<float> speed_joint1_history;
    std::deque<float> speed_joint2_history;

    // 最大保存数量（例如最多保存100个数据点）
    const size_t max_history_size = 10000;

public:
	float output;
	int Can_Motor;
	Motor_Pos_RobStrite_Info Pos_Info;
	data_read_write drw;
    uint8_t error_code;
	uint32_t ID_ExtId; // CAN 扩展ID
	uint8_t CANDataFrame[8]; // CAN 数据帧
	float counter = 0;

	float Torque_joint1 = 0;
	float Torque_joint2 = 0;
	float Speed_joint1 	= 0;
	float Speed_joint2 	= 0;
	float Angle_joint1 	= 0;
	float Angle_joint2 	= 0;

	float T1_set_small 	= 0.05;  // 关节1低档阻力力矩
	float T1_set_middle = 0.50;  // 关节1中档阻力力矩		！！！！
	float T1_set_big 	= 0.70;  // 关节1高档阻力力矩
	float T2_set_small 	= 0.60;  // 关节2低档阻力力矩		！！！！
	float T2_set_middle = 0.80;  // 关节2中档阻力力矩
	float T2_set_big	= 1.00;  // 关节2中档阻力力矩
	float T2_set_max 	= 1.30;  // 关节2高档阻力力矩
    float T_max = 0.50;  // 最大允许力矩
    
	RobStrite_Motor(std::string node_name, uint8_t joint1_CanId, uint8_t joint2_CanId, std::string pub_topic, std::string sub_topic);
	RobStrite_Motor(std::string node_name, float (*Offset_MotoFunc)(float Motor_Tar), uint8_t joint1_CanId, uint8_t joint2_CanId, std::string pub_topic, std::string sub_topic);
	void RobStrite_Get_CAN_ID();
	void trajectory_tracking(void);
	void collect_data();
	float filter_torque(const std::vector<float>& buffer) ;
	MoveState current_state_ = MoveState::UP; // 当前判断状态

    // 碰撞判断函数
    bool check_collision_up();
    bool check_collision_left();
    bool check_collision_down();
    bool check_collision_right();
	bool check_collision_rightup();

    void execute_collision_logic(); // 控制碰撞后的逻辑

    // 控制机器人方向的函数
    void move_up();
    void move_left();
    void move_down();
    void move_right();
	void move_rightup();
	void Set_RobStrite_Motor_parameter(uint16_t Index, float Value, char Value_mode, uint8_t CAN_ID);
	void Get_RobStrite_Motor_parameter(uint16_t Index, uint8_t CAN_ID);
	void Obtain_Motor_Report(can_msgs::msg::Frame::SharedPtr msg);
	void joint_states_callback(sensor_msgs::msg::JointState::SharedPtr msg);
	void joy_callback(sensor_msgs::msg::Joy::SharedPtr joy_msgs); // sub topic: joy
	void RobStrite_Motor_Analysis(uint8_t CAN_ID, can_msgs::msg::Frame::SharedPtr msg);
	void store_torque_data(float torque_joint1, float torque_joint2, float angle_joint1, float angle_joint2, float speed_joint1, float speed_joint2);
	void RobStrite_Motor_move_control(float Torque, float Angle, float Speed, float Kp, float Kd,  uint8_t CAN_ID);
	void RobStrite_Motor_Pos_control(float Speed, float Angle, uint8_t CAN_ID);
	void RobStrite_Motor_Set_Zero_control(uint8_t CAN_ID);
	void RobStrite_Motor_Set_Bitrate(uint8_t index, uint8_t CAN_ID);
	void Enable_Motor();
	void Disenable_Motor(uint8_t clear_error);
	void Set_CAN_ID(uint8_t Set_CAN_ID, uint8_t CAN_ID);
	void Set_ZeroPos(uint8_t CAN_ID);
};

#endif