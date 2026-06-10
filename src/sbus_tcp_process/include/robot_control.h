#ifndef ROBOT_CONTROL_H
#define ROBOT_CONTROL_H

#include "rclcpp/rclcpp.hpp"
#include "sbus_tcp_process/msg/sbus.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"
#include "obstacle_dect_msgs/msg/robot_control.hpp"
#include "obstacle_dect_msgs/msg/turn_info.hpp"
#include "image2rtsp/msg/rtsp_config_params.hpp"
#include <cstdint>
#include <jsoncpp/json/json.h>
#include <iostream>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <vector>
#include <chrono>
#include <fstream>
#include <memory>
#include <iomanip>  // for std::put_time
#include <ctime>    // for std::localtime
#include <mutex>
#include <poll.h>
#include <thread>   // 添加thread头文件支持异步处理

#define SPEED_GEAR_CHANNEL_INDX                         4
#define U_TURN_CHANNEL_INDX                             6
#define LINE_PATROL_MODE_CHANNEL_INDEX					8 
// #define OPERATION_MODE_ENABLE_CHANNEL_INDEX             10		//
#define LINE_PATROL_MODE_ENABLE_CHANNEL_INDEX           11
// #define CAR_AUTOMATIC_CHANNEL_INDX                      12
#define CMD_FAN_CHANNEL_INDX                            13
#define CMD_LIGHT_CHANNEL_INDX                          14
#define CMD_ROTATION_COUNTS_INDX						9
   

// #define ARM_MODE_CHANNEL_INDX                           5
// #define HOLLOW_MOTOR_TURN_LEFT_CHANNEL_INDX             7
// #define HOLLOW_MOTOR_TURN_RIGHT_CHANNEL_INDX            12


#define value_low 	15
#define value_mid 	127
#define value_high 	239

class RobotControl : public rclcpp::Node
{
public:
	RobotControl();

	~RobotControl();

private:

	void tcpCallback(const std_msgs::msg::String:: SharedPtr msg) ;

	void uTrunCallback(const std_msgs::msg::Bool::SharedPtr msg) ;

	void uTrun_statusCallback(const std_msgs::msg::Int32::SharedPtr msg);

	void turnInfoCallback(const obstacle_dect_msgs::msg::TurnInfo::SharedPtr msg);

    void sbusCallback(const sbus_tcp_process::msg::Sbus::SharedPtr msg);

    bool check_button_event(int channel_id, int current_value);

    int initSerialPort(const std::string& devicePath, int baudrate);

	bool tryReconnect();

    void cmd_control_light(bool light);

	void cmd_control_fan(bool fan);

	void cmd_control_brush_head(bool brush_head);
	
	// 发送 RTSP 配置
	void send_rtsp_config(int8_t channel, bool record);

    bool sendAndWaitResponse(int fd, const std::vector<uint8_t>& cmd, const std::vector<uint8_t>& expectedResponse, int timeout_ms);

    // bool openRelay(int fd);

    // bool closeRelay(int fd);
	bool open_light(int fd);
	bool close_light(int fd);
	bool open_fan(int fd);
	bool close_fan(int fd);
	bool open_brush_head(int fd);
	bool close_brush_head(int fd);


	rclcpp::Subscription<sbus_tcp_process::msg::Sbus>::SharedPtr sbus_sub_;
	rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tcp_sub_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr turn_in_place_sub_;
	rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr u_turn_status_pub_;

	// rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cmd_rotation_counts_pub_;
	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cmd_light_pub_;
	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cmd_fan_pub_;  
	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cmd_brush_head_pub_;
	// rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cmd_car_automatic_pub_;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr cmd_speed_gear_pub_;
	// rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr cmd_line_patrol_mode_pub_;
	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cmd_line_patrol_mode_enable_pub_;

	// rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cmd_target_point_pub_;
	// rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr cmd_origin_point_pub_;
	rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr max_speed_pub_;
	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr eoa_pub_;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr operation_mode_;
	
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr sides_distance_pub_;
	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr slambutton_pub_;
	
	// RTSP 配置发布器
	rclcpp::Publisher<image2rtsp::msg::RtspConfigParams>::SharedPtr rtsp_config_pub_;

	// rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr is_init_pub_;
	// rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr is_debug_pub_;
	// rclcpp::Publisher<std_msgs::msg::Int8MultiArray>::SharedPtr clean_area_pub_;
	// rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr re_measurement_pub_;

	rclcpp::Publisher<obstacle_dect_msgs::msg::RobotControl>::SharedPtr robot_control_pub_;
	rclcpp::Subscription<obstacle_dect_msgs::msg::TurnInfo>::SharedPtr turn_info_sub_;

	rclcpp::TimerBase::SharedPtr retry_timer_;
	rclcpp::TimerBase::SharedPtr control_timer_;

	// rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arm_mode_pub_;
	// rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hollow_motor_turn_left_pub_;
	// rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hollow_motor_turn_right_pub_;
	


	int u_turn_channel_Indx_;
	int cmd_rotation_counts_index_;
	int cmd_light_channel_Indx_;
	int cmd_fan_channel_Indx_; 
	int car_automatic_channelIndx_;
	int speed_gear_channel_Indx_;
	int line_patrol_mode_channel_index_;
	int line_patrol_mode_enable_channel_index_;
	// int operation_mode_enable_index_;
	int odom_clear_Indx_;
	int target_point_Indx_;
	int origin_point_Indx_;
	int slambutton_Indx_;

	bool is_debug = false; 
	bool is_re_measurement;
	bool pause = false;
	bool auto_mode = false;
	bool auto_mode_last = false;
	bool query_confirm = false;
	bool go_back = false;
	double arm_pitch_speed_set = 0.40;   // rad/s, 默认值与 RobotControl.msg 注释一致
	double arm_yaw_speed_set   = 0.25;   // rad/s, 默认值与 RobotControl.msg 注释一致
	double forward_speed = 0.01;   // m/s, 默认值与 RobotControl.msg 注释一致
	double tao_m1_set = 0.040;   // Nm, 默认值与 RobotControl.msg 注释一致
	double tao_m2_min = 0.002;   // Nm, 默认值与 RobotControl.msg 注释一致
	double tao_m2_max = 0.010;   // Nm, 默认值与 RobotControl.msg 注释一致
	int8_t channel = 1; // 1 = 主摄像头，2 = 副摄像头
	bool is_record = false; // 是否录制视频


	std_msgs::msg::Int8MultiArray clean_area_message;
	

	// int arm_mode_channel_Indx_;
	// int hollow_motor_turn_left_Indx_;
	// int hollow_motor_turn_right_Indx_;

	int prev_sbus_u_turn_value = -1;   
	int pre_sbus_ratation_counts = -1;
	bool u_turn = false;
	bool cmd_u_turn = false;
	bool cmd_rotation_counts = false;
	bool light =false;
	bool last_light = false;
	bool fan = false;
	bool last_fan = false;
	bool car_automatic = false;
	int32_t  speed_gear = 1;					 // 1 = low speed, 2 = normal speed, 3 = high speed
	bool gear_action = true;                     // true 升档�? false  降档
	int32_t  line_patrol_mode = 0;				 // 0 =  mode disable, 1 = mode left, 2 = mode middle, 3 = mode right
	int32_t line_patrol_mode_set_ = 1;			// 1 = mode left, 2 = mode middle, 3 = mode right 
	bool eoa = false; 							// true 强避障， false 若避�?
	int32_t oas = 1;							//  1. 自主避障�?2. 人工判断 3. 人工避障
	int32_t operation_mode = 0;
	int32_t operation_mode_status = 0;
	bool cmd_line_patrol_mode_enable = false;
	bool navigation_mode_enable = false;
	bool odom_clear = false;
	bool last_odom_clear_state  = false; 
	bool target_point = false;
	bool last_target_point = false;
	bool origin_point=false;
	bool last_origin_point=false;
	bool debug_=false;
	bool is_open_fan_ = false;
	bool carIsTurning_=false;
	int32_t u_turn_status = 0;
	std::string light_relay_port_;
	std::string turn_in_place_topic_;
	std::string sbus_topic_;
	std::string sides_distance_topic_;
	std::string slambutton_topic_;
	bool is_turning_ = false;
	bool received_turn_ = false;

	bool botton_light_status_ = false;
	bool botton_fan_status_ = false;

	int32_t sides_distance_value_ = 0;

	std::map<int, bool> pressed_flags_ = {
		{line_patrol_mode_enable_channel_index_, false},
		// {operation_mode_enable_index_, false},
		{odom_clear_Indx_, false},
		{target_point_Indx_, false},
		{origin_point_Indx_, false}
		// {arm_mode_channel_Indx_, false},
		// {hollow_motor_turn_left_Indx_, false},
		// {hollow_motor_turn_right_Indx_, false}
	};

	int gpio_pin_;
	int fd;

	int baudrate_ = 115200;
	
	std::ofstream csv_file_;

	std::mutex serial_mtx_;  // 放到类里，保护串口收发的互斥

	std::mutex data_mutex_; // 定义互斥锁

	// bool arm_mode = false;
	// bool hollow_motor_turn_left = false;
	// bool hollow_motor_turn_right = false;
	
};


#endif