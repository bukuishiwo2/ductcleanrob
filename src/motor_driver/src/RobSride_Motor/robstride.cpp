#include "motor_driver/robstride.h"

/*******************************Mathmatic Function************************************/
float uint16_to_float(uint16_t x,float x_min,float x_max,int bits)
{ // 4位16进制数据to浮点型数据
    uint32_t span = (1 << bits) - 1;
    float offset = x_max - x_min;
    return offset * x / span + x_min;
}

int float_to_uint(float x,float x_min,float x_max,int bits)
{ // 浮点型数据to两位16进制数据
	float span = x_max - x_min;
	float offset = x_min;
	if(x > x_max) x = x_max;
	else if(x < x_min) x = x_min;
	return (int) ((x - offset)*((float)((1<<bits)-1))/span);
}

float Byte_to_float(uint8_t* bytedata)  
{ // 字节型16进制数据to浮点型数据
	uint32_t data = bytedata[7]<<24|bytedata[6]<<16|bytedata[5]<<8|bytedata[4];
	float data_float = *(float*)(&data);
    return data_float;  
}

/*******************************RobStride Function************************************/
RobStrite_Motor::RobStrite_Motor(std::string node_name, uint8_t joint1_CanId, uint8_t joint2_CanId, std::string pub_topic, std::string sub_topic) 
	: rclcpp::Node(node_name), 
	joint1_CanId(joint1_CanId), 
	joint2_CanId(joint2_CanId)
{ // RobStrite_Motor构造类初始化函数
    Master_CAN_ID = 0x1F; // 0x1F\0x00
    Motor_Set_All.set_motor_mode = move_control_mode;

	speed_filters[JOINT1_CAN_ID] = KalmanFilter();
	speed_filters[JOINT2_CAN_ID] = KalmanFilter();
	torque_filters[JOINT1_CAN_ID] = KalmanFilter();
	torque_filters[JOINT2_CAN_ID] = KalmanFilter();


	auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
	can_msg_pub_ = this->create_publisher<can_msgs::msg::Frame>(pub_topic, qos);
    robstrite_motor_frame = can_msgs::msg::Frame(rosidl_runtime_cpp::MessageInitialization::ZERO);
	
	can_msgs_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        sub_topic, qos, bind(&RobStrite_Motor::Obtain_Motor_Report, this, std::placeholders::_1));
	joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", qos, bind(&RobStrite_Motor::joint_states_callback, this, std::placeholders::_1));
	joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
		"joy", qos, bind(&RobStrite_Motor::joy_callback, this, std::placeholders::_1));

	/*timer_ = this->create_wall_timer(
		std::chrono::milliseconds(50),  // 200ms = 5Hz
		//std::bind(&RobStrite_Motor::Obtain_Motor_Report, this)
		std::bind(&RobStrite_Motor::trajectory_tracking, this)
	);*/
	/*data_collect_timer_ = this->create_wall_timer(
		std::chrono::milliseconds(10),
		std::bind(&RobStrite_Motor::collect_data, this)
	);*/
	
	control_timer_ = this->create_wall_timer(
		std::chrono::milliseconds(50),
		std::bind(&RobStrite_Motor::trajectory_tracking, this)
	);
}

RobStrite_Motor::RobStrite_Motor(std::string node_name, float (*Offset_MotoFunc)(float Motor_Tar), uint8_t joint1_CanId, uint8_t joint2_CanId, std::string pub_topic, std::string sub_topic)
	: rclcpp::Node(node_name), 
	Motor_Offset_MotoFunc(Offset_MotoFunc), 
	joint1_CanId(joint1_CanId), 
	joint2_CanId(joint2_CanId)
{ // RobStrite_Motor构造类加载不同参数的初始化函数
    Master_CAN_ID = 0x1F;  // 0x1F\0x00
    Motor_Set_All.set_motor_mode = move_control_mode;
    Motor_Offset_MotoFunc = Offset_MotoFunc;

	auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
	can_msg_pub_ = this->create_publisher<can_msgs::msg::Frame>(pub_topic, qos);
    robstrite_motor_frame = can_msgs::msg::Frame(rosidl_runtime_cpp::MessageInitialization::ZERO);
	
	can_msgs_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        sub_topic, qos, bind(&RobStrite_Motor::Obtain_Motor_Report, this, std::placeholders::_1));
	joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
		"joint_states", qos, bind(&RobStrite_Motor::joint_states_callback, this, std::placeholders::_1));
	joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
		"joy", qos, bind(&RobStrite_Motor::joy_callback, this, std::placeholders::_1));	

	/*timer_ = this->create_wall_timer(
		std::chrono::milliseconds(10), 
		std::bind(&RobStrite_Motor::trajectory_tracking, this)
	);*/

	/*data_collect_timer_ = this->create_wall_timer(
		std::chrono::milliseconds(1),
		std::bind(&RobStrite_Motor::collect_data, this)
	);*/
	
	control_timer_ = this->create_wall_timer(
		std::chrono::milliseconds(50),
		std::bind(&RobStrite_Motor::trajectory_tracking, this)
	);
}

void RobStrite_Motor::joint_states_callback(sensor_msgs::msg::JointState::SharedPtr msg)
{ // 键盘控制
	//RobStrite_Motor_Pos_control( msg->velocity[0], msg->position[0], JOINT1_CAN_ID);
	//RobStrite_Motor_Pos_control( msg->velocity[1], msg->position[1], JOINT2_CAN_ID);
	RobStrite_Motor_move_control(msg->effort[0], msg->position[0], msg->velocity[0], 0, 1, JOINT1_CAN_ID);
	RobStrite_Motor_move_control(msg->effort[1], msg->position[1], msg->velocity[1], 0, 1, JOINT2_CAN_ID);
}

void RobStrite_Motor::joy_callback(sensor_msgs::msg::Joy::SharedPtr joy_msgs)
{ // 手柄遥控控制
	float joint1_ = -(joy_msgs->axes[6]);
	float joint2_ = -(joy_msgs->axes[7]);
	joint_param_select += joy_msgs->buttons[10];
	uint8_t joy_left_1 = joy_msgs->buttons[6];
	int joy_button_A = joy_msgs->buttons[0];
	int joy_button_B = joy_msgs->buttons[1];
	bool joy_button_X = joy_msgs->buttons[3];

	switch(joint_param_select){
		case 0:
			joint_velocity_[joy_left_1] += 0.1*joy_button_A - 0.1*joy_button_B;
			RCLCPP_INFO(this->get_logger(), "joint_velocity_[%d]: %lf", joy_left_1, joint_velocity_[joy_left_1]);
			break;
		case 1:
			joint_effort_[joy_left_1] += 0.1*joy_button_A - 0.1*joy_button_B;
			RCLCPP_INFO(this->get_logger(), "joint_effort_[%d]: %lf", joy_left_1, joint_effort_[joy_left_1]);
			break;
		case 2:
			joint_positions_[joy_left_1] += 0.1*joy_button_A - 0.1*joy_button_B;
			RCLCPP_INFO(this->get_logger(), "joint_positions_[%d]: %lf", joy_left_1, joint_positions_[joy_left_1]);
			break;
		case 3:
			joint_param_select = 0;
			break;
		default:
			joint_velocity_[joy_left_1] = 0;
	}
	if(joy_button_X==1){
		joint_velocity_ = {0.0f, 0.0f};
		joint_positions_ = {0.0f, 0.0f};
		joint_effort_ = {0.0f, 0.0f};
	}

	//RobStrite_Motor_Pos_control(joint_velocity_[0]*joint1_, joint_positions_[0]*joint1_, JOINT1_CAN_ID);
	//RobStrite_Motor_Pos_control(joint_velocity_[1]*joint2_, joint_positions_[1]*joint2_, JOINT2_CAN_ID);
	RobStrite_Motor_move_control(joint_effort_[0]*joint1_, joint_positions_[0]*joint1_, joint_velocity_[0]*joint1_, 0, 1, JOINT1_CAN_ID);
	RobStrite_Motor_move_control(joint_effort_[1]*joint2_, joint_positions_[1]*joint2_, joint_velocity_[1]*joint2_, 0, 1, JOINT2_CAN_ID);
}
// 定义碰撞检测的函数
bool RobStrite_Motor::check_collision_up()
{
    // 检测到上方碰撞的条件，具体实现根据硬件传感器进行替换
	if(Torque_joint2 < -T2_set_small)
		return true;
	else
    	return false; 
}

bool RobStrite_Motor::check_collision_left()
{
    // 检测到左方碰撞的条件，具体实现根据硬件传感器进行替换
    if(Torque_joint1 < -T1_set_middle)
		return true;
	else
    	return false; 
}

bool RobStrite_Motor::check_collision_down()
{
    // 检测到下方碰撞的条件，具体实现根据硬件传感器进行替换
    if(Torque_joint2 > T2_set_middle)
		return true;
	else
    	return false; 
}

bool RobStrite_Motor::check_collision_right()
{
    // 检测到右方碰撞的条件，具体实现根据硬件传感器进行替换
    if(Torque_joint1 > T1_set_middle)
		return true;
	else
    	return false; 
}

bool RobStrite_Motor::check_collision_rightup()
{
    // 检测到上方碰撞的条件，具体实现根据硬件传感器进行替换
	if(Torque_joint2 < -T2_set_max)
		return true;
	else
    	return false; 
}

// 控制机器人向上移动
void RobStrite_Motor::move_up()
{
	RobStrite_Motor_move_control(-0.0, 0.0, -0.00, 0.0, 1.0, JOINT1_CAN_ID);
	RobStrite_Motor_move_control(-0.0, 0.0, -1.50, 0.0, 1.0, JOINT2_CAN_ID);
	
    RCLCPP_INFO(this->get_logger(), "............Moving up............");
}

// 控制机器人向左移动
void RobStrite_Motor::move_left()
{
    // 执行向左移动的控制逻辑
	RobStrite_Motor_move_control(-0.00, 0.0, -1.30, 0.0, 0.6, JOINT1_CAN_ID);
	RobStrite_Motor_move_control(-0.00, 0.0, -0.30, 0.0, 1.0, JOINT2_CAN_ID);
    RCLCPP_INFO(this->get_logger(), "............Moving left............");
}

// 控制机器人向下移动
void RobStrite_Motor::move_down()
{
    // 执行向下移动的控制逻辑
	//RobStrite_Motor_move_control( 0.0, 0.0, -0.10, 0.0, 1.0, JOINT1_CAN_ID);
	//RobStrite_Motor_move_control( 0.0, 0.0,  0.30, 0.0, 1.0, JOINT2_CAN_ID);
	//判断是否因为关节2被关节1耦合作用产生力矩过大了，则关节1可以松一点力
	if(Torque_joint2 > T2_set_small){
		RobStrite_Motor_move_control( 0.0, 0.0,  0.10, 0.0, 1.0, JOINT1_CAN_ID);
		RobStrite_Motor_move_control( 0.0, 0.0,  1.20, 0.0, 1.0, JOINT2_CAN_ID);
	}
	else{
		RobStrite_Motor_move_control( 0.0, 0.0, -0.30, 0.0, 1.0, JOINT1_CAN_ID);
		RobStrite_Motor_move_control( 0.0, 0.0,  1.20, 0.0, 1.0, JOINT2_CAN_ID);
	}
    RCLCPP_INFO(this->get_logger(), "............Moving down............");
}

// 控制机器人向右移动
void RobStrite_Motor::move_right()
{
    // 执行向右移动的控制逻辑
	RobStrite_Motor_move_control( 0.0, 0.0,  1.30, 0.0, 1.0, JOINT1_CAN_ID);
	RobStrite_Motor_move_control( 0.0, 0.0,  0.00, 0.0, 0.6, JOINT2_CAN_ID);
    RCLCPP_INFO(this->get_logger(), "............Moving right............");
}

// 控制机器人向右上移动
void RobStrite_Motor::move_rightup()
{
    // 执行向右移动的控制逻辑
	//判断关节2因为关节1的耦合作用而被卡住，关节1可松一点
	/*if(Torque_joint2 > -T2_set_middle){
		RobStrite_Motor_move_control(-0.0, 0.0, -0.00, 0.0, 1.0, JOINT1_CAN_ID);
		RobStrite_Motor_move_control(-0.0, 0.0, -1.00, 0.0, 1.0, JOINT2_CAN_ID);
	}
	else{
		RobStrite_Motor_move_control( 0.0, 0.0,  0.50, 0.0, 1.0, JOINT1_CAN_ID);
		RobStrite_Motor_move_control(-0.0, 0.0, -1.30, 0.0, 1.0, JOINT2_CAN_ID);
	}*/

	RobStrite_Motor_move_control( 0.0, 0.0,  0.30, 0.0, 1.0, JOINT1_CAN_ID);
	RobStrite_Motor_move_control(-0.0, 0.0, -1.30, 0.0, 1.0, JOINT2_CAN_ID);
	RCLCPP_INFO(this->get_logger(), "............Moving rightup............");
}

void RobStrite_Motor::trajectory_tracking()
{ //轨迹跟踪
	/*if(Torque_joint2 > -0.8)
	RobStrite_Motor_move_control(-0.00, 0.0, -0.00, 0.0, 1.0, JOINT1_CAN_ID);
	RobStrite_Motor_move_control(-0.00, 0.0, -1.50, 0.0, 1.0, JOINT2_CAN_ID);
	//关节电机1(-0.1, 0.0, -0.1, 0.0, 0.6, JOINT1_CAN_ID)可以慢转
	//关节电机2(-0.2, 0.0, -0.1, 0.0, 0.6, JOINT1_CAN_ID)可以慢慢上抬

	if(Torque_joint2 < -0.8)
	{
		RobStrite_Motor_move_control(-0.00, 0.0, -0.00, 0.0, 1.0, JOINT1_CAN_ID);
		RobStrite_Motor_move_control(-0.00, 0.0, -0.00, 0.0, 1.0, JOINT2_CAN_ID);
	}*/

	//RobStrite_Motor_move_control(-0.00, 0.0, -0.20, 0.0, 1.0, JOINT1_CAN_ID);
	//RobStrite_Motor_move_control(-0.00, 0.0, -0.50, 0.0, 1.0, JOINT2_CAN_ID);

	switch (current_state_) {
        case MoveState::UP:
            if (check_collision_up()) {
                current_state_ = MoveState::LEFT;
                move_left(); // 碰撞到上边，开始向左移动
            } else {
                move_up(); // 向上继续移动
            }
            break;

        case MoveState::LEFT:
            if (check_collision_left()) {
                current_state_ = MoveState::DOWN;
                move_down(); // 碰撞到左边，开始向下移动
            } else {
                move_left(); // 向左继续移动
            }
            break;

        case MoveState::DOWN:
            if (check_collision_down()) {
                current_state_ = MoveState::RIGHT;
                move_right(); // 碰撞到下边，开始向右移动
            } else {
                move_down(); // 向下继续移动
            }
            break;

        case MoveState::RIGHT:
            if (check_collision_right()) {
                current_state_ = MoveState::RIGHTUP;
                move_up(); // 碰撞到右边，开始向上移动
            } else {
                move_right(); // 向右继续移动
            }
            break;

		case MoveState::RIGHTUP:
            if (check_collision_rightup()) {
                current_state_ = MoveState::LEFT;
                move_left(); // 碰撞到右边，开始向上移动
            } else {
                move_rightup(); // 向右继续移动
            }
            break;

        case MoveState::FINISHED:
            RCLCPP_INFO(this->get_logger(), "Finished moving through all directions.");
            break;
    }
}

 // 10ms 数据采集
 void RobStrite_Motor::collect_data() 
 {
	if (torque_map.count(JOINT1_CAN_ID) && torque_map.count(JOINT2_CAN_ID)) {
		float torque1 = torque_map[JOINT1_CAN_ID];
		float torque2 = torque_map[JOINT2_CAN_ID];

		std::lock_guard<std::mutex> lock(data_mutex_);
		torque_buffer_joint1_.push_back(torque1);
		torque_buffer_joint2_.push_back(torque2);

		if (torque_buffer_joint1_.size() > 10) torque_buffer_joint1_.pop_front();
		if (torque_buffer_joint2_.size() > 10) torque_buffer_joint2_.pop_front();
	}
}

float RobStrite_Motor::filter_torque(const std::vector<float>& data) {
    if (data.size() < 10) return 0.0f;

    std::vector<float> sorted_data = data;
    std::sort(sorted_data.begin(), sorted_data.end());

    float sum = 0.0f;
    for (size_t i = 2; i < sorted_data.size() - 2; ++i) {
        sum += sorted_data[i];
    }

    return sum / (sorted_data.size() - 4);
}

void RobStrite_Motor::Obtain_Motor_Report(can_msgs::msg::Frame::SharedPtr msg)
{ // 获取电机上报数据
	RobStrite_Motor_Analysis(joint1_CanId, msg);
	RobStrite_Motor_Analysis(joint2_CanId, msg);
}

void RobStrite_Motor::RobStrite_Motor_Analysis(uint8_t CAN_ID, can_msgs::msg::Frame::SharedPtr msg)
{ // 电机参数解析
	ID_ExtId = msg->id;
	if (uint8_t((ID_ExtId&0xFF00)>>8) == CAN_ID && msg->is_extended==true){	
		for(size_t i=0; i<msg->data.size(); i++){
			CANDataFrame[i] = msg->data[i];
		}
		//count_num++;
		if (int((ID_ExtId&0x3F000000)>>24) == 2) // 通信类型2：电机反馈数据
		{
			Pos_Info.Angle =  uint16_to_float(CANDataFrame[0]<<8|CANDataFrame[1],P_MIN,P_MAX,16);
			//Pos_Info.Speed =  uint16_to_float(CANDataFrame[2]<<8|CANDataFrame[3],V_MIN,V_MAX,16);			
			//Pos_Info.Torque = uint16_to_float(CANDataFrame[4]<<8|CANDataFrame[5],T_MIN,T_MAX,16);
			float raw_speed = uint16_to_float(CANDataFrame[2] << 8 | CANDataFrame[3], V_MIN, V_MAX, 16);
            float raw_torque = uint16_to_float(CANDataFrame[4] << 8 | CANDataFrame[5], T_MIN, T_MAX, 16);

            Pos_Info.Speed = speed_filters[CAN_ID].update(raw_speed);     // 卡尔曼滤波后
            Pos_Info.Torque = torque_filters[CAN_ID].update(raw_torque); // 卡尔曼滤波后
			if (CAN_ID == JOINT1_CAN_ID || CAN_ID == JOINT2_CAN_ID) {
				torque_map[CAN_ID] = Pos_Info.Torque;
				speed_map[CAN_ID]  = Pos_Info.Speed;
				angle_map[CAN_ID]  = Pos_Info.Angle;
			}
					
			Pos_Info.Temp = (CANDataFrame[6]<<8|CANDataFrame[7])*0.1;
			error_code = uint8_t((ID_ExtId&0x3F0000)>>16);
			Pos_Info.pattern = uint8_t((ID_ExtId&0xC00000)>>22);
			RCLCPP_INFO(this->get_logger(), "CAN_ID: %d, Pos_Info.Angle: %f", CAN_ID, Pos_Info.Angle);
			RCLCPP_INFO(this->get_logger(), "CAN_ID: %d, Pos_Info.Speed: %f", CAN_ID, Pos_Info.Speed);
			RCLCPP_INFO(this->get_logger(), "CAN_ID: %d, Pos_Info.Torque init: %f", CAN_ID, raw_torque);
			RCLCPP_INFO(this->get_logger(), "CAN_ID: %d, Pos_Info.Speed init: %f", CAN_ID, raw_speed);
			RCLCPP_INFO(this->get_logger(), "CAN_ID: %d, Pos_Info.Torque: %f", CAN_ID, Pos_Info.Torque);
			RCLCPP_INFO(this->get_logger(), "CAN_ID: %d, Pos_Info.Temp: %f", CAN_ID, Pos_Info.Temp);
			RCLCPP_INFO(this->get_logger(), "CAN_ID: %d, error_code: %d", CAN_ID, error_code);
			RCLCPP_INFO(this->get_logger(), "CAN_ID: %d, Pos_Info.pattern: %d", CAN_ID, Pos_Info.pattern);

			if (torque_map.count(JOINT1_CAN_ID) && torque_map.count(JOINT2_CAN_ID)) {
				Torque_joint1 = torque_map[JOINT1_CAN_ID];
				Torque_joint2 = torque_map[JOINT2_CAN_ID];
				//RCLCPP_INFO(this->get_logger(), "Motor 0x7e torque: %f", Torque_joint1);
				//RCLCPP_INFO(this->get_logger(), "Motor 0x7f torque: %f", Torque_joint2);
				RCLCPP_INFO(this->get_logger(), "Filtered torque J1: %.6f, J2: %.6f", Torque_joint1, Torque_joint2);
			}
			if (speed_map.count(JOINT1_CAN_ID) && speed_map.count(JOINT2_CAN_ID)) {
				Speed_joint1 = speed_map[JOINT1_CAN_ID];
				Speed_joint2 = speed_map[JOINT2_CAN_ID];
				//RCLCPP_INFO(this->get_logger(), "Motor 0x7e torque: %f", Torque_joint1);
				//RCLCPP_INFO(this->get_logger(), "Motor 0x7f torque: %f", Torque_joint2);
				RCLCPP_INFO(this->get_logger(), "Filtered speed J1: %.6f, J2: %.6f", Speed_joint1, Speed_joint2);
			}
			if (angle_map.count(JOINT1_CAN_ID) && angle_map.count(JOINT2_CAN_ID)) {
				Angle_joint1 = angle_map[JOINT1_CAN_ID];
				Angle_joint2 = angle_map[JOINT2_CAN_ID];
				//RCLCPP_INFO(this->get_logger(), "Motor 0x7e torque: %f", Torque_joint1);
				//RCLCPP_INFO(this->get_logger(), "Motor 0x7f torque: %f", Torque_joint2);
				RCLCPP_INFO(this->get_logger(), "Filtered angle J1: %.6f, J2: %.6f", Angle_joint1, Angle_joint2);
			}

			// 存储扭矩数据
			store_torque_data(Torque_joint1, Torque_joint2, Angle_joint1, Angle_joint2, Speed_joint1, Speed_joint2);
		}
		else if (int((ID_ExtId&0x3F000000)>>24) == 17) // 通信类型17：单个参数读取
		{
			for (int index_num = 0; index_num <= 13; index_num++)
			{
				if ((CANDataFrame[1]<<8|CANDataFrame[0]) == Index_List[index_num])
					switch(index_num)
					{
						case 0:
							drw.run_mode.data = uint8_t(CANDataFrame[4]);
							break;
						case 1:
							drw.iq_ref.data = Byte_to_float(CANDataFrame);
							break;
						case 2:
							drw.spd_ref.data = Byte_to_float(CANDataFrame);
							break;
						case 3:
							drw.imit_torque.data = Byte_to_float(CANDataFrame);
							break;
						case 4:
							drw.cur_kp.data = Byte_to_float(CANDataFrame);
							break;
						case 5:
							drw.cur_ki.data = Byte_to_float(CANDataFrame);
							break;
						case 6:
							drw.cur_filt_gain.data = Byte_to_float(CANDataFrame);
							break;
						case 7:
							drw.loc_ref.data = Byte_to_float(CANDataFrame);
							break;
						case 8:
							drw.limit_spd.data = Byte_to_float(CANDataFrame);
							break;
						case 9:
							drw.limit_cur.data = Byte_to_float(CANDataFrame);
							break;	
						case 10:
							drw.mechPos.data = Byte_to_float(CANDataFrame);
							break;	
						case 11:
							drw.iqf.data = Byte_to_float(CANDataFrame);
							break;	
						case 12:
							drw.mechVel.data =Byte_to_float(CANDataFrame);
							break;	
						case 13:
							drw.VBUS.data = Byte_to_float(CANDataFrame);
							break;	
					}	
			}
		}
		else if ((uint8_t)((ID_ExtId & 0xFF)) == 0xFE)
		{
			CAN_ID = uint8_t((ID_ExtId & 0xFF00)>>8);	
		}	
	}
}

void RobStrite_Motor::store_torque_data(float torque_joint1, float torque_joint2, 
										float angle_joint1, float angle_joint2, 
										float speed_joint1, float speed_joint2)
{
    // 保存电机扭矩数据并限制历史数据的数量
    torque_joint1_history.push_back(torque_joint1);
    torque_joint2_history.push_back(torque_joint2);

	// 保存电机角度数据并限制历史数据的数量
    angle_joint1_history.push_back(angle_joint1);
    angle_joint2_history.push_back(angle_joint2);

	// 保存电机速度数据并限制历史数据的数量
    speed_joint1_history.push_back(speed_joint1);
    speed_joint2_history.push_back(speed_joint2);

    // 超过最大历史数据长度时删除最早的数据
    if (torque_joint1_history.size() > max_history_size) {
        torque_joint1_history.pop_front();
    }
    if (torque_joint2_history.size() > max_history_size) {
        torque_joint2_history.pop_front();
    }
	// 超过最大历史数据长度时删除最早的数据
    if (angle_joint1_history.size() > max_history_size) {
        angle_joint1_history.pop_front();
    }
    if (angle_joint2_history.size() > max_history_size) {
        angle_joint2_history.pop_front();
    }
	// 超过最大历史数据长度时删除最早的数据
    if (speed_joint1_history.size() > max_history_size) {
        speed_joint1_history.pop_front();
    }
    if (speed_joint2_history.size() > max_history_size) {
        speed_joint2_history.pop_front();
    }

	// 将数据保存到 CSV 文件中
    std::ofstream file("joint_data.csv", std::ios::app); // 以追加模式打开文件
    if (file.is_open()) {
        file << torque_joint1 << "," 
			 << torque_joint2 << "," 
			 << angle_joint1  << "," 
			 << angle_joint2  << "," 
			 << speed_joint1  << "," 
			 << speed_joint2  << std::endl; // 保存每次的关节数据
        file.close();
    }
    else {
        RCLCPP_ERROR(this->get_logger(), "Unable to open file to save joint data.");
    }
}

void RobStrite_Motor::Enable_Motor()
{ // 使能电机
	robstrite_motor_frame.header.frame_id = "can0_robstride";
	robstrite_motor_frame.header.stamp = this->now();
    robstrite_motor_frame.is_extended = true;
    robstrite_motor_frame.is_rtr = false;
    robstrite_motor_frame.is_error = false;
    robstrite_motor_frame.dlc = 8;
	// joint1_CanId
    robstrite_motor_frame.id = Communication_Type_MotorEnable<<24|Master_CAN_ID<<8|joint1_CanId;
    for (size_t i = 0; i < 8; i++){ // // CAN数据帧为0，表示使能
        robstrite_motor_frame.data[i] = 0x00;
    }
    can_msg_pub_->publish(std::move(robstrite_motor_frame));
	// joint2_CanId
	robstrite_motor_frame.id = Communication_Type_MotorEnable<<24|Master_CAN_ID<<8|joint2_CanId;
	can_msg_pub_->publish(std::move(robstrite_motor_frame));
}

void RobStrite_Motor::Disenable_Motor(uint8_t clear_error)
{ // 取消使能电机
	robstrite_motor_frame.header.frame_id = "can0_robstride";
	robstrite_motor_frame.header.stamp = this->now();
    robstrite_motor_frame.is_extended = true;
    robstrite_motor_frame.is_rtr = false;
    robstrite_motor_frame.is_error = false;
    robstrite_motor_frame.dlc = 8;
	// joint1_CanId
    robstrite_motor_frame.id = Communication_Type_MotorStop<<24|Master_CAN_ID<<8|joint1_CanId;
    robstrite_motor_frame.data[0] = clear_error;
    for (size_t i = 1; i < 8; i++){
        robstrite_motor_frame.data[i] = 0x00;
    }
    can_msg_pub_->publish(std::move(robstrite_motor_frame));
	// joint2_CanId
	robstrite_motor_frame.id = Communication_Type_MotorStop<<24|Master_CAN_ID<<8|joint2_CanId;
	can_msg_pub_->publish(std::move(robstrite_motor_frame));
}

void RobStrite_Motor::Set_RobStrite_Motor_parameter(uint16_t Index, float Value, char Value_mode, uint8_t CAN_ID)
{ // 设置电机参数
	robstrite_motor_frame.header.frame_id = "can0_robstride";
	robstrite_motor_frame.header.stamp = this->now();
    robstrite_motor_frame.is_extended = true;
    robstrite_motor_frame.is_rtr = false;
    robstrite_motor_frame.is_error = false;
    robstrite_motor_frame.dlc = 8;
    robstrite_motor_frame.id = Communication_Type_SetSingleParameter<<24|Master_CAN_ID<<8|CAN_ID;
    robstrite_motor_frame.data[0] = Index;
    robstrite_motor_frame.data[1] = Index>>8;
    robstrite_motor_frame.data[2] = 0x00;
    robstrite_motor_frame.data[3] = 0x00;
    
	if (Value_mode == 'p')
	{
		memcpy(&robstrite_motor_frame.data[4],&Value,4);
	}
	else if (Value_mode == 'j')
	{
		Motor_Set_All.set_motor_mode = int(Value);
		robstrite_motor_frame.data[4] = (uint8_t)Value;
		robstrite_motor_frame.data[5] = 0x00;	
		robstrite_motor_frame.data[6] = 0x00;	
		robstrite_motor_frame.data[7] = 0x00;	
	}
    can_msg_pub_->publish(std::move(robstrite_motor_frame));
}

void RobStrite_Motor::Get_RobStrite_Motor_parameter(uint16_t Index, uint8_t CAN_ID)
{ // 获取电机参数
	robstrite_motor_frame.header.frame_id = "can0_robstride";
	robstrite_motor_frame.header.stamp = this->now();
    robstrite_motor_frame.is_extended = true;
    robstrite_motor_frame.is_rtr = false;
    robstrite_motor_frame.is_error = false;
    robstrite_motor_frame.dlc = 8;
    robstrite_motor_frame.id = Communication_Type_GetSingleParameter<<24|Master_CAN_ID<<8|CAN_ID;
    robstrite_motor_frame.data[0] = Index;
    robstrite_motor_frame.data[1] = Index>>8;
    for (size_t i = 2; i < 8; i++){
        robstrite_motor_frame.data[i] = 0x00;
    }
	can_msg_pub_->publish(std::move(robstrite_motor_frame));
}

/**********************************CONTROL MODE****************************/
void RobStrite_Motor::RobStrite_Motor_move_control(float Torque, float Angle, float Speed, float Kp, float Kd, uint8_t CAN_ID)
{ // 电机运动控制模式
	Motor_Set_All.set_Torque = Torque;
	Motor_Set_All.set_angle = Angle;	
	Motor_Set_All.set_speed = Speed;
	Motor_Set_All.set_Kp = Kp;
	Motor_Set_All.set_Kd = Kd;
	if (drw.run_mode.data != 0 && Pos_Info.pattern == 2)
	{
		Set_RobStrite_Motor_parameter(0X7005, move_control_mode, Set_mode, CAN_ID); //设置电机模式
		Get_RobStrite_Motor_parameter(0x7005, CAN_ID); // 获取电机参数
		Motor_Set_All.set_motor_mode = move_control_mode;
	}
	robstrite_motor_frame.header.frame_id = "can0_robstride";
	robstrite_motor_frame.header.stamp = this->now();
    robstrite_motor_frame.is_extended = true;
    robstrite_motor_frame.is_rtr = false;
    robstrite_motor_frame.is_error = false;
    robstrite_motor_frame.dlc = 8;
	robstrite_motor_frame.id = Communication_Type_MotionControl<<24|float_to_uint(Motor_Set_All.set_Torque,T_MIN,T_MAX,16)<<8|CAN_ID;
	robstrite_motor_frame.data[0] = float_to_uint(Motor_Set_All.set_angle, P_MIN,P_MAX, 16)>>8; 
	robstrite_motor_frame.data[1] = float_to_uint(Motor_Set_All.set_angle, P_MIN,P_MAX, 16); 
	robstrite_motor_frame.data[2] = float_to_uint(Motor_Set_All.set_speed, V_MIN,V_MAX, 16)>>8; 
	robstrite_motor_frame.data[3] = float_to_uint(Motor_Set_All.set_speed, V_MIN,V_MAX, 16); 
	robstrite_motor_frame.data[4] = float_to_uint(Motor_Set_All.set_Kp,KP_MIN, KP_MAX, 16)>>8; 
	robstrite_motor_frame.data[5] = float_to_uint(Motor_Set_All.set_Kp,KP_MIN, KP_MAX, 16); 
	robstrite_motor_frame.data[6] = float_to_uint(Motor_Set_All.set_Kd,KD_MIN, KD_MAX, 16)>>8; 
	robstrite_motor_frame.data[7] = float_to_uint(Motor_Set_All.set_Kd,KD_MIN, KD_MAX, 16);
    can_msg_pub_->publish(std::move(robstrite_motor_frame));
}

/**********************************POSITION MODE****************************/
void RobStrite_Motor::RobStrite_Motor_Pos_control(float Speed, float Angle, uint8_t CAN_ID)
{ // 电机位置控制模式
	Motor_Set_All.set_speed = Speed;
	Motor_Set_All.set_angle = Angle;
	if (drw.run_mode.data != 1 && Pos_Info.pattern == 2)
	{
		Set_RobStrite_Motor_parameter(0X7005, Pos_control_mode, Set_mode, CAN_ID);		//设置电机模式
		Get_RobStrite_Motor_parameter(0x7005, CAN_ID);
		Motor_Set_All.set_motor_mode = Pos_control_mode;
	}
	Set_RobStrite_Motor_parameter(0X7017, Motor_Set_All.set_speed, Set_parameter, CAN_ID);
	Set_RobStrite_Motor_parameter(0X7016, Motor_Set_All.set_angle, Set_parameter, CAN_ID);
}

void RobStrite_Motor::RobStrite_Motor_Set_Zero_control(uint8_t CAN_ID)
{ // 设置0位置控制
	Set_RobStrite_Motor_parameter(0X7005, Set_Zero_mode, Set_mode, CAN_ID);					//设置电机模式
}

void RobStrite_Motor::Set_CAN_ID(uint8_t Set_CAN_ID, uint8_t CAN_ID)
{// 设置电机CAN ID，立即生效
	Disenable_Motor(0);
	robstrite_motor_frame.header.frame_id = "can0_robstride";
	robstrite_motor_frame.header.stamp = this->now();
    robstrite_motor_frame.is_extended = true;
    robstrite_motor_frame.is_rtr = false;
    robstrite_motor_frame.is_error = false;
    robstrite_motor_frame.dlc = 8;
    robstrite_motor_frame.id = Communication_Type_Can_ID<<24|Set_CAN_ID<<16|Master_CAN_ID<<8|CAN_ID;
    for (size_t i = 0; i < 8; i++){
		robstrite_motor_frame.data[i] = 0x00;
	}
	can_msg_pub_->publish(std::move(robstrite_motor_frame));
}

void RobStrite_Motor::RobStrite_Motor_Set_Bitrate(uint8_t index, uint8_t CAN_ID)
{ // 设置电机的波特率
	Disenable_Motor(0);
	robstrite_motor_frame.header.frame_id = "can0_robstride";
	robstrite_motor_frame.header.stamp = this->now();
    robstrite_motor_frame.is_extended = true;
    robstrite_motor_frame.is_rtr = false;
    robstrite_motor_frame.is_error = false;
    robstrite_motor_frame.dlc = 8;
	robstrite_motor_frame.id = Communication_Type_Bitrate<<24|Master_CAN_ID<<8|CAN_ID;
	robstrite_motor_frame.data[0] = 0x01;
    robstrite_motor_frame.data[1] = 0x02;
    robstrite_motor_frame.data[2] = 0x03;
    robstrite_motor_frame.data[3] = 0x04;
    robstrite_motor_frame.data[4] = 0x05;
    robstrite_motor_frame.data[5] = 0x06;
    robstrite_motor_frame.data[6] = index;
    robstrite_motor_frame.data[7] = 0x00;
	can_msg_pub_->publish(std::move(robstrite_motor_frame));
}

void RobStrite_Motor::Set_ZeroPos(uint8_t CAN_ID)
{ // 设置电机机械零位，会把当前电机位置设为机械零位（掉电丢失）
	Disenable_Motor(0);
	robstrite_motor_frame.header.frame_id = "can0_robstride";
	robstrite_motor_frame.header.stamp = this->now();
    robstrite_motor_frame.is_extended = true;
    robstrite_motor_frame.is_rtr = false;
    robstrite_motor_frame.is_error = false;
    robstrite_motor_frame.dlc = 8;
    robstrite_motor_frame.id = Communication_Type_SetPosZero<<24|Master_CAN_ID<<8|CAN_ID;
    robstrite_motor_frame.data[0] = 0x01;
    robstrite_motor_frame.data[1] = 0x00;
    robstrite_motor_frame.data[2] = 0x00;
    robstrite_motor_frame.data[3] = 0x00;
    robstrite_motor_frame.data[4] = 0x00;
    robstrite_motor_frame.data[5] = 0x00;
    robstrite_motor_frame.data[6] = 0x00;
    robstrite_motor_frame.data[7] = 0x00;
	can_msg_pub_->publish(std::move(robstrite_motor_frame));
	Enable_Motor();
}

data_read_write::data_read_write(const uint16_t *index_list)
{ // 读写参数index初始化
	run_mode.index = index_list[0];
	iq_ref.index = index_list[1];
	spd_ref.index = index_list[2];
	imit_torque.index = index_list[3];
	cur_kp.index = index_list[4];
	cur_ki.index = index_list[5];
	cur_filt_gain.index = index_list[6];
	loc_ref.index = index_list[7];
	limit_spd.index = index_list[8];
	limit_cur.index = index_list[9];
	mechPos.index = index_list[10];
	iqf.index = index_list[11];
	mechVel.index = index_list[12];
	VBUS.index = index_list[13];	
	rotation.index = index_list[14];
}