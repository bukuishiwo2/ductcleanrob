#include "motor_driver/M1502E/wheelmotor.h"

/*******************************Mathmatic Function************************************/
float uint16_to_float_speed(const uint16_t x, int scale){
  return static_cast<int16_t>(x) / scale;
}
float uint16_to_float_position(const uint16_t x, float x_min, float x_max, uint16_t max_size){
    return static_cast<int16_t>(x) * (x_max - x_min) / max_size;
}
float uint16_to_float_cur(const uint16_t x, float x_max, uint16_t max_size){
    return static_cast<int16_t>(x) * x_max / max_size;
}

/*******************************Wheel Motor Function************************************/
/**
  *	@name	Wheel_Motor
  * @brief  This function is used to initialization Wheel_Motor Class
  *             and set can id
  * @param  name node_name joint_left_CanId joint_right_CanId pub_topic sub_topic
  * @retval None
*/
Wheel_Motor::Wheel_Motor(std::string node_name, uint8_t joint_left_CanId, uint8_t joint_right_CanId, std::string pub_topic, std::string sub_topic) 
	: rclcpp::Node(node_name), joint_left_CanId(joint_left_CanId), joint_right_CanId(joint_right_CanId)
{ // Wheel_Motor构造类初始化函数
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    
    wheel_motor_frame = can_msgs::msg::Frame(rosidl_runtime_cpp::MessageInitialization::ZERO);
    can_msg_pub_ = this->create_publisher<can_msgs::msg::Frame>(pub_topic, qos);

    wheel_joint_states_ = sensor_msgs::msg::JointState(rosidl_runtime_cpp::MessageInitialization::ZERO);
    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("wheel_joint_states", qos);
    
    can_msgs_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        sub_topic, qos, bind(&Wheel_Motor::Obtain_Motor_Report, this, std::placeholders::_1));
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", qos, bind(&Wheel_Motor::cmd_vel_callback, this, std::placeholders::_1));
    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
        "joy", qos, bind(&Wheel_Motor::joy_callback, this, std::placeholders::_1));
    
    last_position[0] = joint_positions_[0];
    last_position[1] = joint_positions_[1];
    RCLCPP_INFO(this->get_logger(), "Succeeded to create wheel joint state publisher");
}

/**
  *	@name	Obtain_Motor_Report
  * @brief  This function is used to Obtain the feedback
				information actively reported by the motor 
  * @param  msg
  * @retval None
  */
void Wheel_Motor::Obtain_Motor_Report(can_msgs::msg::Frame::SharedPtr msg)
{
    if(msg->is_extended==false){
        for(size_t i=0; i<msg->data.size(); i++){
            CAN_RxDataFrame[i] = msg->data[i];
        }
        if (msg->id - Communication_Type_Feedback_Nor == joint_left_CanId){
            joint_names_[0]="wheel_joint" + std::to_string(joint_left_CanId);
            joint_positions_[0]=uint16_to_float_position((CAN_RxDataFrame[4]<<8)+CAN_RxDataFrame[5], P_MIN, P_MAX, SCALE_INT16_MAX); // 角度
            joint_velocity_[0]=uint16_to_float_speed((CAN_RxDataFrame[0]<<8)+CAN_RxDataFrame[1], 100)*RPM_TO_MS; // RMP to m/s
            
            joint_effort_[0]=uint16_to_float_cur((CAN_RxDataFrame[2]<<8)+CAN_RxDataFrame[3], I_MAX, SCALE_INT16_MAX); // ECurru
            joint_effort_[1]=CAN_RxDataFrame[6]; // error code 
            joint_effort_[2]=CAN_RxDataFrame[7]; // run mode
        }else if(msg->id - Communication_Type_Feedback_Nor == joint_right_CanId){
            joint_names_[1]="wheel_joint" + std::to_string(joint_right_CanId);
            joint_positions_[1]=uint16_to_float_position((CAN_RxDataFrame[4]<<8)+CAN_RxDataFrame[5], P_MIN, P_MAX, SCALE_INT16_MAX); // 角度
            joint_velocity_[1]=uint16_to_float_speed((CAN_RxDataFrame[0]<<8)+CAN_RxDataFrame[1], 100)*RPM_TO_MS; // RMP to m/s
            
            joint_effort_[3]=uint16_to_float_cur((CAN_RxDataFrame[2]<<8)+CAN_RxDataFrame[3], I_MAX, SCALE_INT16_MAX); // ECurru
            joint_effort_[4]=CAN_RxDataFrame[6]; // error code 
            joint_effort_[5]=CAN_RxDataFrame[7]; // run mode
        }else if(msg->id - Communication_Type_Feedback_Type == joint_left_CanId){
            uint8_t cur_feedback_mode_left = CAN_RxDataFrame[0];
            RCLCPP_INFO(this->get_logger(), "Received cur_feedback_mode_left = %d", cur_feedback_mode_left);
        }else if(msg->id - Communication_Type_Feedback_Type == joint_right_CanId){
            uint8_t cur_feedback_mode_right = CAN_RxDataFrame[0];
            RCLCPP_INFO(this->get_logger(), "Received cur_feedback_mode_right = %d", cur_feedback_mode_right);
        }
        
        wheel_joint_states_.header.frame_id = "base_link";
        wheel_joint_states_.header.stamp = this->get_clock()->now();
        wheel_joint_states_.name = joint_names_;
        wheel_joint_states_.position = last_diff_position;
        wheel_joint_states_.velocity = joint_velocity_;
        wheel_joint_states_.effort = joint_effort_;

        last_diff_position[0] += (joint_positions_[0] - last_position[0]) * PI / 180; // 角度转弧度
        last_diff_position[1] += (joint_positions_[1] - last_position[1]) * PI / 180; // 角度转弧度

        last_position[0] = joint_positions_[0];
        last_position[1] = joint_positions_[1];

        joint_state_pub_->publish(std::move(wheel_joint_states_));
    }
}

/**
  *	@name	cmd_vel_callback
  * @brief  This function is used to sub cmd_vel topic
				to driver wheel motor control
  * @param  msg
  * @retval None
*/
void Wheel_Motor::cmd_vel_callback(geometry_msgs::msg::Twist::SharedPtr msg)
{// 键盘控制
    // WHEEL_TRACK 为轮距  计算差速公式
    float wheel_left_vel = (msg->linear.x - (msg->angular.z * WHEEL_TRACK / 2.0)) * MS_TO_RPM; // m/s to RPM
    float wheel_right_vel = -(msg->linear.x + (msg->angular.z * WHEEL_TRACK / 2.0)) * MS_TO_RPM;
    
    RCLCPP_INFO(this->get_logger(), "RPM left_vel = %d, right_vel = %d",
    int16_t(wheel_left_vel), int16_t(wheel_right_vel));
    // 速度发布
    Driver(int16_t(wheel_left_vel * 100), int16_t(wheel_right_vel * 100));
    
    // 查询速度 查询转矩电流 查询电机位置值
    // Get_Wheel_Motor_parameter(joint_left_CanId, Query_List[0], Query_List[1], Query_List[3], 0x01);
    // Get_Wheel_Motor_parameter(joint_right_CanId, Query_List[0], Query_List[1], Query_List[3], 0x02);
}

/**
  *	@name	joy_callback
  * @brief  This function is used to sub joy topic
				to driver wheel motor control
  * @param  joy_msgs
  * @retval None
*/
void Wheel_Motor::joy_callback(sensor_msgs::msg::Joy::SharedPtr joy_msgs)
{ // 手柄遥控控制
    // WHEEL_TRACK 为轮距  计算差速公式
    float vel = joy_msgs->axes[1];
    float ang = joy_msgs->axes[2];
    RCLCPP_INFO(this->get_logger(), "vel = %lf, ang = %lf", vel, ang);

    float wheel_left_vel = (vel - (ang * WHEEL_TRACK / 2.0)) * MS_TO_RPM; // m/s to RPM
    float wheel_right_vel = -(vel + (ang * WHEEL_TRACK / 2.0)) * MS_TO_RPM;

    Driver(int16_t(wheel_left_vel * 100), int16_t(wheel_right_vel * 100));
}

/**********************************SET CONTROL MODE****************************/
/**
  *	@name	Set_Control_Mode
  * @brief  This function is used to Set motor mode
                    mode 0x00 open loop 0x01 Current loop
                    0x02 Velocity loop 0x03 Position ring
  * @param  mode_index
  * @retval FeedBack Mode
*/
void Wheel_Motor::Set_Control_Mode(uint8_t mode_index)
{ // 设置电机控制模式
    wheel_motor_frame.header.frame_id = "wheel_joint";
    wheel_motor_frame.header.stamp = this->now();
    wheel_motor_frame.is_extended = false;
    wheel_motor_frame.is_rtr = false;
    wheel_motor_frame.is_error = false;
    wheel_motor_frame.dlc = 8;
    wheel_motor_frame.id = Communication_Type_Set_Mode;
    for (int i = 0; i < 8; i++){
        wheel_motor_frame.data[i] = 0x00;
    }
    wheel_motor_frame.data[joint_left_CanId-1] = mode_index; // set 默认设定为速度环
    wheel_motor_frame.data[joint_right_CanId-1] = mode_index; // set 默认设定为速度环
    can_msg_pub_->publish(std::move(wheel_motor_frame));
}

/**********************************DRIVER MODE****************************/
/**
  *	@name Driver
  * @brief  This function is used to The driving motor changes the motion state
                    If id = 2, the second data frame of speed or current position value
                    is raised by eight bits and the third is lowered by eight bits. ID <= 8
                    ID determines the data storage location of the data frame.
  * @param  wheel_left_vel wheel_right_vel
  * @retval None
  */
void Wheel_Motor::Driver(uint16_t wheel_left_vel, uint16_t wheel_right_vel)
{ // 驱动电机正、反转动, 默认设置速度环模式
    wheel_motor_frame.header.frame_id = "wheel_joint";
    wheel_motor_frame.header.stamp = this->now();
    wheel_motor_frame.is_extended = false;
    wheel_motor_frame.is_rtr = false;
    wheel_motor_frame.is_error = false;
    wheel_motor_frame.dlc = 8;
    wheel_motor_frame.id = Communication_Type_Control_1;
    for (int i = 0; i < 8; i++){
        wheel_motor_frame.data[i] = 0x00;
    }
    wheel_motor_frame.data[joint_left_CanId*2-2] = wheel_left_vel>>8;
    wheel_motor_frame.data[joint_left_CanId*2-1] = wheel_left_vel&0x00ff;
    wheel_motor_frame.data[joint_right_CanId*2-2] = wheel_right_vel>>8;
    wheel_motor_frame.data[joint_right_CanId*2-1] = wheel_right_vel&0x00ff;
    can_msg_pub_->publish(std::move(wheel_motor_frame));
}

void Wheel_Motor::Get_Version(void){ // 获取电机固件版本信息
    wheel_motor_frame.header.frame_id = "wheel_joint";
    wheel_motor_frame.header.stamp = this->now();
    wheel_motor_frame.is_extended = false;
    wheel_motor_frame.is_rtr = false;
    wheel_motor_frame.is_error = false;
    wheel_motor_frame.dlc = 8;
    wheel_motor_frame.id = Communication_Type_Query_Version;
    for (int i = 0; i < 8; i++){
        wheel_motor_frame.data[i] = 0x00;
    }
    can_msg_pub_->publish(std::move(wheel_motor_frame));
}
/**
  *	@name   ID_Set
  * @brief  This function is used to Set motor ID 
  * @param  Set_CAN_ID
  * @retval FeedBack ID
*/
void Wheel_Motor::Set_CAN_ID(uint8_t Set_CAN_ID)
{ // 设置电机CAN_ID
    wheel_motor_frame.header.frame_id = "wheel_joint";
    wheel_motor_frame.header.stamp = this->now();
    wheel_motor_frame.is_extended = false;
    wheel_motor_frame.is_rtr = false;
    wheel_motor_frame.is_error = false;
    wheel_motor_frame.dlc = 8;
    wheel_motor_frame.id = Communication_Type_Set_ID;
    for (int i = 0; i < 8; i++){
        wheel_motor_frame.data[i] = 0x00;
    }
    if (Set_CAN_ID>=1&&Set_CAN_ID<=8){ // ID在1-8
        wheel_motor_frame.data[0] = Set_CAN_ID;
    }else{
        printf("Set CAN ID Over Index, CAN_ID: 0x%x\n", Set_CAN_ID);
        return;
    }
    can_msg_pub_->publish(std::move(wheel_motor_frame));
    return;
}

/**
  *	@name	Get_Wheel_Motor_parameter
  * @brief  This function is used to The feedback method is to query and 
                specify the values of three objects on the premise of query. 
                0x01:Query speed 0x02:Query torque current 0x03:Query temperature
                0x04:Query location 0x05:Query fault code 0x06:Query mode.
  * @param  index1 index2 index3 reporter
  * @retval None
  */ 
void Wheel_Motor::Get_Wheel_Motor_parameter(uint8_t CanId, uint8_t index1, uint8_t index2, 
    uint8_t index3, uint8_t cus_index){
// 查询获取当前电机的速度、转矩电流、电机温度、电机位置值、故障值、当前模式等参数
    wheel_motor_frame.header.frame_id = "wheel_joint";
    wheel_motor_frame.header.stamp = this->now();
    wheel_motor_frame.is_extended = false;
    wheel_motor_frame.is_rtr = false;
    wheel_motor_frame.is_error = false;
    wheel_motor_frame.dlc = 8;
    wheel_motor_frame.id = Communication_Type_Query;
    for (int i = 0; i < 8; i++){
        wheel_motor_frame.data[i] = 0x00;
    }
    wheel_motor_frame.data[0] = CanId;
    wheel_motor_frame.data[1] = index1;
    wheel_motor_frame.data[2] = index2;
    wheel_motor_frame.data[3] = index3;
    wheel_motor_frame.data[4] = cus_index;
    can_msg_pub_->publish(std::move(wheel_motor_frame));
}

/**
  *	@name Motor_Calibration
  * @brief  This function is used to Motor calibration before operation 
  * @param  None
  * @retval None
  */
void Wheel_Motor::Motor_Calibration(void)
{// 校验
    wheel_motor_frame.header.frame_id = "wheel_joint";
    wheel_motor_frame.header.stamp = this->now();
    wheel_motor_frame.is_extended = false;
    wheel_motor_frame.is_rtr = false;
    wheel_motor_frame.is_error = false;
    wheel_motor_frame.dlc = 8;
    wheel_motor_frame.id = Communication_Type_Calibration;
    for(int i=0; i<8; i++){
        wheel_motor_frame.data[i] = 0x00;
    }
    can_msg_pub_->publish(std::move(wheel_motor_frame));
}

/**
  *	@name	Motor_Set_FeedBack
  * @brief  This function is used to set the feedback mode of the motor 
  * @param  FeedBack If it is greater than 0x80, you need to obtain the 
						relevant value through the query function,Less than 0x40, 
						the motor actively reports fixed information, and the value
						determines the reporting time interval (default).ID determines
						the data storage location of the data frame.
  * @retval FBFeedback
  */
void Wheel_Motor::Motor_Set_FeedBack(unsigned char FeedBack)
{ // 设置电机反馈方式
    wheel_motor_frame.header.frame_id = "wheel_joint";
    wheel_motor_frame.header.stamp = this->now();
    wheel_motor_frame.is_extended = false;
    wheel_motor_frame.is_rtr = false;
    wheel_motor_frame.is_error = false;
    wheel_motor_frame.dlc = 8;
    wheel_motor_frame.id = Communication_Type_Set_Fb_Type;
    for(int i=0; i<8; i++){
        wheel_motor_frame.data[i] = 0x00;
    }
    wheel_motor_frame.data[joint_left_CanId-1] = FeedBack;
    wheel_motor_frame.data[joint_right_CanId-1] = FeedBack;
    can_msg_pub_->publish(std::move(wheel_motor_frame));
    return;
}