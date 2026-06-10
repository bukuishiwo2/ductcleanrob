#include "motor_driver/M0601C/wheelmotor.h"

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

float hex_to_angle(uint8_t high_byte, uint8_t low_byte)
{
  uint16_t value = (static_cast<uint16_t>(high_byte) << 8) | low_byte;
  return static_cast<float>(value) * 360.0f / 32768.0f;
}

uint16_t float_to_uint16(float value, float min_val, float max_val)
{
  if (max_val <= min_val) return 0;// 防止除零
  value = std::clamp(value, min_val, max_val);// 限制输入范围
  // 线性归一化映射到 0–65535
  float normalized = (value - min_val) / (max_val - min_val);
  return static_cast<uint16_t>(normalized * 65535.0f + 0.5f);
}

/*******************************Wheel Motor Function************************************/
/**
  *	@name	Wheel_Motor
  * @brief  This function is used to initialization Wheel_Motor Class
  *             and set motors id
  * @param  name node_name wheel_joint1_Id wheel_joint2_Id wheel_joint3_Id wheel_joint4_Id
  * @retval None
*/
Wheel_Motor::Wheel_Motor(std::string node_name, uint8_t wheel_joint1_Id, 
    uint8_t wheel_joint2_Id, uint8_t wheel_joint3_Id, uint8_t wheel_joint4_Id) 
	: rclcpp::Node(node_name), 
    wheel_joint1_Id_(wheel_joint1_Id), 
    wheel_joint2_Id_(wheel_joint2_Id),
    wheel_joint3_Id_(wheel_joint3_Id),
    wheel_joint4_Id_(wheel_joint4_Id)
{ // Wheel_Motor构造类初始化函数
    this->declare_parameter<string>("frame_id", "base_link");
    this->declare_parameter<float>("wheels_separation", 0.300);
    this->declare_parameter<float>("wheel_distance", 0.104);
    this->declare_parameter<string>("cmd_vel_topic", "cmd_vel");
    this->declare_parameter<int>("motor_obtain_frequency", 200);
    this->declare_parameter<int>("frequency", 100);
    this->declare_parameter<string>("port_name", "/dev/ttyACM_wheel");
    this->declare_parameter<bool>("debug", false);
    this->declare_parameter<bool>("use_mecanum", false);
    this->declare_parameter<float>("wheel_base", 0.286);
    this->declare_parameter<float>("track_width", 0.32);

    this->get_parameter_or<string>("frame_id", frame_id_, "base_link");
    this->get_parameter_or<float>("wheels_separation", wheels_separation_, 0.300);
    this->get_parameter_or<float>("wheel_distance", wheel_distance_, 0.104);
    this->get_parameter_or<string>("cmd_vel_topic", cmd_vel_topic_, "cmd_vel");
    this->get_parameter_or<int>("motor_obtain_frequency", motor_obtain_frequency_, 200);
    this->get_parameter_or<int>("frequency", frequency_, 100);
    this->get_parameter_or<string>("port_name", port_name_, "/dev/ttyACM0");
    this->get_parameter_or<bool>("debug", debug_, false);
    this->get_parameter_or<bool>("use_mecanum", use_mecanum_, false);
    this->get_parameter_or<float>("wheel_base", wheel_base_, 0.27);
    this->get_parameter_or<float>("track_width", track_width_, 0.30);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

    wheel_joint_states_ = sensor_msgs::msg::JointState(rosidl_runtime_cpp::MessageInitialization::ZERO);
    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("wheel_joint_states", qos);

    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, qos, bind(&Wheel_Motor::cmd_vel_callback, this, std::placeholders::_1));

    motor_brake_mode_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "motor_brake_mode", qos, bind(&Wheel_Motor::motorBrakeModeCallback, this, std::placeholders::_1));

    if (use_mecanum_){
      ms_to_rpm_ = 60.0f / (0.129 * M_PI); // m/s --> RPM 单位换算
      rpm_to_ms_ = 0.129 * M_PI / 60.0f;   // RPM --> m/s 单位换算
    }else{
      ms_to_rpm_ = 60.0f / (wheel_distance_ * M_PI); // m/s --> RPM 单位换算
      rpm_to_ms_ = wheel_distance_ * M_PI / 60.0f;   // RPM --> m/s 单位换算
    }
    
    init_Serial(); // init open serials
    
    // motor init, speed is 0
    Control_Motor(0, wheel_joint1_Id_, 0, 0);
    Control_Motor(0, wheel_joint2_Id_, 0, 0);
    Control_Motor(0, wheel_joint3_Id_, 0, 0);
    Control_Motor(0, wheel_joint4_Id_, 0, 0);
    
    // obtain current postions
    last_position[wheel_joint1_Id_-1] = joint_positions_[wheel_joint1_Id_-1];
    last_position[wheel_joint2_Id_-1] = joint_positions_[wheel_joint2_Id_-1];
    last_position[wheel_joint3_Id_-1] = joint_positions_[wheel_joint3_Id_-1];
    last_position[wheel_joint4_Id_-1] = joint_positions_[wheel_joint4_Id_-1];
    
    joint_state_pub_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000/frequency_),  // 20Hz 控制频率
      std::bind(&Wheel_Motor::joint_state_pub_callback, this));
    RCLCPP_INFO(this->get_logger(), "Succeeded to create WHEEL JOINT states publisher 😊");
}


/* 轮毂速度定时发布 */
void Wheel_Motor::joint_state_pub_callback(){
  if(motorBrakeMode_) {
    Control_Motor(0, wheel_joint1_Id_, 0, 0xFF);
    Control_Motor(0, wheel_joint2_Id_, 0, 0xFF);
    Control_Motor(0, wheel_joint3_Id_, 0, 0xFF);
    Control_Motor(0, wheel_joint4_Id_, 0, 0xFF);
    return;
  }
  if(use_mecanum_){
    Control_Motor(int(mWheel_motor1_), wheel_joint1_Id_, 0, 0);
    Control_Motor(int(mWheel_motor2_), wheel_joint2_Id_, 0, 0);
    Control_Motor(int(mWheel_motor3_), wheel_joint3_Id_, 0, 0);
    Control_Motor(int(mWheel_motor4_), wheel_joint4_Id_, 0, 0);
  }else{
    Control_Motor(int(wheel_left_vel_), wheel_joint1_Id_, 0, 0);
    Control_Motor(int(wheel_right_vel_), wheel_joint2_Id_, 0, 0);
    Control_Motor(int(wheel_left_vel_), wheel_joint3_Id_, 0, 0);
    Control_Motor(int(wheel_right_vel_), wheel_joint4_Id_, 0, 0);
  }
}

void Wheel_Motor::motorBrakeModeCallback(const std_msgs::msg::Bool::SharedPtr msg){ 
  motorBrakeMode_ = msg->data;
}

/**
*	@name		CRC8_Table
* @brief  This function is used to Get CRC8 check value.
* @param  p :Array pointer. counter :Number of array elements.
* @retval crc8
*/
unsigned char Wheel_Motor::CRC8_Table(unsigned char *p, int counter)  
{  
    unsigned char crc8 = 0;  

    for( ; counter > 0; counter--)
    {  
      crc8 = CRC8Table[crc8^*p];  
      p++;  
    }  
    return(crc8);  
}

void Wheel_Motor::init_Serial(void){// 串口初始化（波特率115200，8N1）
  // 波特率115200；不开启流控制；无奇偶效验；停止位1。
  drivers::serial_driver::SerialPortConfig config(
    115200,
    drivers::serial_driver::FlowControl::NONE,
    drivers::serial_driver::Parity::NONE,
    drivers::serial_driver::StopBits::ONE);
  
  try{
    io_context_ = std::make_shared<drivers::common::IoContext>(4);
    // 初始化 serial_driver_
    serial_driver1_ = std::make_shared<drivers::serial_driver::SerialDriver>(*io_context_);
    serial_driver1_->init_port(port_name_, config);
    serial_driver1_->port()->open();
    
    RCLCPP_INFO(this->get_logger(), "Serial port initialized successfully ✅");
    RCLCPP_INFO(this->get_logger(), "Baud_rate: %d ✅", config.get_baud_rate());
    RCLCPP_INFO(this->get_logger(), "Using device: %s ✅", serial_driver1_->port().get()->device_name().c_str());
  }
  catch (const std::exception &ex)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to initialize serial port: %s ❌", ex.what());
    return;
  }
}


/**
*	@name		Send_Motor
* @brief  This function is used to send commend data.
* @param  ID : motor id 
* @retval none
*/
void Wheel_Motor::Send_Motor(uint8_t ID)
{
  auto port = serial_driver1_->port();
  try{ // send data
    TxDataSize_ = port->send(TxDataFrame);
    // HZ 100
    rclcpp::sleep_for(std::chrono::milliseconds(1000/motor_obtain_frequency_));
    // obtain data
    Obtain_Motor_Report(ID, port);
  }catch(const std::exception &ex){
    RCLCPP_ERROR(this->get_logger(), "Error Transmiting from serial port:%s",ex.what());
  }
}

/**
  *	@name	Obtain_Motor_Report
  * @brief  This function is used to obtain motor report data 
				to parse params
  * @param  ID
  * @retval None
*/
void Wheel_Motor::Obtain_Motor_Report(uint8_t ID, auto port){
  // 设置接收回调函数
  port->async_receive([this, ID](vector<uint8_t> &RxDataFrame, const size_t &RxDataSize_) 
  {
    if((RxDataSize_>0)&&(RxDataFrame[9]==CRC8_Table(RxDataFrame.data(),9))){
      // 处理接收到的数据
      joint_names_[RxDataFrame[0]-1]="wheel_joint" + std::to_string(RxDataFrame[0]);
      // joint_positions_[RxDataFrame[0]-1]=uint16_to_float_position((RxDataFrame[6]<<8)+RxDataFrame[7], P_MIN, P_MAX, SCALE_INT16_MAX);
      joint_positions_[RxDataFrame[0]-1]=hex_to_angle(RxDataFrame[6], RxDataFrame[7]);
      joint_velocity_[RxDataFrame[0]-1]=uint16_to_float_speed((RxDataFrame[4]<<8)+RxDataFrame[5], 1)*rpm_to_ms_; // RPM TO M/S
      joint_effort_[RxDataFrame[0]-1]=uint16_to_float_cur((RxDataFrame[2]<<8)+RxDataFrame[3], I_MAX, SCALE_INT16_MAX);
    
      wheel_joint_states_.header.frame_id = frame_id_;
      wheel_joint_states_.header.stamp = this->get_clock()->now();
      wheel_joint_states_.name = joint_names_;
      wheel_joint_states_.position = joint_positions_;
      wheel_joint_states_.velocity = joint_velocity_;
      wheel_joint_states_.effort = joint_effort_;

      // last_diff_position[RxDataFrame[0]-1] += (joint_positions_[RxDataFrame[0]-1] - last_position[RxDataFrame[0]-1]) * (wheel_distance_/2) * math_pi_ / 180; // 角度转弧度
      // last_diff_position[RxDataFrame[0]-1] = joint_positions_[RxDataFrame[0]-1] * M_PI_2 / 360; // 角度转弧度

      // last_position[RxDataFrame[0]-1] = joint_positions_[RxDataFrame[0]-1];
      
      joint_state_pub_->publish(std::move(wheel_joint_states_));
    }
  });
}

/**
  *	@name	cmd_vel_callback
  * @brief  Subscribes to cmd_vel (single source from driving_control); converts twist to wheel speeds.
  * @param  msg
  * @retval None
*/
void Wheel_Motor::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  double linear_x = msg->linear.x;
  double linear_y = msg->linear.y; 
  double angular_z = msg->angular.z;
  if(use_mecanum_){ // mecanum
    mWheel_motor1_ = (linear_x - linear_y - angular_z * (wheel_base_ + track_width_) / 2.0) * ms_to_rpm_;
    mWheel_motor2_ = -(linear_x + linear_y + angular_z * (wheel_base_ + track_width_) / 2.0) * ms_to_rpm_;
    mWheel_motor3_ = (linear_x + linear_y - angular_z * (wheel_base_ + track_width_) / 2.0) * ms_to_rpm_;
    mWheel_motor4_ = -(linear_x - linear_y + angular_z * (wheel_base_ + track_width_) / 2.0) * ms_to_rpm_;
  }else{ // diff
    wheel_left_vel_ = (linear_x - (angular_z * wheels_separation_ / 2.0)) * ms_to_rpm_; // m/s to RPM
    wheel_right_vel_ = -(linear_x + (angular_z * wheels_separation_ / 2.0)) * ms_to_rpm_;
  }

  if(debug_){
    if(use_mecanum_) {
      RCLCPP_INFO(this->get_logger(), "CMD: mWheel_motor1_ = %lf, mWheel_motor2_ = %lf, mWheel_motor3_ = %lf, mWheel_motor4_ = %lf", 
        mWheel_motor1_, mWheel_motor2_, mWheel_motor3_, mWheel_motor4_);
    }else{
      RCLCPP_INFO(this->get_logger(), "CMD: wheel_left_vel_ = %lf, wheel_right_vel_ = %lf", wheel_left_vel_, wheel_right_vel_);
    }
  }
}

/**********************************SET CONTROL MODE****************************/
/**
  *	@name		Set_MotorMode
  * @brief  This function is used Set Mode of motor
  * @param  ID Mode
  * @retval None
*/
void Wheel_Motor::Set_MotorMode(uint8_t Mode, uint8_t ID)
{
	TxDataFrame[0]=ID;
	TxDataFrame[1]=Communication_Type_Set_Mode;
	TxDataFrame[2]=0;
	TxDataFrame[3]=0;
	TxDataFrame[4]=0;
	TxDataFrame[5]=0;
	TxDataFrame[6]=0;
	TxDataFrame[7]=0;
	TxDataFrame[8]=0;
	TxDataFrame[9]=Mode;
	Send_Motor(ID);
}

/**********************************DRIVER MODE****************************/
/**
  *	@name		Control_Motor
  * @brief  This function is used to Set the speed,acceleration
						 or braking of motor.The end of the data
						frame shall be CRC8 verified.
						(the default speed is 0, which can also be braked)
  * @param   Speed, ID, Acce, Brake_P, Receiver
  * @retval None
*/
void Wheel_Motor::Control_Motor(uint16_t Speed,uint8_t ID,uint8_t Acce,uint8_t Brake_P)
{
  TxDataFrame[0]=ID;
  TxDataFrame[1]=Communication_Type_Control_Motor;
  TxDataFrame[2]=Speed>>8;
  TxDataFrame[3]=Speed&0x00ff;
  TxDataFrame[4]=0;
  TxDataFrame[5]=0;
  TxDataFrame[6]=Acce;
  TxDataFrame[7]=Brake_P;
  TxDataFrame[8]=0;
  TxDataFrame[9]=CRC8_Table(TxDataFrame.data(),9);
  Send_Motor(ID);
}

/**
*	@name		Get_Motor
* @brief  This function is used Get other feedback from the motor
* @param  ID,Receiver
* @retval None
*/
void Wheel_Motor::Get_Motor(uint8_t ID)
{
  TxDataFrame[0]=ID;
  TxDataFrame[1]=Communication_Type_Get_Motor;
  TxDataFrame[2]=0;
  TxDataFrame[3]=0;
  TxDataFrame[4]=0;
  TxDataFrame[5]=0;
  TxDataFrame[6]=0;
  TxDataFrame[7]=0;
  TxDataFrame[8]=0;
  TxDataFrame[9]=CRC8_Table(TxDataFrame.data(),9);
  Send_Motor(ID);
}



/**
*	@name		Set_MotorID
* @brief  This function is used Set Mode of motor
* @param  ID
* @retval None
*/
void Wheel_Motor::Set_MotorID(uint8_t ID)
{
  TxDataFrame[0]=Communication_Type_Set_ID1;
  TxDataFrame[1]=Communication_Type_Set_ID2;
  TxDataFrame[2]=Communication_Type_Set_ID3;
  TxDataFrame[3]=ID;
  TxDataFrame[4]=0;
  TxDataFrame[5]=0;
  TxDataFrame[6]=0;
  TxDataFrame[7]=0;
  TxDataFrame[8]=0;
  TxDataFrame[9]=0;
  Send_Motor(ID);
}

/**
*	@name		Check_Motor
* @brief  This function is used to Query motor.
* @param  Receiver
* @retval None
*/
void Wheel_Motor::Query_Motor(uint8_t ID)
{
    TxDataFrame[0]=Communication_Type_Query_Motor;
    TxDataFrame[1]=Communication_Type_Control_Motor;
    TxDataFrame[2]=0;
    TxDataFrame[3]=0;
    TxDataFrame[4]=0;
    TxDataFrame[5]=0;
    TxDataFrame[6]=0;
    TxDataFrame[7]=0;
    TxDataFrame[8]=0;
    TxDataFrame[9]=CRC8_Table(TxDataFrame.data(),9);
    Send_Motor(ID);
}
