#include "motor_driver/damiao.h"

namespace damiao
{

Limit_param limit_param[Num_Of_Motor]=
{
    {12.5, 30, 10 }, // DM4310
    {12.5, 50, 10 }, // DM4310_48V
    {12.5, 10, 28 },  // DM4340
    {12.5, 10, 28 }, // DM4340_48V
    {12.5, 45, 12 }, // DM6006
    {12.5, 45, 20 }, // DM8006
    {12.5, 45, 54 }, // DM8009
    {12.5, 25, 200}, // DM10010L
    {12.5, 20, 200},  // DM10010
    {12.5, 280,1},    // DMH3510
    {12.5, 45, 10},    // DMH6215
    {12.5, 45, 10}     // DMG6220
};
     
Motor::Motor(DM_Motor_Type Motor_Type, Motor_id Slave_id, Motor_id Master_id)
        : Master_id(Master_id), Slave_id(Slave_id), Motor_Type(Motor_Type) {
    this->limit_param = damiao::limit_param[Motor_Type];
}

void Motor::receive_data(float q, float dq, float tau)
{
    this->state_q = q;
    this->state_dq = dq;
    this->state_tau = tau;
}

void Motor::set_param(int key, float value)
{
    ValueType v{};
    v.value.floatValue = value;
    v.isFloat = true;
    param_map[key] = v;
}

void Motor::set_param(int key, uint32_t value)
{
    ValueType v{};
    v.value.uint32Value = value;
    v.isFloat = false;
    param_map[key] = v;
}

float Motor::get_param_as_float(int key) const
{
    auto it = param_map.find(key);
    if (it != param_map.end())
    {
        if (it->second.isFloat)
        {
            return it->second.value.floatValue;
        }
        else
        {
            return 0;
        }
    }
    return 0;
}

uint32_t Motor::get_param_as_uint32(int key) const 
{
    auto it = param_map.find(key);
    if (it != param_map.end()) {
        if (!it->second.isFloat) {
            return it->second.value.uint32Value;
        }
        else
        {
            return 0;
        }
    }
    return 0;
}

bool Motor::is_have_param(int key) const
{
    return param_map.find(key) != param_map.end();
}

static bool is_in_ranges(int number)
{
    return (7 <= number && number <= 10) ||
            (13 <= number && number <= 16) ||
            (35 <= number && number <= 36);
}

static uint32_t float_to_uint32(float value)
{
    return static_cast<uint32_t>(value);
}

static float uint32_to_float(uint32_t value)
{
    return static_cast<float>(value);
}

static float uint8_to_float(const uint8_t data[4])
{
    uint32_t combined = (static_cast<uint32_t>(data[3]) << 24) |
                        (static_cast<uint32_t>(data[2]) << 16) |
                        (static_cast<uint32_t>(data[1]) << 8) |
                        static_cast<uint32_t>(data[0]);
    float result;
    memcpy(&result, &combined, sizeof(result));
    return result;
}

// 参数:
//   L: 杆件长度
//   w: 杆件与中心的偏移
//   d: 旋转中心到墙的水平距离
// 返回值:
//   最大旋转角度 (弧度)
float calculateMaxRotationAngle(float L, float w, float d) 
{
    float R_denominator = std::sqrt(L * L + w * w);

    float sin_arg = d / R_denominator;
    if (sin_arg > 1.0) {
        std::cerr << "Error: d / R_denominator > 1.0. No real solution for arcsin." << std::endl;
        return M_PI / 2.0; 
    }
    if (sin_arg < -1.0) {
        std::cerr << "Error: d / R_denominator < -1.0. No real solution for arcsin." << std::endl;
        return -M_PI / 2.0; 
    }
    float term1 = std::asin(sin_arg);

    if (L == 0.0) {
        std::cerr << "Error: L cannot be zero for arctan(w / L)." << std::endl;
        return (w > 0) ? M_PI / 2.0 : -M_PI / 2.0; 
    }
    float term2 = std::atan(w / L);

    float theta_radians = term1 - term2;

    return theta_radians;
}

bool forward_kinematics(float q1, float q2, float q3, float& x, float& y, float & z) 
{
    // 机械臂各段长度（单位：米）
    // const float L1 = 0.0;   // 第一段长度
    // const float L2 = 0.56536; // 第二段长度
    const float L2 = 0.65; // 第二段长度

    const float d1 = 0.012524; 
    // const float d2 = 0.000;

    const float heigh_car = 0.014;

    const float rad_init = 0.43633230555;   //25 / 180 * M_PI

    // 计算末端执行器位置
    if(std::abs(q1) <= M_PI_2){
        x = L2 * sin(-q1)*cos(q2-rad_init);
        y = L2 * cos(-q1)*cos(q2-rad_init);
    }
    else{
        x = L2 * sin(q1)*cos(q2-rad_init);
        y = L2 * cos(q1)*cos(q2-rad_init);
    }
    
    z = heigh_car + d1 + L2*sin(q2-rad_init);

    return true;
}

double normalizeAngleDifference(double diff) {
    while (diff > 180.0) {
        diff -= 360.0;
    }
    while (diff <= -180.0) {
        diff += 360.0;
    }
    return diff;
}

double normalizeAngle_0_to_360(double diff) {
    // 1. 使用 fmod 计算模
    double result = std::fmod(diff, 360.0);
    
    // 2. 如果结果是负数 (例如 -10 % 360 = -10)，
    //    我们把它加 360 转换到正数范围 (例如 -10 + 360 = 350)
    if (result < 0.0) {
        result += 360.0;
    }
    
    return result; // 结果总是在 [0, 359.99...] 范围内
}

// input : lidar data and joint angle q2
// output: joint angle q1, unit:radian
bool inverse_kinematics(float data_lidar, float q2, float& q1) 
{
    float arm_length = 0.670;
    float rad_init = 0.43633230555;   //25 / 180 * M_PI  地面夹角
    float rad_jiajiao = q2 - rad_init;  //机械臂与地面夹角
    float arm_length_offset = arm_length * cos(rad_jiajiao); //机械臂在水平面的投影长度

    q1 = asin(data_lidar / arm_length_offset);

    // q1 = q1 - 3.0 / 180.0 * M_PI; //-3度补偿

    return true;
}

bool inverse_kinematics_wihtout_q2(float data_lidar, float& q1) 
{
    float arm_length = 0.70;
    // std::cout << "data_lidar: " << data_lidar << std::endl;

    q1 = asin(data_lidar / arm_length);

    // q1 = q1 - 3.0 / 180.0 * M_PI; //-3度补偿

    return true;
}

// --- 核心辅助函数：步进逼近器 ---
// 作用：让 current（当前值）向 target（目标值）靠近，
// 但每次最多只能走 step（步长）这么远。
void approach_target(float &current, float target, float step) {
    float diff = target - current;
    
    // 1. 如果距离小于一步，直接到达终点 (防止在终点附近震荡)
    if (std::abs(diff) <= step) {
        current = target;
    } 
    // 2. 如果目标在正方向，加一步
    else if (diff > 0) {
        current += step;
    } 
    // 3. 如果目标在负方向，减一步
    else {
        current -= step;
    }
}

Motor_Control::Motor_Control(std::string node_name, uint8_t joint_CanId1, uint8_t joint_CanId2, std::shared_ptr<Acmemach_motor> acmemach_motor)
    : rclcpp::Node(node_name), M1(damiao::DM10010L, joint_CanId1, ID_Master_init+joint_CanId1), M2(damiao::DM10010L, joint_CanId2, ID_Master_init+joint_CanId2), acmemach_motor_(acmemach_motor)
{
    RCLCPP_INFO(this->get_logger(),"DM_test_Node initial success");
    this->declare_parameter<float>("pos_gain1", 0.0);
    this->declare_parameter<float>("pos_gain2", 0.0);
    this->declare_parameter<float>("vel_gain1", 1.0);
    this->declare_parameter<float>("vel_gain2", 1.0);               //！！！！！kd!=0，or the motor will not work
    this->declare_parameter<float>("desired_position1", 0.0);
    this->declare_parameter<float>("desired_position2", 0.0);
    this->declare_parameter<float>("desired_velocity1", 0.0);
    this->declare_parameter<float>("desired_velocity2", 0.0);
    this->declare_parameter<float>("desired_torque1", 0.0);
    this->declare_parameter<float>("desired_torque2", 1.5);
    this->declare_parameter<float>("time", 0.0);
    this->declare_parameter<uint16_t>("receive_freq", 400.0);  // 接收频率，单位 Hz
    this->declare_parameter<uint16_t>("control_freq", 200.0);  // 控制频率，单位 Hz

    this->get_parameter("pos_gain1", pos_gain1_);
    this->get_parameter("pos_gain2", pos_gain2_);
    this->get_parameter("vel_gain1", vel_gain1_);
    this->get_parameter("vel_gain2", vel_gain2_);
    this->get_parameter("desired_position1", desired_position1_);
    this->get_parameter("desired_position2", desired_position2_);
    this->get_parameter("desired_velocity1", desired_velocity1_);
    this->get_parameter("desired_velocity2", desired_velocity2_);
    this->get_parameter("desired_torque1", desired_torque1_);
    this->get_parameter("desired_torque2", desired_torque2_);
    this->get_parameter("time", time_);
    this->get_parameter("receive_freq", receive_freq_);
    this->get_parameter("control_freq", control_freq_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

    rclcpp::QoS qos_profile(rclcpp::KeepLast(1));
    qos_profile.transient_local();

    auto_mode_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/sbus/arm_mode", qos,          
        std::bind(&Motor_Control::autoModeCallback, this, std::placeholders::_1));

    is_hollow_motor_left_cmd_last_ = this->get_initial_state_from_topic("/sbus/hollow_motor_left", 3s);
    is_hollow_motor_right_cmd_last_ = this->get_initial_state_from_topic("/sbus/hollow_motor_right", 3s);
    // cmd_rotation_counts_last_ = this->get_initial_state_from_topic("/output/sbus/cmd_rotation_counts", 3s);
    
    hollow_motor_left_cmd_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/sbus/hollow_motor_left", qos,          
        std::bind(&Motor_Control::hollow_motor_left_cmd_callback, this, std::placeholders::_1));
    hollow_motor_right_cmd_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/sbus/hollow_motor_right", qos,          
        std::bind(&Motor_Control::hollow_motor_right_cmd_callback, this, std::placeholders::_1));
    arm_yaw_cmd_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "/sbus/gimbal_yaw", qos,
        std::bind(&Motor_Control::arm_yaw_cmd_callback, this, std::placeholders::_1));
    arm_pitch_cmd_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "/sbus/gimbal_pitch", qos,
        std::bind(&Motor_Control::arm_pitch_cmd_callback, this, std::placeholders::_1));
    
    // rader_ranging_sub_ = this->create_subscription<obstacle_dect_msgs::msg::ObstacleInfo>(
    //     "/sidesObsMinDist", qos,
    //     std::bind(&Motor_Control::rader_ranging_callback, this, std::placeholders::_1));
    // the data after filter
    rader_ranging_sub_ = this->create_subscription<obstacle_dect_msgs::msg::ObstacleInfo>(
        "/sidesObsMinDist", qos,
        // "/scan_out", qos,
        std::bind(&Motor_Control::rader_ranging_callback, this, std::placeholders::_1));

    local_obstacle_avoidance_sub_ = this->create_subscription<obstacle_dect_msgs::msg::LocalObstaclesInfo>(
        "/map/local_obstacles_info", qos,          
        std::bind(&Motor_Control::local_obstacle_avoidance_callback, this, std::placeholders::_1));

    car_operation_mode_sub_ = this->create_subscription<std_msgs::msg::Int32>(
        "/output/sbus/operation_mode", qos,          
        std::bind(&Motor_Control::car_operation_mode_callback, this, std::placeholders::_1));

    arm_speed_gear_sub_ = this->create_subscription<std_msgs::msg::Int32>(
        "/output/sbus/cmd_speed_gear", qos,          
        std::bind(&Motor_Control::arm_speed_gear_callback, this, std::placeholders::_1));

    // rotation_counts_cmd_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    //     "/output/sbus/cmd_rotation_counts", qos,          
    //     std::bind(&Motor_Control::rotation_counts_cmd_callback, this, std::placeholders::_1));

    cmd_line_patrol_mode_sub_ = this->create_subscription<std_msgs::msg::Int32>(
        "/output/sbus/cmd_line_patrol_mode", qos,          
        std::bind(&Motor_Control::line_patrol_mode_cmd_callback, this, std::placeholders::_1));

    turn_info_sub_ = this->create_subscription<obstacle_dect_msgs::msg::TurnInfo>(
        "/turn_info", qos,
        std::bind(&Motor_Control::turn_info_callback, this, std::placeholders::_1));

    imu_data_current_sub_ = this->create_subscription<std_msgs::msg::Float64>(
        "/current_yaw", qos,
        std::bind(&Motor_Control::imu_data_current_callback, this, std::placeholders::_1));

    imu_rpy_radian_sub_ = this->create_subscription<geometry_msgs::msg::Vector3>(
        "/imu/rpy_angles", qos,
        std::bind(&Motor_Control::imu_rpy_data_current_callback, this, std::placeholders::_1));

    car_clean_info_sub_ = this->create_subscription<obstacle_dect_msgs::msg::CarCleanInfo>(
        "/car_clean_info", qos,          
        std::bind(&Motor_Control::car_clean_info_callback, this, std::placeholders::_1));

    rtab_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        // "/rtabmap/odom", qos,    
        "/mecanum_odometry",qos,   
        std::bind(&Motor_Control::rtabmap_odom_callback, this, std::placeholders::_1));

    robot_control_ui_sub_ = this->create_subscription<obstacle_dect_msgs::msg::RobotControl>(
        "/robot/control/robot_control", qos,
        std::bind(&Motor_Control::robot_control_ui_callback, this, std::placeholders::_1));



    joint_msg_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("arm_joint_states", qos);    //0:cleaning  1:clean finish
    
    size_width_publisher_ = this->create_publisher<std_msgs::msg::Float32>("pipeline_size_width", qos);
    size_height_publisher_ = this->create_publisher<std_msgs::msg::Float32>("pipeline_size_height", qos);
    arm_pose_publisher_ = this->create_publisher<geometry_msgs::msg::Pose>("arm_end_pose", qos);

    arm_clean_info_publisher_ = this->create_publisher<obstacle_dect_msgs::msg::ArmCleanInfo>("arm_clean_info", qos);

    arm_clean_update_publisher_ = this->create_publisher<obstacle_dect_msgs::msg::ArmCleanUpdate>("arm_clean_update", qos);

    actual_value_info_publisher_ = this->create_publisher<std_msgs::msg::Float32>("actual_value_info", qos);
    set_value_info_publisher_ = this->create_publisher<std_msgs::msg::Float32>("set_value_info", qos);
    
    roller_brush_control_publisher_ = this->create_publisher<std_msgs::msg::Bool>("roller_brush_control", qos);

    can_init();

    motor_init();

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    receive_thread_ = std::thread(&Motor_Control::ReceiveLoop, this);
    std::this_thread::sleep_for(std::chrono::seconds(1));

    robotic_arm_homing();
    std::this_thread::sleep_for(std::chrono::milliseconds(3000));

    control_timer_ = this->create_wall_timer(
		std::chrono::milliseconds(1000/control_freq_),
		std::bind(&Motor_Control::controlLoop, this));

    check_collision_thread_ = std::thread(&Motor_Control::check_collision_function, this);

    rotation_thread_ = std::thread(&Motor_Control::control_rotation_function, this);

    check_state_thread_ = std::thread(&Motor_Control::check_state_function, this);

    // // 1. 打开文件 (文件会保存在你运行 ros2 run 的目录下，通常是终端当前目录)
    // data_file_.open("data/robot_joint_data.csv", std::ios::out | std::ios::trunc);
    
    // // 2. 检查是否成功
    // if (data_file_.is_open()) {
    //     // 3. 写入表头 (CSV Header)
    //     // data_file_ << "theta3_deg,theta1_deg,theta2_deg,dot_theta1,dot_theta2,theta3_simple,theta1_simple,theta2_simple\n";
    //     data_file_ << "alpha, theta1_pos, theta2_pos, theta1_vel, theta2_vel\n";
    //     RCLCPP_INFO(this->get_logger(), "数据文件已创建: robot_joint_data.csv");
    // } else {
    //     RCLCPP_ERROR(this->get_logger(), "无法创建数据文件！");
    // }

    j1_filter_ = std::make_shared<MovingAverageFilter>(30);
    j2_filter_ = std::make_shared<MovingAverageFilter>(30);

    RCLCPP_INFO(this->get_logger(),"Control_timer_ initial success");
    RCLCPP_INFO(this->get_logger(),"The control of arm will be begining.......................");
}

Motor_Control::~Motor_Control()
{
    stopThread_ = true;
    
    disable(M1);
    disable(M2);
    acmemach_motor_->motor_disable(acme_motor_id, this->get_sender());
    acmemach_motor_->reset_mode_change(acme_motor_id, this->get_sender());
    // !!!
    // remember to reset the mode change of the motor when the node is destroyed, otherwise the motor will be in the last mode you set, and it might cause problems when you run other nodes that control the same motor, because they might expect the motor to be in a different mode, so please just remember to reset the mode change of the motor when you are done with it, or when your node is destroyed, otherwise you will have a hard time debugging and testing other nodes that use the same motor, and you will be very frustrated, so please just remember this important point.

    // if (data_file_.is_open()) {
    //     data_file_.close();
    //     RCLCPP_INFO(this->get_logger(), "数据文件已保存并关闭。");
    // }
}

bool Motor_Control::get_initial_state_from_topic(const std::string& topic_name, std::chrono::seconds timeout)
{
    std::atomic<bool> received(false);
    bool state = false;

    auto temp_sub = this->create_subscription<std_msgs::msg::Bool>(
        topic_name,
        rclcpp::QoS(1).reliable(), 
        [&](const std_msgs::msg::Bool::SharedPtr msg) {
            state = msg->data;
            received = true;
        });

    auto start_time = this->get_clock()->now();
    while (rclcpp::ok() && !received) {
        rclcpp::spin_some(this->get_node_base_interface());
        if (this->get_clock()->now() - start_time > timeout) {
            RCLCPP_WARN(this->get_logger(), "Timed out waiting for initial message on tipic '%s', using default value of false.", topic_name.c_str());
            break; 
        }
        std::this_thread::sleep_for(10ms);
    }
    return state;
}

void Motor_Control::roller_brush_control_function(bool positive_turn_on)
{
    std_msgs::msg::Bool msg;
    msg.data = positive_turn_on;
    roller_brush_control_publisher_->publish(msg);
}

void Motor_Control::autoModeCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
    if(ui_debug_){
        is_auto_mode_ = msg->data;
    }
    else{
        is_auto_mode_ = ui_auto_mode_;
    }

    // RCLCPP_INFO(this->get_logger(), "Auto mode set to: %d", is_auto_mode_);

    // is_auto_mode_ = msg->data;
}

void Motor_Control::arm_yaw_cmd_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
    arm_yaw_cmd_kp_ = -msg->data;   //change the sign
}

void Motor_Control::arm_pitch_cmd_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
    arm_pitch_cmd_kp_ = msg->data;
}

void Motor_Control::hollow_motor_left_cmd_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    is_hollow_motor_left_cmd_ = msg->data;
}

void Motor_Control::hollow_motor_right_cmd_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    is_hollow_motor_right_cmd_ = msg->data;
}

void Motor_Control::rader_ranging_callback(const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg)
{
    rader_dis_left = msg->left_obs_min_dist;
    rader_dis_right = msg->right_obs_min_dist;
    rader_angle_left = msg->left_angle_k;
    rader_angle_right = msg->right_angle_k;
    rader_dis_left_zero = msg->left_arm_min_dist;
    rader_dis_right_zero = msg->right_arm_min_dist;
}

void Motor_Control::car_operation_mode_callback(const std_msgs::msg::Int32::SharedPtr msg)
{
    car_operation_mode_ = msg->data;
    // if(car_operation_mode_last_ == 5 && (car_operation_mode_ != 0 && car_operation_mode_ != 5)){
    if(car_operation_mode_last_ == 5 && car_operation_mode_ != 5){
        rotation_counts_++;
        RCLCPP_INFO(this->get_logger(), "Car completed a rotation! Total rotations: %d", rotation_counts_);
    }
    car_operation_mode_last_ = car_operation_mode_;
    if(rotation_counts_ >= 5){
        rotation_counts_ = 0;
    }
}

void Motor_Control::arm_speed_gear_callback(const std_msgs::msg::Int32::SharedPtr msg)
{
    arm_speed_gear_ = msg->data;
}

// void Motor_Control::rotation_counts_cmd_callback(const std_msgs::msg::Bool::SharedPtr msg)
// {
//     bool cmd_msg = msg->data;
//     if(cmd_rotation_counts_last_ != cmd_msg){
//         // RCLCPP_INFO(this->get_logger(), "the cmd_rotation_counts_last_ is : %d, the cmd_rotation_counts_now_ is : %d", cmd_rotation_counts_last_, cmd_msg);
//         rotation_counts_++;
//         // RCLCPP_INFO(this->get_logger(), "botton is pressed! Total rotations: %d", rotation_counts_);
//     }
//     cmd_rotation_counts_last_ = cmd_msg;
// }

void Motor_Control::line_patrol_mode_cmd_callback(const std_msgs::msg::Int32::SharedPtr msg)
{
    cmd_line_patrol_mode_ = msg->data;
    if(cmd_line_patrol_mode_ == 1 || cmd_line_patrol_mode_ == 3){
        // RCLCPP_INFO(this->get_logger(), "Line patrol mode is ON");
        if(rotation_counts_ >= 4){
            rotation_counts_ = 0;
        }
    }
}

void Motor_Control::local_obstacle_avoidance_callback(const obstacle_dect_msgs::msg::LocalObstaclesInfo::SharedPtr msg)
{
    flag_local_obstacle_avoidance = msg->local_avoiding;
    local_througth_width = msg->local_througth_width;
    rtab_odom_x_obs_moment = msg->rtab_odom_x;
    // car_operation_mode_ = msg->data;
}

void Motor_Control::turn_info_callback(const obstacle_dect_msgs::msg::TurnInfo::SharedPtr msg)
{
    start_yaw_ = msg->start_yaw;
    is_turning_ = msg->is_turning;
    flag_end_turning_ = msg->received_turn;

    // if(flag_end_turning_){
    //     RCLCPP_INFO(this->get_logger(), "The car is ready to turn now........");
    // }

    if(is_turning_ && !is_turning_last_){
        init_rad_arm_ = angle_sample_joint1;
        imu_data_last_ = start_yaw_;        // rad
        cumulative_imu_delta_ = 0.0;
        last_safe_val_ = 0.0;
        RCLCPP_INFO(this->get_logger(), "The car is U_Turning..............");
        RCLCPP_INFO(this->get_logger(), "Initial angle of arm for U_Turn: %.3f", init_rad_arm_);
    }
    is_turning_last_ = is_turning_;
}

void Motor_Control::imu_data_current_callback(const std_msgs::msg::Float64::SharedPtr msg)
{
    imu_data_current_ = msg->data;
}

void Motor_Control::imu_rpy_data_current_callback(const geometry_msgs::msg::Vector3::SharedPtr msg)
{
    imu_rpy_rad_roll = msg->x;
    imu_rpy_rad_pitch = msg->y;
    imu_rpy_rad_yaw = msg->z;
}


void Motor_Control::car_clean_info_callback(const obstacle_dect_msgs::msg::CarCleanInfo::SharedPtr msg)
{

    car_move_status_ = msg->car_move_status;
    car_move_area_ = msg->car_move_mode;
    car_move_turn_ = msg->car_move_turn;
    car_init_state_ = msg->car_init_state;

    if(car_move_status_last_ && !car_move_status_){
        // RCLCPP_INFO(this->get_logger(), "Car cleaning finished!");
        flag_car_move_finish_ = true;
    }
    car_move_status_last_ = car_move_status_;
}

void Motor_Control::rtabmap_odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    if(flag_local_obstacle_avoidance){
        dis_odom_x_obstacle_ = std::abs(msg->pose.pose.position.x - rtab_odom_x_obs_moment);
    }
    else{
        dis_odom_x_obstacle_ = 0.0;
    }
}

void Motor_Control::robot_control_ui_callback(const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg)
{
    ui_debug_ = msg->debug;
    ui_re_measurement_ = msg->re_measurement;
    ui_auto_mode_ = msg->auto_mode;
    ui_pause_ = msg->pause;
    ui_confirm_remeasurement_ = msg->query_confirm;
    ui_clean_area_ = msg->clean_area;

    if(ui_auto_mode_){
        if(ui_re_measurement_ && !ui_re_measurement_last_ && !flag_remeasurement_once_){
            flag_remeasurement_once_ = true;
            flag_calculate_size = true;
        }
    }
    else{
        flag_remeasurement_once_ = false;
    }
    // RCLCPP_INFO(this->get_logger(), "flag_remeasurement_once_: %d", flag_remeasurement_once_);

    // RCLCPP_INFO(this->get_logger(), "UI auto mode: %d, re_measurement: %d", ui_auto_mode_, ui_re_measurement_);

    // if(!ui_auto_mode_){
    //     ui_auto_mode_ready_ = false;
    // }
    // else{
    //     if(!ui_auto_mode_ready_ && ui_re_measurement_ && !ui_re_measurement_last_){
    //         RCLCPP_INFO(this->get_logger(), "UI re-measurement requested.");
    //         arm_cleaning_status_ = {9, 9, 9, 9, 9};
    //         ui_auto_mode_ready_ = true;

    //         return;
    //     }

    //     if(ui_re_measurement_again_ && !ui_re_measurement_last_){
    //          ui_auto_mode_ready_ = true;
    //          ui_re_measurement_again_ = false;
    //     }
    // }
    
    // if(ui_auto_mode_ready_ && ui_re_measurement_ && !ui_re_measurement_last_){
    //     RCLCPP_INFO(this->get_logger(), "UI re-measurement requested.............");
    //     ui_re_measurement_again_ = true;
    //     return;
    // }
    
    // RCLCPP_INFO(this->get_logger(), "ui_auto_mode_ready_: %d", ui_auto_mode_ready_);

    ui_re_measurement_last_ = ui_re_measurement_;
}

void Motor_Control::motor_init() 
{
    p_v_position1 = 0.0f, p_v_position2 = 0.2f;
    p_v_velocity1 = 1.0f, p_v_velocity2 = 1.0f;
    p_v_velocity1_last = 0.0f, p_v_velocity2_last = 0.0f;
    // last_mode_ = Control_Mode::MIT_MODE;
    // last_mode_ = Control_Mode::POS_VEL_MODE;
    last_mode_ = Control_Mode::POS_FORCE_MODE;
    std::cout << "M1 constructed. Calling addMotor..." << std::endl;
    addMotor(&M1);
    std::cout << "addMotor ok. Calling enable..." << std::endl;
    disable(M1);
    std::cout << "enable ok." << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(20)); 
    // !!!!!!!!!!!!rememver to restart the motor after set zero position!!!!!!!!!!!!
    // !!!!!!!!!!!!or the motor will not work!!!!!!!!!!!!
    // set_zero_position(M1);
    std::cout << "set zero position ok." << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(20)); 
    switchControlMode(M1, last_mode_);
    std::this_thread::sleep_for(std::chrono::milliseconds(20)); 
    enable(M1);
    
    // save_motor_param(M1);
    // std::this_thread::sleep_for(std::chrono::milliseconds(100)); 
    
    std::cout << "M2 constructed. Calling addMotor..." << std::endl;
    addMotor(&M2);
    std::cout << "addMotor ok. Calling enable..." << std::endl;
    disable(M2);
    std::cout << "enable ok." << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(20)); 
    // set_zero_position(M2);
    std::cout << "set zero position ok." << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(20)); 
    switchControlMode(M2, last_mode_);
    std::this_thread::sleep_for(std::chrono::milliseconds(20)); 
    enable(M2);

    acmemach_motor_->motor_init(acme_motor_id, this->get_sender());  
}

void Motor_Control::robotic_arm_homing()
{
    control_pos_force(M1, 0.00,            0.2*100,0.03*10000);
    control_pos_force(M2, 25.0/180.0*M_PI, 0.2*100,0.06*10000);

    move_hollow_motor_up();
}

std::vector<CleanTask> Motor_Control::getSortedTasks(const std::vector<int8_t>& data) {
    std::vector<CleanTask> tasks;
    
    // 预分配空间（微小优化，避免多次扩容，因为最多2个）
    tasks.reserve(2);

    // 第一步：先处理高优先级的面 (下=1, 左=2, 右=3)
    // 只要不是 9，就加入任务列表
    for (int i = 1; i <= 3; ++i) {
        if (data[i] != 9) {
            tasks.push_back({i, (int)data[i]});
        }
    }

    // 第二步：最后处理最低优先级的面 (上=0)
    // 这样如果“上”存在，它一定会被追加到列表的末尾
    if (data[0] != 9) {
        tasks.push_back({0, (int)data[0]});
    }

    return tasks;
}

bool Motor_Control::auto_check_collision(float position_in, float velocity_in, float tau_in, 
                                         float pos_threshold, bool is_positive,
                                         std::chrono::milliseconds time_window)
{
    auto now = std::chrono::steady_clock::now();

    buffer_.push_back({position_in, velocity_in, tau_in, now});

    while(!buffer_.empty() && now - buffer_.front().ts > time_window) {
        buffer_.pop_front();
    }

    if(buffer_.size() < 2) return false; 

    float pos_min = buffer_.front().pos;
    float pos_max = buffer_.front().pos;
    float vel_max = std::abs(buffer_.front().vel);
    float torque_min = buffer_.front().torque;
    float torque_max = buffer_.front().torque;

    for(const auto &s : buffer_) {
        if(s.pos < pos_min) pos_min = s.pos;
        if(s.pos > pos_max) pos_max = s.pos;
        if(std::abs(s.vel) > vel_max) vel_max = std::abs(s.vel);
        if(s.torque < torque_min) torque_min = s.torque;
        if(s.torque > torque_max) torque_max = s.torque;
    }

    float pos_diff = pos_max - pos_min;
    float torque_diff = torque_max - torque_min;

    // RCLCPP_INFO(rclcpp::get_logger("MotorController"), "=== pos_max:%.3f, pos_min:%.3f, torque_min:%.3f.===", pos_min, pos_min, torque_min);
    // RCLCPP_INFO(rclcpp::get_logger("MotorController"), "=== pos_diff:%.3f, torque_diff:%.3f, vel_max:%.3f.===", pos_diff, torque_diff, vel_max);

    if(is_positive)
    {
        if(pos_min >= pos_threshold && pos_diff <= 0.02 && vel_max < 0.05) {
            return true;
        } else {
            return false;
        }
    }
    else
    {
        if(pos_min <= pos_threshold && pos_diff <= 0.02 && vel_max < 0.05) {
            return true;
        } else {
            return false;
        }
    }
}

bool Motor_Control::auto_check_collision_stop(std::deque<Sample> target_buffer, 
                                              float tau_threshold, std::chrono::milliseconds time_window)
{
    // RCLCPP_INFO(rclcpp::get_logger("MotorController"), "in auto_check_collision_stop........................");
    std::deque<Sample> local_buffer_copy;
    {
        std::lock_guard<std::mutex> lock(buffer_mutex_motor_data);

        auto now = std::chrono::steady_clock::now();
        while(!target_buffer.empty() && now - target_buffer.front().ts > time_window) {
            target_buffer.pop_front();
        }

        local_buffer_copy = target_buffer; 
    }

    if(local_buffer_copy.size() < 2) return false; 

    float pos_min = local_buffer_copy.front().pos;
    float pos_max = local_buffer_copy.front().pos;
    float vel_max = std::abs(local_buffer_copy.front().vel);
    float torque_min = local_buffer_copy.front().torque;
    float torque_max = local_buffer_copy.front().torque;

    for(const auto &s : local_buffer_copy) {
        if(s.pos < pos_min) pos_min = s.pos;
        if(s.pos > pos_max) pos_max = s.pos;
        if(std::abs(s.vel) > vel_max) vel_max = std::abs(s.vel);
        if(s.torque < torque_min) torque_min = s.torque;
        if(s.torque > torque_max) torque_max = s.torque;
    }

    float pos_diff = pos_max - pos_min;
    // float torque_diff = torque_max - torque_min;

    // RCLCPP_INFO(rclcpp::get_logger("MotorController"), "=== pos_min:%.3f, torque_min:%.3f.===", pos_min, torque_min);
    // RCLCPP_INFO(rclcpp::get_logger("MotorController"), "=== pos_diff:%.3f, torque_diff:%.3f, vel_max:%.3f.===", pos_diff, torque_diff, vel_max);

    if(pos_diff <= 0.03 && vel_max < 0.05 && std::abs(torque_min) >= tau_threshold) {
        return true;
    } else {
        return false;
    }
}

void Motor_Control::arm_init()
{
    //2025/8/21：机械臂初始化动作，机械臂上抬
    // control_pos_vel(M1, float pos, float vel);
    RCLCPP_INFO(this->get_logger(), "Initializing arm moving position...");

    RCLCPP_INFO(rclcpp::get_logger("MotorController"), "=== Start initializing the robotic arm and determine the torque and position thresholds ===");
    // 控制机械臂抬起
    desired_position1_ = 0.00;              desired_velocity1_ = 0.00*100;   desired_torque1_ = 0.040*10000;
    desired_position2_ = 60.0/180.0*M_PI;   desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.070*10000;

    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    std::chrono::milliseconds window(50);

    std::lock_guard<std::mutex> lock(mtx_calc_height_);
    while (rclcpp::ok() && is_auto_mode_)
    {
        // std::lock_guard<std::mutex> lock(mtx_);
        if(auto_check_collision(angle_sample_joint2, speed_sample_joint2, torque_sample_joint2, 0.3, true, window))
        {
            // RCLCPP_INFO(this->get_logger(), "Collision UP detected!");
            T2_up_set_auto = torque_sample_joint2;
            angle2_up_set_auto = angle_sample_joint2;
            // RCLCPP_INFO(rclcpp::get_logger("MotorController"), "=== The adaptive torque threshold T2_up_set_auto=%.3f, angle2_up_set_auto=%.3f ===", T2_up_set_auto, angle2_up_set_auto);
            break;
        }
        // RCLCPP_INFO(rclcpp::get_logger("MotorController"), "=== checking the collision....... ===");
        // RCLCPP_INFO(this->get_logger(), "Joint2 pos: %.3f, vel: %.3f, torque: %.3f", angle_sample_joint2, speed_sample_joint2, torque_sample_joint2);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // desired_position1_ = 0.00;   desired_velocity1_ = 0.00*100;   desired_torque1_ = 0.010*10000;
    // desired_position2_ = 0.70;   desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.060*10000;

    // control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    // control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::can_init()
{
    can_sender_ = std::make_shared<drivers::socketcan::SocketCanSender>();
    can_receiver_ = std::make_shared<drivers::socketcan::SocketCanReceiver>();
    
    RCLCPP_INFO(this->get_logger(), "Initializing CAN sender and receiver...");
    can_sender_ = std::make_shared<SocketCanSender>(
        "can1",     // can接口
        false,      // 启用can_fd
        CanId(      // 默认配置
            0x7FF,  // 默认ID
            0,      // 时间戳，0表示立即发送
            FrameType::DATA,        // 数据帧、遥控帧、错误帧
            StandardFrame_{})       // 标准格式、扩展格式
    );

    can_receiver_ = std::make_shared<SocketCanReceiver>(
        "can1",     // CAN 接口
        false       // 是否启用 CAN FD
    );

    // timer_sender_ = this->create_wall_timer(1s, std::bind(&Motor_Control::TimerCallback_Can_Sender, this));
    // timer_receiver_ = this->create_wall_timer(100ms, std::bind(&Motor_Control::TimerCallback_pollCan, this));
}

void Motor_Control::TimerCallback_Can_Sender()
{
    RCLCPP_INFO(this->get_logger(), "TimerCallback_Can_Sender....");

    unsigned char messages[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    can_sender_->send(
        messages,       // 数据内容
        CanId(
            0x100,      // CAN ID 
            0,          // 时间戳，0表示立即发送
            FrameType::DATA,        // 数据帧、遥控帧、错误帧
            StandardFrame_{}),      // 标准格式、扩展格式
        20ms            
    );
    // can_sender_->send(data_buf, CanId(id, 0, FrameType::DATA, StandardFrame_{}), 20ms);
}

void Motor_Control::TimerCallback_pollCan()
{
    try{
        uint8_t data[8];
        CanId can_id = can_receiver_->receive(data, std::chrono::nanoseconds(0));

        if (can_id.get() != 0) 
        {
            RCLCPP_INFO(this->get_logger(), "receive the data of can, CAN ID: 0x%03X, the data: %02X %02X %02X %02X %02X %02X %02X %02X",
                can_id.get(),
                data[0], data[1], data[2], data[3],
                data[4], data[5], data[6], data[7]);
        }
    }
    catch (const std::runtime_error &e){
        RCLCPP_DEBUG(this->get_logger(), "No CAN data available yet.");
    }
}

void Motor_Control::enable(const Motor& motor)
{
    control_cmd(motor.GetSlaveId(), 0xFC);
    usleep(100000);//100ms
    //this->receive(0x01);
}

void Motor_Control::refresh_motor_status(const Motor& motor)
{
    uint32_t id = 0x7FF;
    uint8_t can_low = motor.GetSlaveId() & 0xff; // id low 8 bit
    uint8_t can_high = (motor.GetSlaveId() >> 8) & 0xff; //id high 8 bit
    std::array<uint8_t, 8> data_buf = {can_low,can_high, 0xCC, 0x00, 0x00, 0x00, 0x00, 0x00};

    can_sender_->send(data_buf, CanId(id, 0, FrameType::DATA, StandardFrame_{}), 20ms);

    this->receive(motor.GetSlaveId());
}

void Motor_Control::disable(const Motor& motor) 
{
    control_cmd(motor.GetSlaveId(), 0xFD);
    usleep(100000);
    this->receive(motor.GetSlaveId());
}

void Motor_Control::set_zero_position(const Motor& motor)
{
    control_cmd(motor.GetSlaveId(), 0xFE);
    usleep(100000);
    //this->receive();
}

void Motor_Control::control_mit(Motor &DM_Motor, float kp, float kd, float q, float dq, float tau)
{
    // 位置、速度和扭矩采用线性映射的关系将浮点型数据转换成有符号的定点数据
    static auto float_to_uint = [](float x, float xmin, float xmax, uint8_t bits) -> uint16_t {
        float span = xmax - xmin;
        float data_norm = (x - xmin) / span;
        uint16_t data_uint = data_norm * ((1 << bits) - 1);
        return data_uint;
    };
    Motor_id id = DM_Motor.GetSlaveId();
    if(motors.find(id) == motors.end())
    {
        throw std::runtime_error("Motor_Control id not found");
    }
    auto& m = motors[id];
    uint16_t kp_uint = float_to_uint(kp, 0, 500, 12);
    uint16_t kd_uint = float_to_uint(kd, 0, 5, 12);
    Limit_param limit_param_cmd = m->get_limit_param();
    uint16_t q_uint = float_to_uint(q, -limit_param_cmd.Q_MAX, limit_param_cmd.Q_MAX, 16);
    uint16_t dq_uint = float_to_uint(dq, -limit_param_cmd.DQ_MAX,limit_param_cmd.DQ_MAX, 12);
    uint16_t tau_uint = float_to_uint(tau, -limit_param_cmd.TAU_MAX, limit_param_cmd.TAU_MAX, 12);

    std::array<uint8_t, 8> data_buf{};
    data_buf[0] = (q_uint >> 8) & 0xff;
    data_buf[1] = q_uint & 0xff;
    data_buf[2] = dq_uint >> 4;
    data_buf[3] = ((dq_uint & 0xf) << 4) | ((kp_uint >> 8) & 0xf);
    data_buf[4] = kp_uint & 0xff;
    data_buf[5] = kd_uint >> 4;
    data_buf[6] = ((kd_uint & 0xf) << 4) | ((tau_uint >> 8) & 0xf);
    data_buf[7] = tau_uint & 0xff;

    can_sender_->send(data_buf, CanId(id, 0, FrameType::DATA, StandardFrame_{}), 20ms);
}

void Motor_Control::control_pos_vel(Motor &DM_Motor,float pos,float vel)
{
    Motor_id id = DM_Motor.GetSlaveId();
    if(motors.find(id) == motors.end())
    {
        throw std::runtime_error("POS_VEL ERROR : Motor_Control id not found");
    }
    std::array<uint8_t, 8> data_buf{};
    memcpy(data_buf.data(), &pos, sizeof(float));
    memcpy(data_buf.data() + 4, &vel, sizeof(float));
    id += POS_MODE;
    can_sender_->send(data_buf, CanId(id, 0, FrameType::DATA, StandardFrame_{}), 20ms);
}

void Motor_Control::control_vel(Motor &DM_Motor,float vel)
{
    Motor_id id =DM_Motor.GetSlaveId();
    if(motors.find(id) == motors.end())
    {
        throw std::runtime_error("VEL ERROR : id not found");
    }
    std::array<uint8_t, 8> data_buf = {0};
    memcpy(data_buf.data(), &vel, sizeof(float));
    id=id+SPEED_MODE;
    send_data.modify(id, data_buf.data());
    serial_->send((uint8_t*)&send_data, sizeof(can_send_frame));
}

void Motor_Control::control_pos_force(Motor &DM_Motor,float pos, uint16_t vel, uint16_t i)
{
    Motor_id id =DM_Motor.GetSlaveId();
    if(motors.find(id) == motors.end())
    {
        throw std::runtime_error("pos_force ERROR : Motor_Control id not found");
    }
    std::array<uint8_t, 8> data_buf{};
    memcpy(data_buf.data(), &pos, sizeof(float));
    memcpy(data_buf.data() + 4, &vel, sizeof(uint16_t));
    memcpy(data_buf.data() + 6, &i, sizeof(uint16_t));
    id=id+POSI_MODE;
    can_sender_->send(data_buf, CanId(id, 0, FrameType::DATA, StandardFrame_{}), 20ms);
}

void Motor_Control::receive(uint8_t can_id)
{
    /*if(CMD == 0x11 && frameEnd == 0x55) // receive success
    {*/
        static auto uint_to_float = [](uint16_t x, float xmin, float xmax, uint8_t bits) -> float {
            float span = xmax - xmin;
            float data_norm = float(x) / ((1 << bits) - 1);
            float data = data_norm * span + xmin;
            return data;
        };

        Receive_Once(can_id);

        auto & data = can_data_frame;

        uint16_t q_uint = (uint16_t(data[1]) << 8) | data[2];
        uint16_t dq_uint = (uint16_t(data[3]) << 4) | (data[4] >> 4);
        uint16_t tau_uint = (uint16_t(data[4] & 0xf) << 8) | data[5];
        if(can_id != 0x00)   //make sure the motor id is not 0x00
        {
            if(motors.find(can_id) == motors.end())
            {
                return;
            }

            auto m = motors[can_id];
            Limit_param limit_param_receive = m->get_limit_param();
            float receive_q = uint_to_float(q_uint, -limit_param_receive.Q_MAX, limit_param_receive.Q_MAX, 16);
            float receive_dq = uint_to_float(dq_uint, -limit_param_receive.DQ_MAX, limit_param_receive.DQ_MAX, 12);
            float receive_tau = uint_to_float(tau_uint, -limit_param_receive.TAU_MAX, limit_param_receive.TAU_MAX, 12);
            if (fabs(receive_q) >= limit_param_receive.Q_MAX ||
                fabs(receive_dq) >= limit_param_receive.DQ_MAX ||
                fabs(receive_tau) >= limit_param_receive.TAU_MAX)
                return; 
            
            m->receive_data(receive_q, receive_dq, receive_tau);
            // std::cout<<"motor111--- POS:"<<receive_q<<" VEL:"<<receive_dq<<" CUR:"<<receive_tau<<std::endl;
        }
        else //why the user set the masterid as 0x00 ???
        {
            uint32_t slaveID = data[0] & 0x0f;
            if(motors.find(slaveID) == motors.end())
            {
                return;
            }
            auto m = motors[slaveID];
            Limit_param limit_param_receive = m->get_limit_param();
            float receive_q = uint_to_float(q_uint, -limit_param_receive.Q_MAX, limit_param_receive.Q_MAX, 16);
            float receive_dq = uint_to_float(dq_uint, -limit_param_receive.DQ_MAX, limit_param_receive.DQ_MAX, 12);
            float receive_tau = uint_to_float(tau_uint, -limit_param_receive.TAU_MAX, limit_param_receive.TAU_MAX, 12);
            if (fabs(receive_q) >= limit_param_receive.Q_MAX ||
                fabs(receive_dq) >= limit_param_receive.DQ_MAX ||
                fabs(receive_tau) >= limit_param_receive.TAU_MAX)
                return; 

            m->receive_data(receive_q, receive_dq, receive_tau);
            // std::cout<<"motor2222--- POS:"<<receive_q<<" VEL:"<<receive_dq<<" CUR:"<<receive_tau<<std::endl;
        }
        return;
    /*}
    else if (CMD == 0x01) // receive fail
    {
        
    }
    else if (CMD == 0x02) // send fail
    {
        
    }
    else if (CMD == 0x03) // send success
    {
        
    }
    else if (CMD == 0xEE) // communication error
    {
        
    }*/
}

void Motor_Control::receive_param()
{
    serial_->recv((uint8_t*)&receive_data, 0xAA, sizeof(CAN_Receive_Frame));

    if(receive_data.CMD == 0x11 && receive_data.frameEnd == 0x55) // receive success
    {
        auto & data = receive_data.canData;
        if(data[2]==0x33 or data[2]==0x55)
        {
            uint32_t slaveID = (uint32_t(data[1]) << 8) | data[0];
            uint8_t RID = data[3];
            if (motors.find(slaveID) == motors.end())
            {
                //can not found motor id
                return;
            }
            if(is_in_ranges(RID))
            {
                uint32_t data_uint32 = (uint32_t(data[7]) << 24) | (uint32_t(data[6]) << 16) | (uint32_t(data[5]) << 8) | data[4];
                motors[slaveID]->set_param(RID, data_uint32);
            }
            else
            {
                float data_float = uint8_to_float(data + 4);
                motors[slaveID]->set_param(RID, data_float);
            }
        }
        return ;
    }
}

void Motor_Control::addMotor(Motor *DM_Motor)
{
    motors.insert({DM_Motor->GetSlaveId(), DM_Motor});
    if (DM_Motor->GetMasterId() != 0)
    {
        motors.insert({DM_Motor->GetMasterId(), DM_Motor});
    }
}

float Motor_Control::read_motor_param(Motor &DM_Motor,uint8_t RID)
{
    uint32_t id = DM_Motor.GetSlaveId();
    uint8_t can_low = id & 0xff;
    uint8_t can_high = (id >> 8) & 0xff;
    std::array<uint8_t, 8> data_buf{can_low, can_high, 0x33, RID, 0x00, 0x00, 0x00, 0x00};
    send_data.modify(0x7FF, data_buf.data());
    serial_->send((uint8_t*)&send_data, sizeof(can_send_frame));
    for(uint8_t i =0;i<max_retries;i++)
    {
        usleep(retry_interval);
        receive_param();
        if (motors[DM_Motor.GetSlaveId()]->is_have_param(RID))
        {
            if (is_in_ranges(RID))
            {
                return float(motors[DM_Motor.GetSlaveId()]->get_param_as_uint32(RID));
            }
            else
            {
                return motors[DM_Motor.GetSlaveId()]->get_param_as_float(RID);
            }
        }
    }

    return 0;
}

bool Motor_Control::switchControlMode(Motor &DM_Motor,Control_Mode mode)
{
    uint8_t write_data[4]={(uint8_t)mode, 0x00, 0x00, 0x00};
    uint8_t RID = 10;
    write_motor_param(DM_Motor,RID,write_data);
    if (motors.find(DM_Motor.GetSlaveId()) == motors.end())
    {
        return false;
    }
    // for(uint8_t i =0;i<max_retries;i++)
    // {
    //     usleep(retry_interval);
    //     receive_param();
    //     if (motors[DM_Motor.GetSlaveId()]->is_have_param(RID))
    //     {
    //         return motors[DM_Motor.GetSlaveId()]->get_param_as_uint32(RID) == mode;
    //     }
    // }
    // return false;
    return true;
}

bool Motor_Control::change_motor_param(Motor &DM_Motor,uint8_t RID,float data)
{
    if(is_in_ranges(RID)) {
        //居然传进来的是整型的范围 救一下
        uint32_t data_uint32 = float_to_uint32(data);
        uint8_t *data_uint8;
        data_uint8=(uint8_t*)&data_uint32;
        write_motor_param(DM_Motor,RID,data_uint8);
    }
    else
    {
        //is float
        uint8_t *data_uint8;
        data_uint8=(uint8_t*)&data;
        write_motor_param(DM_Motor,RID,data_uint8);
    }
    if (motors.find(DM_Motor.GetSlaveId()) == motors.end())
    {
        return false;
    }
    for(uint8_t i =0;i<max_retries;i++)
    {
        usleep(retry_interval);
        receive_param();
        if (motors[DM_Motor.GetSlaveId()]->is_have_param(RID))
        {
            if (is_in_ranges(RID))
            {
                return motors[DM_Motor.GetSlaveId()]->get_param_as_uint32(RID) == float_to_uint32(data);
            }
            else
            {
                return fabsf(motors[DM_Motor.GetSlaveId()]->get_param_as_float(RID) - data)<0.1f;
            }
        }
    }
    return false;
}

void Motor_Control::save_motor_param(Motor &DM_Motor)
{
    disable(DM_Motor);
    uint32_t id = DM_Motor.GetSlaveId();
    uint8_t id_low = id & 0xff;
    uint8_t id_high = (id >> 8) & 0xff;
    std::array<uint8_t, 8> data_buf{id_low, id_high, 0xAA, 0x01, 0x00, 0x00, 0x00, 0x00};
    can_sender_->send(data_buf, CanId(id, 0, FrameType::DATA, StandardFrame_{}), 20ms);
    usleep(100000);//100ms wait for save
}

void Motor_Control::changeMotorLimit(Motor &DM_Motor,float P_MAX,float Q_MAX,float T_MAX)
{
    limit_param[DM_Motor.GetMotorType()]={P_MAX,Q_MAX,T_MAX};
}

void Motor_Control::control_cmd(Motor_id id , uint8_t cmd)
{
    std::array<uint8_t, 8> data_buf = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, cmd};

    can_sender_->send(data_buf, CanId(id, 0, FrameType::DATA, StandardFrame_{}), 20ms);
}

void Motor_Control::write_motor_param(Motor &DM_Motor,uint8_t RID,const uint8_t data[4])
{
    uint32_t id = DM_Motor.GetSlaveId();
    uint8_t can_low = id & 0xff;
    uint8_t can_high = (id >> 8) & 0xff;
    std::array<uint8_t, 8> data_buf{can_low, can_high, 0x55, RID, 0x00, 0x00, 0x00, 0x00};
    data_buf[4] = data[0];
    data_buf[5] = data[1];
    data_buf[6] = data[2];
    data_buf[7] = data[3];

    can_sender_->send(data_buf, CanId(0X7FF, 0, FrameType::DATA, StandardFrame_{}), 20ms);
}

void Motor_Control::ReceiveLoop()
{
    const size_t MAX_BUFFER_SIZE = 500; 
    // float angle_hollow_motor_zero = 110.0f;
    // float angle_hollow_motor_zero = 234.0f;
    // float angle_hollow_motor_zero = 215.8f;
    // float angle_hollow_motor_zero = 1.77f;        //big brush
    float angle_hollow_motor_zero = 67.45f;        //big brush, change the hollow
    // std::this_thread::sleep_for(std::chrono::milliseconds(200)); 

    while (!stopThread_)
    {
        counter_thread ++;
        {
            // 该部分耗时接近5ms
            std::lock_guard<std::mutex> lock(mtx_);
            refresh_motor_status(M1);
            refresh_motor_status(M2);

            // motor1 状态
            torque_sample_joint1 = M1.Get_tau();
            speed_sample_joint1  = M1.Get_Velocity();
            angle_sample_joint1  = M1.Get_Position();

            // motor2 状态
            torque_sample_joint2 = M2.Get_tau();
            speed_sample_joint2  = M2.Get_Velocity();
            angle_sample_joint2  = M2.Get_Position();

            speed_sample_joint1 = j1_vel_filter_.update(speed_sample_joint1);

            if(counter_thread < 2){
                continue; 
            }
            else{
                if(std::abs(angle_sample_joint1 - angle_sample_joint1_last) > 2.0){
                    angle_sample_joint1 = angle_sample_joint1_last;
                }
                if(std::abs(angle_sample_joint2 - angle_sample_joint2_last) > 2.0){
                    angle_sample_joint2 = angle_sample_joint2_last;
                }
            }
            angle_sample_joint1_last = angle_sample_joint1;
            angle_sample_joint2_last = angle_sample_joint2;
        }

        Sample new_state_M1 = {angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, std::chrono::steady_clock::now() };
        Sample new_state_M2 = {angle_sample_joint2, speed_sample_joint2, torque_sample_joint2, std::chrono::steady_clock::now() };

        {
            std::lock_guard<std::mutex> lock(buffer_mutex_motor_data);
            if (shared_buffer_M1_.size() >= MAX_BUFFER_SIZE) {
                shared_buffer_M1_.pop_front(); 
            }
            if (shared_buffer_M2_.size() >= MAX_BUFFER_SIZE) {
                shared_buffer_M2_.pop_front(); 
            }
            
            shared_buffer_M1_.push_back(new_state_M1);
            shared_buffer_M2_.push_back(new_state_M2);
        }

        acmemach_motor_->motor_parameters_analysis(hollow_motor_abs_pos, acme_motor_id, this->get_sender(), this->get_receiver());
        hollow_motor_abs_pos = fmodf(hollow_motor_abs_pos - angle_hollow_motor_zero + 360.0, 360.0f);
        // hollow_motor_abs_pos = fmodf(hollow_motor_abs_pos - 133.0 + 360.0, 360.0f);

        auto msg = sensor_msgs::msg::JointState();
        msg.header.stamp = this->get_clock()->now();

        float Angle_joint1_calc = angle_sample_joint1 * 180.0 / M_PI;
        float Angle_joint2_calc = angle_sample_joint2 * 180.0 / M_PI;
        msg.name = {"joint1", "joint2", "joint3"};
        msg.position = {Angle_joint1_calc, Angle_joint2_calc, hollow_motor_abs_pos};
        msg.velocity = {speed_sample_joint1, speed_sample_joint2, 0.0};
        msg.effort = {torque_sample_joint1, torque_sample_joint2, 0.0};

        joint_msg_publisher_->publish(msg);

        if(std::abs(Angle_joint1_calc) > 90.0)
            flag_arm_postive_ = true;
        else
            flag_arm_postive_ = false;

        if(std::abs(Angle_joint1_calc) >= (180.0-1.0))
            flag_arm_should_move_ = false;
        else
            flag_arm_should_move_ = true;

        // RCLCPP_INFO(this->get_logger(),
        //     ".............................................................................");

        // store_torque_data(torque_sample_joint1, torque_sample_joint2, angle_sample_joint1, angle_sample_joint2, speed_sample_joint1, speed_sample_joint2);
        // if (data_file_.is_open()) {
        //     data_file_ << angle_sample_joint1 << "," 
        //             << angle_sample_joint2 << "," 
        //             << hollow_motor_abs_pos / 180.0 * M_PI << "\n";
        // }

        std::this_thread::sleep_for(std::chrono::milliseconds(1000/receive_freq_)); 
    }
}

void Motor_Control::Receive_Once(uint8_t expected_id)
{
    try {
        while (!stopThread_) {
            can_id_recv = can_receiver_->receive(can_data_frame, 1ms); 
            auto current_id = can_id_recv.get(); 

            if (can_id_recv.get() != static_cast<unsigned int>(expected_id + 10)) { 
                RCLCPP_DEBUG(this->get_logger(), "Ignored frame with ID 0x%X, waiting for ID 0x%X", 
                current_id, expected_id); 
                continue; 
            }
        }

        //can_id_recv = can_receiver_->receive(can_data_frame, 10ms);  // 超时抛异常

        RCLCPP_INFO(this->get_logger(), "Received CAN frame data:");
        RCLCPP_INFO(
            this->get_logger(),
            "ID: 0x%X, Extended: %s, Frame Type: %d, Data Length: %u",
            can_id_recv.get(),
            can_id_recv.is_extended() ? "yes" : "no",
            static_cast<int>(can_id_recv.frame_type()),
            can_id_recv.length()
        );

        std::ostringstream oss;
        for (uint32_t i = 0; i < can_id_recv.length(); i++) {
            oss << " 0x" << std::hex << static_cast<int>(can_data_frame[i]);
        }
        RCLCPP_INFO(this->get_logger(), "Data Bytes:%s", oss.str().c_str());
    } catch (const SocketCanTimeout& e) {
        RCLCPP_DEBUG(this->get_logger(), "timeout");
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "rece err: %s", e.what());
    }
}

void Motor_Control::check_collision_function()
{
    auto arm_move_state_msg = std_msgs::msg::Int8();
    arm_move_state_msg.data = 0;
    auto arm_clean_msg = std_msgs::msg::Bool();
    arm_clean_msg.data = flag_arm_clean_status;

    int16_t test_time = 0;

    int time_count = 0;

    while (!stopThread_)
    {
        time_count++;

        test_time++;
        if(test_time > 200)
            test_time = 0;
        
        // arm_clean_msg.data = true;
        if(is_auto_mode_){
            // RCLCPP_INFO(this->get_logger(), "The arm is in the auto mode.");
            //该部分消耗20ms左右
            std::lock_guard<std::mutex> lock(mtx_);
            std::chrono::milliseconds window(20);
            // up
            float M2_angle_up_threshold = 0.6; 
            // left
            float M1_angle_left_threshold = 0.40; 
            float rad_up_now = 0.0;
            float length_arm_xz = 0.0;
            // down 
            float M2_angle_down_threshold = 0.8; 
            // right
            float M1_angle_right_threshold = 0.00;
            // rightup
            float M2_angle_rightup_threshold = 0.00;
            // upleft
            // float M1_angle_upleft_threshold = 0.00;
            float tau_threshold_min = 3.0;
            float tau_threshold_max = 5.0;

            float angle_joint1_abs = 0.0;

            if(car_operation_mode_ == 0 || car_operation_mode_ == 1 || car_operation_mode_ == 2 || car_operation_mode_ == 3 || car_operation_mode_ == 5){
                // RCLCPP_INFO(this->get_logger(), "The arm is in the operation mode.");
                switch (current_state_){
                    case MoveState::CHECKING:
                        // RCLCPP_INFO(this->get_logger(), "The arm is checking the car move state......");
                        // change the arm move state according to the car move state
                        if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
                            arm_clean_area_set_ = ARM_MOVE_LEFT_KEEP;
                        }
                        else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
                            arm_clean_area_set_ = ARM_MOVE_RIGHT_KEEP;
                        }
                        else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
                            arm_clean_area_set_ = ARM_MOVE_MIDDLE;
                        }
                        else if(car_move_area_ == Car_Move_State_Back::CAR_NOTHING){    
                            arm_clean_area_set_ = NOTHING;
                        }
                        else{
                            arm_clean_area_set_ = NOTHING;
                        }
                        // RCLCPP_INFO(this->get_logger(), "Current car_move_area_ : %d, arm move state: %d", car_move_area_, arm_clean_area_set_);
                        flag_arm_clean_status = false;
                        local_obstacle_count = 0;
                        flag_arm_restore_init_ = false;
                        
                        // ui_clean_area_.data = {1, 1, 9, 9};

                        arm_cleaning_status_.data = {9, 9, 9, 9, 9};
                        clean_task_result_ = getSortedTasks(ui_clean_area_.data);
                        if (!clean_task_result_.empty()) {
                            // RCLCPP_INFO(this->get_logger(), "Cleaning tasks available:");
                            // task_status_ = 2; // working
                        } else {
                            task_status_ = 1;
                            // RCLCPP_INFO(this->get_logger(), "No cleaning tasks available.");
                        }
                        // std::cout << "--- 执行顺序 ---" << std::endl;
                        // for (const auto& task : clean_task_result_) {
                        //     std::string name = (task.face_id == 0) ? "上 (Top)" : "其他 (Bottom/Left/Right)";
                        //     std::cout << "执行面: " << task.face_id << " [" << name << "]"
                        //             << " | 模式: " << task.mode_val << std::endl;
                        // }

                        if(rotation_counts_ == 0){
                            if(cmd_line_patrol_mode_ == 1){
                                arm_clean_single_side_ = ARM_CLEAN_LEFT_SIDE;
                            }
                            else if(cmd_line_patrol_mode_ == 3){
                                arm_clean_single_side_ = ARM_CLEAN_RIGHT_SIDE;
                            }
                            else{
                                arm_clean_single_side_ = ARM_CLEAN_NOTHING_SIDE;
                            }
                        }
                        else if(rotation_counts_ == 1){
                            arm_clean_single_side_ = ARM_CLEAN_FLOOR_SIDE;
                        }
                        else if(rotation_counts_ == 2){
                            arm_clean_single_side_ = ARM_CLEAN_GROUND_SIDE;
                        }
                        else{
                            arm_clean_single_side_ = ARM_CLEAN_NOTHING_SIDE;
                        }

                        // // for test
                        // rotation_counts_ = 2;
                        if(rotation_counts_ != 0 && rotation_counts_ % 2 == 0){
                            task_status_ = 4;
                            RCLCPP_INFO(this->get_logger(), "The clean task is finishing. waiting for next time.");
                            break;
                        }

                        // the U_turn mode 
                        if(car_operation_mode_ == 5 && is_turning_){
                            current_state_ = MoveState::U_TURN;
                        }
                        else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT || car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT || car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE
                                && flag_trajectory_tracking && flag_car_move_finish_ && !car_move_status_
                                && !flag_arm_clean_status){
                            // if(rotation_counts_ == 0){
                            //     if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
                            //         current_state_ = MoveState::GO_RIGHT_DOWN;
                            //     }
                            //     else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
                            //         current_state_ = MoveState::GO_LEFT_DOWN_LEFT;
                            //     }  
                            //     else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
                            //         current_state_ = MoveState::GO_RIGHT_DOWN;
                            //     }
                            // }
                            // else if(rotation_counts_ == 1){
                            //     if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
                            //         current_state_ = MoveState::GO_FLOOR;
                            //     }
                            //     else{
                            //         current_state_ = MoveState::GO_FLOOR_RIGHT;
                            //     }
                            // }
                            // else if(rotation_counts_ == 2){
                            //     current_state_ = MoveState::GO_LEFT_DOWN;
                            // }
                            // else if(rotation_counts_ == 3){
                            //     current_state_ = MoveState::KEEP_STAY;
                            //     flag_arm_clean_status = true;
                            //     angle_sample_joint1_now = angle_sample_joint1;
                            //     angle_sample_joint2_now = angle_sample_joint2;
                            // }
                            // else if(rotation_counts_ == 4){
                            //     if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
                            //         current_state_ = MoveState::GO_LEFT_DOWN_LEFT;
                            //     }
                            //     else{
                            //         current_state_ = MoveState::CHECKING;
                            //     }
                            //     // current_state_ = MoveState::GO_LEFT_DOWN_LEFT;
                            // }
                            // else if(rotation_counts_ == 5){
                            //     current_state_ = MoveState::CHECKING;
                            //     rotation_counts_ = 0;
                            // }
                            // else{
                            //     current_state_ = MoveState::CHECKING;
                            //     // rotation_counts_ = 0;
                            // }

                            
                            if(clean_task_result_[0].face_id != 0){
                                if(rotation_counts_ == 0){
                                    if(clean_task_result_[0].face_id == 1){
                                        current_state_ = MoveState::GO_LEFT_DOWN;   // down
                                        arm_cleaning_status_.data = {9, 1, 9, 9, 7};    // waiting for clean
                                    }
                                    else if(clean_task_result_[0].face_id == 2){
                                        current_state_ = MoveState::GO_RIGHT_DOWN;  // left
                                        arm_cleaning_status_.data = {9, 9, 1, 9, 7};    // waiting for clean
                                    }
                                    else if(clean_task_result_[0].face_id == 3){
                                        current_state_ = MoveState::GO_LEFT_DOWN_LEFT;  //right
                                        arm_cleaning_status_.data = {9, 9, 9, 1, 7};    // waiting for clean
                                    }
                                }
                                else if(rotation_counts_ == 1){
                                // else{
                                    if(clean_task_result_.size() == 2){
                                        if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
                                            current_state_ = MoveState::GO_FLOOR;       // up
                                            arm_cleaning_status_.data = {1, 9, 9, 9, 7};    // waiting for clean
                                        }
                                        else{
                                            current_state_ = MoveState::GO_FLOOR_RIGHT;     // up
                                            arm_cleaning_status_.data = {1, 9, 9, 9, 7};    // waiting for clean
                                        }
                                    }
                                    else if(clean_task_result_.size() == 1){
                                        current_state_ = MoveState::KEEP_STAY;
                                        flag_arm_clean_status = true;
                                        angle_sample_joint1_now = angle_sample_joint1;
                                        angle_sample_joint2_now = angle_sample_joint2;
                                        arm_cleaning_status_.data = {9, 9, 9, 9, 9};
                                    }
                                }
                            }
                            else if(clean_task_result_[0].face_id == 0){  
                                if(rotation_counts_ == 0){
                                    if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
                                        current_state_ = MoveState::GO_FLOOR;
                                        arm_cleaning_status_.data = {1, 9, 9, 9, 7};    // waiting for clean
                                    }
                                    else{
                                        current_state_ = MoveState::GO_FLOOR_RIGHT;
                                        arm_cleaning_status_.data = {1, 9, 9, 9, 7};    // waiting for clean
                                    }
                                }
                                else if(rotation_counts_ == 1){
                                    current_state_ = MoveState::KEEP_STAY;
                                    flag_arm_clean_status = true;
                                    angle_sample_joint1_now = angle_sample_joint1;
                                    angle_sample_joint2_now = angle_sample_joint2;
                                }
                            }
                            task_status_ = 2; // working
                            
                            flag_hollow_motor_rotation = true;
                        }
                        else{
                            current_state_ = MoveState::CHECKING;
                            task_status_ = 1;   //waitting for working 
                            std::this_thread::sleep_for(std::chrono::milliseconds(1000/control_freq_));
                        }
                        break;

                    case MoveState::GO_LEFT_DOWN:
                        arm_cleaning_status_.data = {9, 1, 9, 9, 5};    //cleaing 
                        task_status_ = 2;
                        M2_angle_down_threshold = 5.0/180.0*M_PI; // 5 degree
                        if (auto_check_collision(angle_sample_joint2, speed_sample_joint2, torque_sample_joint2, 
                                            M2_angle_down_threshold, false, window)) {
                            current_state_ = MoveState::LEFT_DOWN_RIGHT;
                            flag_arm_clean_status = true;
                        } else {
                            current_state_ = MoveState::GO_LEFT_DOWN;
                        }
                        break;

                    case MoveState::GO_RIGHT_DOWN:
                        arm_cleaning_status_.data = {9, 9, 1, 9, 5};
                        task_status_ = 2;
                        M1_angle_left_threshold = -0.10;
                        if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                            M1_angle_left_threshold, false, window)) {
                            current_state_ = MoveState::RIGHT_DOWN_FLOOR_UP;
                            roll_last = hollow_motor_abs_pos;
                            flag_arm_clean_status = true;
                            is_initialized_ = false;
                        } else {
                            current_state_ = MoveState::GO_RIGHT_DOWN;
                        }
                        break;

                    case MoveState::GO_FLOOR:
                        arm_cleaning_status_.data = {1, 9, 9, 9, 5};    //cleaing 
                        task_status_ = 2;
                        M2_angle_up_threshold = angle2_up_set_auto - 10.0/180.0*M_PI;
                        if (auto_check_collision(angle_sample_joint2, speed_sample_joint2, torque_sample_joint2, 
                                            M2_angle_up_threshold, true, window)) {
                            current_state_ = MoveState::FLOOR_LEFT;
                            flag_arm_clean_status = true;
                        } else {
                            current_state_ = MoveState::GO_FLOOR;
                        }
                        break;

                    case MoveState::GO_FLOOR_RIGHT:
                        arm_cleaning_status_.data = {1, 9, 9, 9, 5};    //cleaing 
                        task_status_ = 2;
                        M2_angle_up_threshold = 25.0/180.0*M_PI; // 25 degree
                        if (auto_check_collision(angle_sample_joint2, speed_sample_joint2, torque_sample_joint2, 
                                            M2_angle_up_threshold, true, window)) {
                            current_state_ = MoveState::FLOOR_LEFT_RIGHT;
                            flag_arm_clean_status = true;
                        } else {
                            current_state_ = MoveState::GO_FLOOR_RIGHT;
                        }
                        break;

                    case MoveState::GO_LEFT_DOWN_LEFT:
                        arm_cleaning_status_.data = {9, 9, 9, 1, 5};    //cleaing 
                        task_status_ = 2;
                        M1_angle_right_threshold = 0.10;
                        if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                            M1_angle_right_threshold, true, window)) {
                            current_state_ = MoveState::LEFT_DOWN_FLOOR_UP;
                            flag_arm_clean_status = true;
                        } else {
                            current_state_ = MoveState::GO_LEFT_DOWN_LEFT;
                        }
                        break;


                    case MoveState::LEFT_DOWN_RIGHT:
                        last_state_ = MoveState::LEFT_DOWN_RIGHT;
                        task_status_ = 2;
                        if(car_operation_mode_ != 0 && flag_end_turning_ == false){
                            if (car_move_status_ && !car_move_turn_){
                                // RCLCPP_INFO(this->get_logger(), "The arm is moving right to clean......");
                                // if(flag_local_obstacle_avoidance){
                                //     local_obstacle_count++;
                                // }
                                if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
                                    if((angle_sample_joint1 > (arm_angle_keep_limit_lidar - 0.02)) || 
                                        (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, arm_angle_keep_limit_lidar-0.10, true, window))){
                                        current_state_ = MoveState::RIGHT_DOWN_LEFT;
                                    }
                                    else{
                                        if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*15)){
                                            current_state_ = MoveState::STUCK;
                                            flag_stuck = true;
                                            last_state_ = MoveState::LEFT_DOWN_RIGHT;
                                            arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_DOWN_LEFT_RIGHT;
                                            RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                        }
                                        else {
                                            current_state_ = MoveState::LEFT_DOWN_RIGHT;
                                        }
                                    } 
                                }
                                else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
                                    if(angle_sample_joint1 < (arm_angle_keep_limit_lidar + 0.02) ||
                                        (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, arm_angle_keep_limit_lidar+0.10, false, window))){
                                        current_state_ = MoveState::RIGHT_DOWN_LEFT;
                                    }
                                    else{
                                        if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*15)){
                                            current_state_ = MoveState::STUCK;
                                            flag_stuck = true;
                                            arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_DOWN_RIGHT_LEFT;
                                            RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                        }
                                        else {
                                            current_state_ = MoveState::LEFT_DOWN_RIGHT;
                                        }
                                    } 
                                }
                                else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
                                    M1_angle_left_threshold = 20.0/180.0*M_PI;
                                    if(auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, M1_angle_left_threshold, true, window)){
                                        current_state_ = MoveState::RIGHT_DOWN_LEFT;
                                    }
                                    else{
                                        if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*15)){
                                            current_state_ = MoveState::STUCK;
                                            flag_stuck = true;

                                            arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_DOWN_LEFT_RIGHT;
                                            RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                        }
                                        else {
                                            current_state_ = MoveState::LEFT_DOWN_RIGHT;
                                        }
                                    } 
                                }
                            }
                            else{
                                current_state_ = MoveState::STOP;
                                
                            }
                        }
                        else{
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        break;

                    case MoveState::RIGHT_DOWN_LEFT:
                        last_state_ = MoveState::RIGHT_DOWN_LEFT;
                        task_status_ = 2;
                        if(car_operation_mode_ != 0 && flag_end_turning_ == false){
                            if (car_move_status_ && !car_move_turn_){
                                // RCLCPP_INFO(this->get_logger(), "The arm is moving left to clean......");
                                if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
                                    // M1_angle_left_threshold = 0.05;
                                    M1_angle_left_threshold = -(asin(rader_dis_left/arm_length_) + (rader_angle_left/180.0*M_PI)) + 3.0/180.0*M_PI;
                                    // RCLCPP_INFO(this->get_logger(), "M1_angle_left_threshold: %f", M1_angle_left_threshold*180.0/M_PI);
                                    if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                                            M1_angle_left_threshold, false, window)) {
                                        current_state_ = MoveState::LEFT_DOWN_RIGHT;
                                    } 
                                    else {
                                        if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*15)){
                                            current_state_ = MoveState::STUCK;
                                            flag_stuck = true;
                                            arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_DOWN_RIGHT_LEFT;
                                            RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                        }
                                        else {
                                            current_state_ = MoveState::RIGHT_DOWN_LEFT;
                                        }
                                    }
                                }
                                else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
                                    // M1_angle_right_threshold = 0.15;
                                    M1_angle_right_threshold = (asin(rader_dis_right/arm_length_) - (rader_angle_right/180.0*M_PI)) - 3.0/180.0*M_PI;
                                    if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                                            M1_angle_right_threshold, true, window)) {
                                        current_state_ = MoveState::LEFT_DOWN_RIGHT;
                                    } 
                                    else {
                                        if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*15)){
                                            current_state_ = MoveState::STUCK;
                                            flag_stuck = true;
                                            arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_DOWN_LEFT_RIGHT;
                                            RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                        }
                                        else {
                                            current_state_ = MoveState::RIGHT_DOWN_LEFT;
                                        }
                                    }
                                }
                                else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
                                    M1_angle_right_threshold = -20.0/180.0*M_PI;
                                    if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                                            M1_angle_right_threshold, false, window)) {
                                        current_state_ = MoveState::LEFT_DOWN_RIGHT;
                                    } 
                                    else {
                                        if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*15)){
                                            current_state_ = MoveState::STUCK;
                                            flag_stuck = true;
                                            last_state_ = MoveState::RIGHT_DOWN_LEFT;
                                            arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_DOWN_RIGHT_LEFT;
                                            RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                        }
                                        else {
                                            current_state_ = MoveState::RIGHT_DOWN_LEFT;
                                        }
                                    }
                                }
                            }
                            else{
                                current_state_ = MoveState::STOP;
                                
                            }
                        }
                        else{
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        break;

                    case MoveState::RIGHT_DOWN_FLOOR_UP:
                        // RCLCPP_INFO(this->get_logger(), "The arm is moving up to clean the floor......");
                        last_state_ = MoveState::RIGHT_DOWN_FLOOR_UP;
                        task_status_ = 2;
                        if(car_operation_mode_ != 0 && flag_end_turning_ == false){
                            if (car_move_status_ && !car_move_turn_){
                                // RCLCPP_INFO(this->get_logger(), "The arm is moving up to clean the floor...... in the small");
                                // M2_angle_rightup_threshold = 0.15;
                                M2_angle_rightup_threshold = angle2_up_set_auto - 5.0/180.0*M_PI;
                                if (auto_check_collision(angle_sample_joint2, speed_sample_joint2, torque_sample_joint2, 
                                                    M2_angle_rightup_threshold, true, window)) {
                                    current_state_ = MoveState::FLOOR_UP_RIGHT_DOWN;
                                    is_initialized_ = false;
                                } else {
                                    // if(auto_check_collision_stop(shared_buffer_M2_, tau_threshold_min, window*30)){
                                    //     current_state_ = MoveState::STUCK;
                                    //     flag_stuck = true;
                                    //     arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_LEFT_DOWN_UP;
                                    //     RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                    // }
                                    // else {
                                    //     current_state_ = MoveState::RIGHT_DOWN_FLOOR_UP;
                                    // }
                                    current_state_ = MoveState::RIGHT_DOWN_FLOOR_UP;
                                }
                            }
                            else{
                                // RCLCPP_INFO(this->get_logger(), "The arm is stopped...... in the small");
                                current_state_ = MoveState::STOP;
                            }
                        }
                        else{
                            RCLCPP_INFO(this->get_logger(), "Car operation mode is 0 or ending turning, restoring to initial position......");
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        
                        break;

                    case MoveState::FLOOR_UP_RIGHT_DOWN:
                        // RCLCPP_INFO(this->get_logger(), "The arm is moving down to clean......");
                        last_state_ = MoveState::FLOOR_UP_RIGHT_DOWN;
                        task_status_ = 2;
                        if(car_operation_mode_ != 0 && flag_end_turning_ == false){
                            if(car_move_status_ && !car_move_turn_){
                                // RCLCPP_INFO(this->get_logger(), "The arm is moving down to clean...... in the small");
                                M2_angle_down_threshold = 5.0/180.0*M_PI;
                                if (auto_check_collision(angle_sample_joint2, speed_sample_joint2, torque_sample_joint2, 
                                                    M2_angle_down_threshold, false, window)) {
                                    current_state_ = MoveState::RIGHT_DOWN_FLOOR_UP;
                                    is_initialized_ = false;
                                } else {
                                    // if(auto_check_collision_stop(shared_buffer_M2_, tau_threshold_min, window*30)){
                                    //     current_state_ = MoveState::STUCK;
                                    //     flag_stuck = true;
                                    //     arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_LEFT_UP_DOWN;
                                    //     RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                    // }
                                    // else {
                                    //     current_state_ = MoveState::FLOOR_UP_RIGHT_DOWN;
                                    // }
                                    current_state_ = MoveState::FLOOR_UP_RIGHT_DOWN;
                                }
                            }
                            else{
                                // RCLCPP_INFO(this->get_logger(), "The arm is stopped...... in the small");
                                current_state_ = MoveState::STOP;
                                
                            }
                        }
                        else{
                            RCLCPP_INFO(this->get_logger(), "Car operation mode is 0 or ending turning, restoring to initial position......");
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        break;

                    case MoveState::FLOOR_LEFT:
                        last_state_ = MoveState::FLOOR_LEFT;
                        task_status_ = 2;
                        if(car_operation_mode_ != 0 && flag_end_turning_ == false){
                            if (car_move_status_ && !car_move_turn_){
                                M1_angle_left_threshold = 0.15;
                                if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                                    M1_angle_left_threshold, true, window)) {
                                    current_state_ = MoveState::FLOOR_RIGHT;
                                } else {
                                    if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*40)){
                                        current_state_ = MoveState::STUCK;
                                        flag_stuck = true;
                                        arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_UP_LEFT_RIGHT;
                                        RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                    }
                                    else {
                                        current_state_ = MoveState::FLOOR_LEFT;
                                    }
                                }
                            }
                            else{
                                current_state_ = MoveState::STOP;
                                
                            }
                        }
                        else{
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        break;

                    case MoveState::FLOOR_RIGHT:
                        last_state_ = MoveState::FLOOR_RIGHT;
                        task_status_ = 2;
                        if(car_operation_mode_ != 0 && flag_end_turning_ == false){
                            if (car_move_status_ && !car_move_turn_){
                                M1_angle_left_threshold = -0.15;
                                if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                                    M1_angle_left_threshold, false, window)) {
                                    current_state_ = MoveState::FLOOR_LEFT;
                                } else {
                                    if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*40)){
                                        current_state_ = MoveState::STUCK;
                                        flag_stuck = true;
                                        arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_UP_RIGHT_LEFT;
                                        RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                    }
                                    else {
                                        current_state_ = MoveState::FLOOR_RIGHT;
                                    }
                                }
                            }
                            else{
                                current_state_ = MoveState::STOP;
                                
                            }
                        }
                        else{
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        break;

                    case MoveState::FLOOR_LEFT_RIGHT:
                        last_state_ = MoveState::FLOOR_LEFT_RIGHT;
                        task_status_ = 2;
                        if(car_operation_mode_ != 0 && flag_end_turning_ == false){
                            if (car_move_status_ && !car_move_turn_){
                                if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
                                    if(std::abs(angle_sample_joint1) >= M_PI_2){
                                        if (angle_sample_joint1 > (arm_angle_keep_limit_lidar - 0.02)) {
                                            current_state_ = MoveState::FLOOR_RIGHT_LEFT;
                                        } else {
                                            if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*15)){
                                                current_state_ = MoveState::STUCK;
                                                flag_stuck = true;
                                                arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_UP_LEFT_RIGHT;
                                                RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                            }
                                            else {
                                                current_state_ = MoveState::FLOOR_LEFT_RIGHT;
                                            }
                                        }
                                    }
                                    else{
                                        if (angle_sample_joint1 <(arm_angle_keep_limit_lidar + 0.02)) {
                                            current_state_ = MoveState::FLOOR_RIGHT_LEFT;
                                        } else {
                                            if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*15)){
                                                current_state_ = MoveState::STUCK;
                                                flag_stuck = true;
                                                arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_UP_LEFT_RIGHT;
                                                RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                            }
                                            else {
                                                current_state_ = MoveState::FLOOR_LEFT_RIGHT;
                                            }
                                        }
                                    }
                                }
                                else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
                                    if(std::abs(angle_sample_joint1) >= M_PI_2){
                                        if(angle_sample_joint1 < (arm_angle_keep_limit_lidar + 0.02)){
                                            current_state_ = MoveState::FLOOR_RIGHT_LEFT;
                                        } 
                                        else {
                                            if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*15)){
                                                current_state_ = MoveState::STUCK;
                                                flag_stuck = true;
                                                arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_UP_RIGHT_LEFT;
                                                RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                            }
                                            else {
                                                current_state_ = MoveState::FLOOR_LEFT_RIGHT;
                                            }
                                        }
                                    }
                                    else{
                                        if(angle_sample_joint1 > (arm_angle_keep_limit_lidar - 0.02)){
                                            current_state_ = MoveState::FLOOR_RIGHT_LEFT;
                                        } 
                                        else {
                                            if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*15)){
                                                current_state_ = MoveState::STUCK;
                                                flag_stuck = true;
                                                last_state_ = MoveState::FLOOR_LEFT_RIGHT;
                                                arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_UP_RIGHT_LEFT;
                                                RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                            }
                                            else {
                                                current_state_ = MoveState::FLOOR_LEFT_RIGHT;
                                            }
                                        }
                                    }
                                }
                            }
                            else{
                                current_state_ = MoveState::STOP;
                                
                            }
                        }
                        else{
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        break;

                    case MoveState::FLOOR_RIGHT_LEFT:
                        last_state_ = MoveState::FLOOR_RIGHT_LEFT;
                        task_status_ = 2;
                        if(car_operation_mode_ != 0 && flag_end_turning_ == false){
                            if (car_move_status_ && !car_move_turn_){
                                if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
                                    if(std::abs(angle_sample_joint1) >= M_PI_2){
                                        M1_angle_left_threshold = M_PI;
                                        if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                                            M1_angle_left_threshold, false, window)) {
                                            current_state_ = MoveState::FLOOR_LEFT_RIGHT;
                                        } else {
                                            if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*40)){
                                                current_state_ = MoveState::STUCK;
                                                flag_stuck = true;
                                                arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_UP_RIGHT_LEFT;
                                                RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                            }
                                            else {
                                                current_state_ = MoveState::FLOOR_RIGHT_LEFT;
                                            }
                                        }
                                    }
                                    else{
                                        M1_angle_left_threshold = 0.0;
                                        if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                                            M1_angle_left_threshold, true, window)) {
                                            current_state_ = MoveState::FLOOR_LEFT_RIGHT;
                                        } else {
                                            if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*40)){
                                                current_state_ = MoveState::STUCK;
                                                flag_stuck = true;
                                                arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_UP_RIGHT_LEFT;
                                                RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                            }
                                            else {
                                                current_state_ = MoveState::FLOOR_RIGHT_LEFT;
                                            }
                                        }
                                    }
                                }
                                else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
                                    if(std::abs(angle_sample_joint1) >= M_PI_2){
                                        M1_angle_left_threshold = M_PI;
                                        if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                                            M1_angle_left_threshold, false, window)) {
                                            current_state_ = MoveState::FLOOR_LEFT_RIGHT;
                                        } else {
                                            if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*40)){
                                                current_state_ = MoveState::STUCK;
                                                flag_stuck = true;
                                                last_state_ = MoveState::FLOOR_RIGHT_LEFT;
                                                arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_UP_LEFT_RIGHT;
                                                RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                            }
                                            else {
                                                current_state_ = MoveState::FLOOR_RIGHT_LEFT;
                                            }
                                        }
                                    }
                                    else{
                                        M1_angle_left_threshold = 0;
                                        if (auto_check_collision(angle_sample_joint1, speed_sample_joint1, torque_sample_joint1, 
                                                            M1_angle_left_threshold, false, window)) {
                                            current_state_ = MoveState::FLOOR_LEFT_RIGHT;
                                        } else {
                                            if(auto_check_collision_stop(shared_buffer_M1_, tau_threshold_min, window*40)){
                                                current_state_ = MoveState::STUCK;
                                                flag_stuck = true;
                                                last_state_ = MoveState::FLOOR_RIGHT_LEFT;
                                                arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_UP_LEFT_RIGHT;
                                                RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                            }
                                            else {
                                                current_state_ = MoveState::FLOOR_RIGHT_LEFT;
                                            }
                                        }
                                    }
                                }
                            }
                            else{
                                current_state_ = MoveState::STOP;
                                
                            }
                        }
                        else{
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        break;

                    case MoveState::LEFT_DOWN_FLOOR_UP:
                        last_state_ = MoveState::LEFT_DOWN_FLOOR_UP;
                        task_status_ = 2;
                        if(car_operation_mode_ != 0 && flag_end_turning_ == false){
                            if (car_move_status_ && !car_move_turn_){
                                M2_angle_rightup_threshold = angle2_up_set_auto - 5.0/180.0*M_PI;
                                if (auto_check_collision(angle_sample_joint2, speed_sample_joint2, torque_sample_joint2, 
                                                    M2_angle_rightup_threshold, true, window)) {
                                    current_state_ = MoveState::FLOOR_UP_LEFT_DOWN;
                                } else {
                                    if(auto_check_collision_stop(shared_buffer_M2_, tau_threshold_min, window*15)){
                                        current_state_ = MoveState::STUCK;
                                        flag_stuck = true;
                                        last_state_ = MoveState::LEFT_DOWN_FLOOR_UP;
                                        arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_RIGHT_DOWN_UP;
                                        RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                    }
                                    else {
                                        current_state_ = MoveState::LEFT_DOWN_FLOOR_UP;
                                    }
                                }
                            }
                            else{
                                current_state_ = MoveState::STOP;
                                
                            }
                        }
                        else{
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        break;

                    case MoveState::FLOOR_UP_LEFT_DOWN:
                        last_state_ = MoveState::FLOOR_UP_LEFT_DOWN;
                        task_status_ = 2;
                        if(car_operation_mode_ != 0 && flag_end_turning_ == false){
                            if (car_move_status_ && !car_move_turn_){
                                M2_angle_down_threshold = 5.0/180.0*M_PI;
                                if (auto_check_collision(angle_sample_joint2, speed_sample_joint2, torque_sample_joint2, 
                                                    M2_angle_down_threshold, false, window)) {
                                    current_state_ = MoveState::LEFT_DOWN_FLOOR_UP;
                                } else {
                                    if(auto_check_collision_stop(shared_buffer_M2_, tau_threshold_min, window*15)){
                                        current_state_ = MoveState::STUCK;
                                        flag_stuck = true;
                                        last_state_ = MoveState::FLOOR_UP_LEFT_DOWN;
                                        arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_RIGHT_UP_DOWN;
                                        RCLCPP_INFO(rclcpp::get_logger("MotorController"), "STUCKING.........................................");
                                    }
                                    else {
                                        current_state_ = MoveState::FLOOR_UP_LEFT_DOWN;
                                    }
                                }
                            }
                            else{
                                current_state_ = MoveState::STOP;
                                
                            }
                        }
                        else{
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        break;

                    case MoveState::RESTORE_INIT:
                        // RCLCPP_INFO(this->get_logger(), "The arm is restoring to the initial position......");
                        angle_joint1_abs = std::abs(angle_sample_joint1*180.0/M_PI);
                        // RCLCPP_INFO(this->get_logger(), "angle_joint1_abs: %.3f, angle_sample_joint2: %.3f, angle2_up_set_auto: %.3f", angle_joint1_abs, angle_sample_joint2, angle2_up_set_auto);
                        if((angle_joint1_abs < 1.0 || std::abs(angle_joint1_abs - 180.0) < 1.0) && (std::abs(angle_sample_joint2 - (angle2_up_set_auto - 10.0/180.0*M_PI))) < 0.02){
                            current_state_ = MoveState::CHECKING;
                            flag_arm_clean_status = false;
                            flag_arm_restore_init_ = true;
                            RCLCPP_INFO(this->get_logger(), "The arm has restored to the initial position......");
                        }
                        else{
                            if(last_state_ == MoveState::RIGHT_DOWN_FLOOR_UP || last_state_ == MoveState::FLOOR_UP_RIGHT_DOWN){
                                arm_cleaning_status_.data = {9, 9, 1, 9, 6};    // left
                            }
                            else if(last_state_ == MoveState::LEFT_DOWN_RIGHT || last_state_ == MoveState::RIGHT_DOWN_LEFT){
                                arm_cleaning_status_.data = {9, 1, 9, 9, 6};    // down
                            }
                            else if(last_state_ == MoveState::FLOOR_LEFT || last_state_ == MoveState::FLOOR_RIGHT || last_state_ == MoveState::FLOOR_LEFT_RIGHT || last_state_ == MoveState::FLOOR_RIGHT_LEFT){
                                arm_cleaning_status_.data = {1, 9, 9, 9, 6};    // up
                            }
                            else if(last_state_ == MoveState::LEFT_DOWN_FLOOR_UP || last_state_ == MoveState::FLOOR_UP_LEFT_DOWN){
                                arm_cleaning_status_.data = {9, 9, 9, 1, 6};    // right
                            }
                            current_state_ = MoveState::RESTORE_INIT;
                        }
                        break;

                    case MoveState::U_TURN:
                        if(car_operation_mode_ == 5){
                            current_state_ = MoveState::U_TURN;
                        }
                        else if(car_operation_mode_ != 0){
                            if(rotation_counts_ == 2)
                                task_status_ = 4;
                            current_state_ = MoveState::CHECKING;
                            flag_arm_restore_init_ = false;
                            RCLCPP_INFO(this->get_logger(), "U_TURN finished, back to CHECKING state..............");
                        }
                        
                    break;

                    case MoveState::STOP:
                        // RCLCPP_INFO(this->get_logger(), "The arm is stopping now, waiting for the car to move......");
                        if(car_move_status_){
                            current_state_ = last_state_;
                        }
                        else{
                            if(car_operation_mode_ == 0 || flag_end_turning_){
                                current_state_ = MoveState::RESTORE_INIT;
                            }
                            else{
                                current_state_ = MoveState::STOP;
                                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                            }
                        }
                        task_status_ = 3;
                        break;

                    case MoveState::KEEP_STAY:
                        // RCLCPP_INFO(this->get_logger(), "The arm is keeping to stay now, waiting for the car to move......");
                        if(car_operation_mode_ != 0 && !flag_end_turning_){
                            current_state_ = MoveState::KEEP_STAY;
                        }
                        else{
                            current_state_ = MoveState::RESTORE_INIT;
                            std::this_thread::sleep_for(std::chrono::milliseconds(20));
                        }
                        task_status_ = 3;
                        break;

                    case MoveState::STUCK:
                        // flag_stuck = true;
                        // move_overcoming_obstacles();
                        if(flag_stuck == false){
                            current_state_ = last_state_;
                            flag_arm_clean_status = true;
                        }
                        else{
                            current_state_ = MoveState::STUCK;
                            flag_arm_clean_status = false;
                        }
                        // current_state_ = last_state_;
                    break;
                }
            }
        }
        else{
            flag_arm_clean_status = false;
            // arm_clean_msg.data = true;
            // std::this_thread::sleep_for(std::chrono::milliseconds(1000/control_freq_));
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1000/control_freq_));
        auto message_arm_clean_info = obstacle_dect_msgs::msg::ArmCleanInfo();
        message_arm_clean_info.arm_clean_area = arm_clean_area_set_;
        message_arm_clean_info.arm_running_state = flag_arm_clean_status;
        message_arm_clean_info.clean_single_area = arm_clean_single_side_;
        message_arm_clean_info.is_arm_facing_forward = flag_arm_postive_;
        message_arm_clean_info.rotation_counts = rotation_counts_;
        message_arm_clean_info.arm_should_move = flag_arm_should_move_;
        message_arm_clean_info.arm_restore_init = flag_arm_restore_init_;
        arm_clean_info_publisher_->publish(message_arm_clean_info);

        if(time_count >= 200.0 / 10.0){
            auto arm_clean_update_msg = obstacle_dect_msgs::msg::ArmCleanUpdate();
            // pipe_type_ = test_time;
            // task_status_ = test_time;
            arm_clean_update_msg.pipe_type = pipe_type_;
            arm_clean_update_msg.task_status = task_status_;
            arm_clean_update_msg.cleaning_status = arm_cleaning_status_;
            arm_clean_update_msg.arm_init_finish = arm_init_finish_;
            arm_clean_update_publisher_->publish(arm_clean_update_msg);

            time_count = 0;
        }
    }
}

void Motor_Control::control_rotation_function()
{
    while (!stopThread_)
    {
        // RCLCPP_INFO(this->get_logger(), "The Hollow motor rotation control loop active.");
        if(is_auto_mode_)
        {
            // stuck part 
            if(current_state_ == MoveState::STUCK && flag_stuck){
                move_overcoming_obstacles();
                RCLCPP_INFO(this->get_logger(), "Overcoming obstacles finished.");
                flag_stuck = false;
            }
            
            // // U-turn part 
            // if(is_turning_){
            //     move_U_turn();
            //     RCLCPP_INFO(this->get_logger(), "U-turn finished.");
            // }

            // hollow motor control part
            if(hollow_motor_state_ == HollowMotorState::NONE){
                // RCLCPP_INFO(this->get_logger(), "Hollow motor state: NONE, not rotating.");
                std::this_thread::sleep_for(std::chrono::milliseconds(1000/control_freq_));
            }
            else if(hollow_motor_state_ == HollowMotorState::LEFTUP){
                move_hollow_motor_right();
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                hollow_motor_state_ = HollowMotorState::NONE;
            }
            else if(hollow_motor_state_ == HollowMotorState::LEFTDOWN){
                move_hollow_motor_down();
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                hollow_motor_state_ = HollowMotorState::NONE;
            }
            else if(hollow_motor_state_ == HollowMotorState::RIGHTDOWN){
                move_hollow_motor_left();
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                hollow_motor_state_ = HollowMotorState::NONE;
            }
            else if(hollow_motor_state_ == HollowMotorState::LEFTUP_LIDAR){
                move_hollow_motor_right();
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                hollow_motor_state_ = HollowMotorState::NONE;
            }
            else if(hollow_motor_state_ == HollowMotorState::LEFTDOWN_LIDAR){
                move_hollow_motor_down();
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                hollow_motor_state_ = HollowMotorState::NONE;
            }
            else if(hollow_motor_state_ == HollowMotorState::RIGHTDOWN_LIDAR){
                move_hollow_motor_left();
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                hollow_motor_state_ = HollowMotorState::NONE;
            }
            else if(hollow_motor_state_ == HollowMotorState::RIGHTUP_LIDAR){
                move_hollow_motor_up();
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                hollow_motor_state_ = HollowMotorState::NONE;
            }
            else if(hollow_motor_state_ == HollowMotorState::RIGHTUP){
                move_hollow_motor_up();   
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                hollow_motor_state_ = HollowMotorState::NONE;
            }
            else{
                std::this_thread::sleep_for(std::chrono::milliseconds(1000/control_freq_));
            }
        }
        else{
            // // std::lock_guard<std::mutex> lock(mtx_);
            // // for the circle rotation test when auto mode is off
            // if(flag_debug_circle_once_){
            //     acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
            //     float time_rotation_ = 10.0;
            //     float vel_rotation = 2.0 * M_PI / time_rotation_;
            //     // RCLCPP_INFO(this->get_logger(), "Rotating hollow motor for %.3f seconds at velocity %.3f rad/s.", time_rotation_, vel_rotation);
            //     float hollow_motor_rot_pos = 360.0;
            //     acmemach_motor_->motor_control(acme_motor_id, hollow_motor_rot_pos, vel_rotation, 2.0, 10, 1, this->get_sender());

            //     float radius_pip_ = 0.20;
            //     float length_cleanarm_ = 0.65;
            //     float K_ = radius_pip_ / length_cleanarm_;

            //     // if(time_run >= time_rotation_*control_freq_){
            //     //     time_run = 0.0;
            //     // }

            //     // if(first_run){
            //     //     time_run = 0.0;
            //     // }
            //     // float theta_3 = vel_rotation * (time_run/control_freq_);
            //     // time_run += 1.0;
            //     // RCLCPP_INFO(this->get_logger(), "The time is :%f, the rad of theta3 is %.3f", time_run, theta_3);
            //     float theta_3 = hollow_motor_abs_pos / 180.0 * M_PI - M_PI;

            //     // // the real circle by radius
            //     // float theta_1 = 0.0, theta_2 = 0.0;
            //     // theta_2 = asin(K_ * cos(theta_3));
            //     // theta_1 = asin(K_ * sin(theta_3) / cos(theta_2));   
                
            //     // float dot_theta2 = K_*sin(theta_3)*vel_rotation / cos(theta_2);
            //     // float dot_theta1 = (K_*cos(theta_3)*vel_rotation + sin(theta_1)*sin(theta_2)*dot_theta2) / (cos(theta_1)*cos(theta_2));
                
            //     // // RCLCPP_INFO(this->get_logger(), "When hollow motor angle is %.6f deg (%.6f rad), the theta_1 is %.6f deg (%.6f rad), theta_2 is %.6f deg (%.6f rad).",
            //     // //             theta_3 * 180.0 / M_PI, theta_3,
            //     // //             theta_1 * 180.0 / M_PI, theta_1,
            //     // //             theta_2 * 180.0 / M_PI, theta_2);
            //     // // float p_v_position1_ = std::round(theta_1 * 100.0) / 100.0;
            //     // // float p_v_position2_ = std::round((theta_2 + 25.0 / 180.0 * M_PI) * 100.0) / 100.0;

            //     // float p_v_position1_ = theta_1;
            //     // float p_v_position2_ = (theta_2 + 25.0 / 180.0 * M_PI);

            //     // dot_theta1 = std::abs(dot_theta1);
            //     // dot_theta2 = std::abs(dot_theta2);

            //     // {
            //     //     std::lock_guard<std::mutex> lock(mtx_);
            //     //     control_pos_force(M1, p_v_position1_, dot_theta1*100, 0.04*10000);
            //     //     control_pos_force(M2, p_v_position2_, dot_theta2*100, 0.05*10000);

            //     //     if (data_file_.is_open()) {
            //     //         data_file_ << theta_3 << "," 
            //     //                 << theta_1 << "," 
            //     //                 << theta_2 + 25.0 / 180.0 * M_PI<< ","
            //     //                 << dot_theta1 << "," 
            //     //                 << dot_theta2 <<","
            //     //                 << theta_3<< ","
            //     //                 << angle_sample_joint1 << "," 
            //     //                 << angle_sample_joint2 <<"\n";
            //     //     }
            //     // }

            //     // control_pos_force(M1, p_v_position1_, dot_theta1*100, 0.03*10000);
            //     // control_pos_force(M2, p_v_position2_, dot_theta2*100, 0.04*10000);


            //     // double alpha = 0.05;

            //     // theta_2 = theta_2 + 25.0 / 180.0 * M_PI; // add the initial offset angle
            //     // if (first_run) {
            //     //     // 第一次运行，直接赋值，防止从0突变
            //     //     smooth_theta_1 = theta_1;
            //     //     smooth_theta_2 = theta_2;
            //     //     first_run = false;
            //     // } else {
            //     //     // 核心公式： 新值 = (旧平滑值 * (1-a)) + (新观测值 * a)
            //     //     smooth_theta_1 = (smooth_theta_1 * (1.0 - alpha)) + (theta_1 * alpha);
            //     //     smooth_theta_2 = (smooth_theta_2 * (1.0 - alpha)) + (theta_2 * alpha);
            //     // }
                
            //     // // control_pos_force(M1, smooth_theta_1, 0.3*100, 0.03*10000);
            //     // // control_pos_force(M2, smooth_theta_2, 0.3*100, 0.04*10000);

            //     // if (data_file_.is_open()) {
            //     //     data_file_ << theta_3 << "," 
            //     //             << theta_1 << "," 
            //     //             << theta_2 << ","
            //     //             << hollow_motor_abs_pos / 180.0 * M_PI - M_PI << ","
            //     //             << angle_sample_joint1 << ","
            //     //             << angle_sample_joint2 <<"\n";
            //     // }

            //     // 物理常量
            //     const float R_eff = 0.30 - 0.01; // 管半径 - 臂半径
            //     const float L_arm = 0.65;
            //     const float L_sq = L_arm * L_arm; // L^2
            //     const float Z_base = -0.37 + 0.13 + 0.13; // 算好的基座Z高度
            //     const float X_base_offset = 0.11; // 距车头距离

            //     // 运动参数
            //     float alpha = 0;          // 当前扫描角度
            //     // float time_rotation_ = 10.0;
            //     float omega = 2.0 * M_PI / time_rotation_; // 设定角速度 (比如10秒转一圈)
            //     float dt = 0.01;          // 控制周期 10ms
                

            //     alpha = hollow_motor_abs_pos / 180.0 * M_PI - M_PI;

            //     // 2. 计算目标位置 (笛卡尔)
            //     float Y_tip = R_eff * sin(alpha);
            //     float Z_tip = R_eff * cos(alpha);
            //     float V_z = Z_tip - Z_base;

            //     // 3. 计算 X 轴伸出量
            //     float d_yz_sq = Y_tip*Y_tip + V_z*V_z;
                
            //     // [安全保护] 检查臂长是否够得着
            //     if (d_yz_sq >= L_sq) {
            //         RCLCPP_INFO(this->get_logger(), "Arm too short!"); 
            //         return; 
            //     }

            //     float X_reach = sqrt(L_sq - d_yz_sq);

            //     // 4. 计算笛卡尔速度 (用于前馈)
            //     float dY = R_eff * cos(alpha) * omega;
            //     float dZ = -R_eff * sin(alpha) * omega;

            //     // 计算 dX (注意除零保护)
            //     float dX = 0;
            //     if (X_reach > 0.001) {
            //         dX = -(Y_tip * dY + V_z * dZ) / X_reach;
            //     }

            //     // 5. 计算关节位置 (Position Command)
            //     float theta1_pos = atan2(Y_tip, X_reach); // Yaw
            //     float R_xy = sqrt(X_reach*X_reach + Y_tip*Y_tip);
            //     float theta2_pos = atan2(V_z, R_xy);      // Pitch

            //     // 6. 计算关节速度 (Velocity Feedforward)
            //     // Yaw Speed
            //     float theta1_vel = (X_reach * dY - Y_tip * dX) / (X_reach*X_reach + Y_tip*Y_tip);
                
            //     // Pitch Speed
            //     float dR_xy = (X_reach * dX + Y_tip * dY) / R_xy;
            //     float theta2_vel = (R_xy * dZ - V_z * dR_xy) / L_sq;

            //     theta2_pos = theta2_pos + 25.0 / 180.0 * M_PI; // add the initial offset angle

            //     {
            //         std::lock_guard<std::mutex> lock(mtx_);
            //         control_pos_force(M1, theta1_pos, theta1_vel*100, 0.04*10000);
            //         control_pos_force(M2, theta2_pos, theta2_vel*100, 0.05*10000);
            //     }

            //     if (data_file_.is_open()) {
            //         data_file_ << alpha << "," 
            //                 << theta1_pos << "," 
            //                 << theta2_pos << "," 
            //                 << theta1_vel << "," 
            //                 << theta2_vel << "\n";
            //     }
            // }
            // else{
            //     acmemach_motor_->motor_control(acme_motor_id, 0.0, 0.0, 2.0, 10, 1, this->get_sender());
            //     acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
            // }

            std::this_thread::sleep_for(std::chrono::milliseconds(1000/control_freq_));
        }
    }
}

void Motor_Control::check_state_function()
{
    float L = 0.56536;
    float height_offset = 0.12524 + 0.14;
    float tolerance_coordinate = 0.05;
    auto pipline_size_width_msg = std_msgs::msg::Float32();
    auto pipline_size_height_msg = std_msgs::msg::Float32();

    while (!stopThread_)
    {
        if(is_auto_mode_){
            if(!flag_trajectory_tracking && !flag_arm_homing_complete && is_auto_mode_change_init_){
                // RCLCPP_INFO(this->get_logger(), "Homing the robotic arm...");
                if(std::abs(angle_sample_joint1) < 1.0/180.0*M_PI && (angle_sample_joint2 > 24.0/180.0*M_PI && angle_sample_joint2 < 26.0/180.0*M_PI)){
                    RCLCPP_INFO(this->get_logger(), "The arm's angle_sample_joint1 is :%f, angle_sample_joint2 is %f.", angle_sample_joint1, angle_sample_joint2);
                    RCLCPP_INFO(this->get_logger(), "The arm has returned to the home position.");
                    flag_arm_homing_complete = true;
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
                else{
                    flag_arm_homing_complete = false;
                }
            }


            // RCLCPP_INFO(this->get_logger(), "car_init_state_: %d, car_move_status_: %d, flag_calculate_size: %d, flag_trajectory_tracking: %d, ui_confirm_remeasurement_: %d, flag_remeasurement_once_: %d",
            //                  car_init_state_, car_move_status_, flag_calculate_size, flag_trajectory_tracking, ui_confirm_remeasurement_, flag_remeasurement_once_);
            if(car_init_state_ && !car_move_status_ && flag_calculate_size && !flag_trajectory_tracking && !ui_confirm_remeasurement_ && flag_remeasurement_once_){
                // if(flag_calculate_size && !flag_trajectory_tracking && !ui_confirm_remeasurement_ && flag_remeasurement_once_){
                RCLCPP_INFO(this->get_logger(), "Calculating the size of pipeline...");

                arm_init();

                imu_rpy_rad_pitch_init_ = imu_rpy_rad_pitch;

                pipline_height = std::round((L*sin(angle2_up_set_auto - rad_init) + height_offset) * std::pow(10, 1)) / std::pow(10, 1);
                pipline_size_height_msg.data = pipline_height;

                if(rader_dis_left_zero != 0 && rader_dis_right_zero != 0){
                    RCLCPP_INFO(this->get_logger(), "The data of rader: left=%.6f, right=%.6f", rader_dis_left_zero, rader_dis_right_zero);
                    rader_dis_left_zero = std::round((rader_dis_left_zero) * std::pow(10, 2)) / std::pow(10, 2);
                    rader_dis_right_zero = std::round((rader_dis_right_zero) * std::pow(10, 2)) / std::pow(10, 2);
                    pipline_width = std::round((rader_dis_left_zero+rader_dis_right_zero) * std::pow(10, 1)) / std::pow(10, 1);
                    pipline_size_width_msg.data = pipline_width;
                    // pipline_size_width_msg.data = std::round((rader_dis_left+rader_dis_right) * std::pow(10, 1)) / std::pow(10, 1);

                    float pipline_width_real = rader_dis_left + rader_dis_right;
                    if(pipline_width_real <= 0.56)      //the min rotation r
                    {
                        pipe_type_ = 9;
                    }
                    else{
                        if(pipline_width >= 0.0 && pipline_width < 0.70){
                            pipe_type_ = 1; // small pipe
                        }
                        else if(pipline_width >= 0.70 && pipline_width < 1.40){
                            pipe_type_ = 2; // medium pipe
                        }
                        else if(pipline_width >= 1.40 && pipline_width < 2.10){
                            pipe_type_ = 3; // large pipe
                        }
                        else{
                            pipe_type_ = -1; // error
                        }
                    }
                }
                float incline_radian = imu_rpy_rad_pitch - imu_rpy_rad_pitch_init_;
                float M2_desired_position2_ = angle2_up_set_auto - 15.0/180.0*M_PI - incline_radian;
                desired_position1_ = 0.00;                    desired_velocity1_ = 0.00*100;   desired_torque1_ = 0.010*10000;
                desired_position2_ = M2_desired_position2_;   desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.060*10000;

                control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
                control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);

                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                RCLCPP_INFO(this->get_logger(), "Debug for the delay of calculating the size of pipeline.................");
                // flag_trajectory_tracking = true;
                flag_calculate_size = false;
                flag_remeasurement_once_ = false;
                // RCLCPP_INFO(this->get_logger(), "ui_confirm_remeasurement_:%d, flag_calculate_size:%d, flag_trajectory_tracking:%d", ui_confirm_remeasurement_, flag_calculate_size, flag_trajectory_tracking);
            }

            if(ui_confirm_remeasurement_ && !flag_trajectory_tracking){
                RCLCPP_INFO(this->get_logger(), "arm init finished......");
                flag_trajectory_tracking = true;
                arm_init_finish_ = true;
                task_status_ = 1; // arm init finished
            }

            // RCLCPP_INFO(this->get_logger(), "ui_confirm_remeasurement_:%d, flag_calculate_size:%d, flag_trajectory_tracking:%d", ui_confirm_remeasurement_, flag_calculate_size, flag_trajectory_tracking);

            // size_width_publisher_->publish(pipline_size_width_msg);
            // size_height_publisher_->publish(pipline_size_height_msg);

            // float coordinate_x = 0.0;
            // float coordinate_y = 0.0;
            // float coordinate_z = 0.0;

            // {
            //     std::lock_guard<std::mutex> lock(mtx_);
            //     forward_kinematics(angle_sample_joint1, angle_sample_joint2, hollow_motor_abs_pos, coordinate_x, coordinate_y, coordinate_z);
            //     // RCLCPP_INFO(this->get_logger(), "The coordinate of end-effector: x=%.3f, y=%.3f, z=%.3f", coordinate_x, coordinate_y, coordinate_z);
            // }

            // float coordinate_x_offset = rader_dis_right;
            // float coordinate_y_offset = 0.00;
            // float coordinate_z_offset = height_offset;

            // float coordinate_z_err = 0.025;

            // auto arm_pose_msg = geometry_msgs::msg::Pose();
            // arm_pose_msg.position.x = coordinate_x + coordinate_x_offset;
            // arm_pose_msg.position.y = coordinate_y + coordinate_y_offset;
            // arm_pose_msg.position.z = coordinate_z + coordinate_z_offset - coordinate_z_err;
            // arm_pose_msg.orientation.x = 0.0;
            // arm_pose_msg.orientation.y = 0.0;
            // arm_pose_msg.orientation.z = 0.0;
            // arm_pose_msg.orientation.w = 1.0;
            // arm_pose_publisher_->publish(arm_pose_msg);
        }
        else{
            std::this_thread::sleep_for(std::chrono::milliseconds(1000/control_freq_));
        }

        size_width_publisher_->publish(pipline_size_width_msg);
        size_height_publisher_->publish(pipline_size_height_msg);

        float coordinate_x = 0.0;
        float coordinate_y = 0.0;
        float coordinate_z = 0.0;

        {
            std::lock_guard<std::mutex> lock(mtx_);
            forward_kinematics(angle_sample_joint1, angle_sample_joint2, hollow_motor_abs_pos, coordinate_x, coordinate_y, coordinate_z);
            // RCLCPP_INFO(this->get_logger(), "The coordinate of end-effector: x=%.3f, y=%.3f, z=%.3f", coordinate_x, coordinate_y, coordinate_z);
        }

        float coordinate_x_offset = 0.0;
        if(std::abs(angle_sample_joint1) <= M_PI_2){
            coordinate_x_offset = rader_dis_right;
        }
        else{
            coordinate_x_offset = rader_dis_left;
        }
        float coordinate_y_offset = 0.00;
        float coordinate_z_offset = height_offset;

        float coordinate_x_err = 0.000;
        float coordinate_z_err = 0.025;

        auto arm_pose_msg = geometry_msgs::msg::Pose();
        arm_pose_msg.position.x = coordinate_x + coordinate_x_offset - coordinate_x_err;
        arm_pose_msg.position.y = coordinate_y + coordinate_y_offset;
        arm_pose_msg.position.z = coordinate_z + coordinate_z_offset - coordinate_z_err;
        arm_pose_msg.orientation.x = 0.0;
        arm_pose_msg.orientation.y = 0.0;
        arm_pose_msg.orientation.z = 0.0;
        arm_pose_msg.orientation.w = 1.0;
        arm_pose_publisher_->publish(arm_pose_msg);

        // // RCLCPP_INFO(this->get_logger(), "The width of pipeline: width=%.2f m, height=%.2f m", pipline_size_width_msg.data, pipline_size_height_msg.data);
        // // RCLCPP_INFO(this->get_logger(), "The coordinate of end-effector: x=%.3f, y=%.3f, z=%.3f", coordinate_x, coordinate_y, coordinate_z);
        // if(pipline_size_height_msg.data/2-tolerance_coordinate<coordinate_z && coordinate_z<pipline_size_height_msg.data/2+tolerance_coordinate){
        //     arm_pos_state_ = ArmPosState::UP;
        //     // RCLCPP_INFO(this->get_logger(), "The arm position state: UP");
        // }
        // else if(-pipline_size_height_msg.data/2-tolerance_coordinate<coordinate_z && coordinate_z<-pipline_size_height_msg.data/2+tolerance_coordinate){
        //     arm_pos_state_ = ArmPosState::DOWN;
        //     // RCLCPP_INFO(this->get_logger(), "The arm position state: DOWN");
        // }
        // else if(-pipline_size_width_msg.data/2-tolerance_coordinate<coordinate_x && coordinate_x<-pipline_size_width_msg.data/2+tolerance_coordinate){
        //     arm_pos_state_ = ArmPosState::LEFT;
        //     // RCLCPP_INFO(this->get_logger(), "The arm position state: LEFT");
        // }
        // else if(pipline_size_width_msg.data/2-tolerance_coordinate<coordinate_x && coordinate_x<pipline_size_width_msg.data/2+tolerance_coordinate){
        //     arm_pos_state_ = ArmPosState::RIGHT;
        //     // RCLCPP_INFO(this->get_logger(), "The arm position state: RIGHT");
        // }
        // else{
        //     arm_pos_state_ = ArmPosState::MIDDLE;
        //     // RCLCPP_INFO(this->get_logger(), "The arm position state: MIDDLE");
        // }

        // std::this_thread::sleep_for(std::chrono::milliseconds(1000/control_freq_));
    }
}

void Motor_Control::store_torque_data(float torque_joint1, float torque_joint2, 
                                      float angle_joint1, float angle_joint2, 
                                      float speed_joint1, float speed_joint2)
{
    torque_joint1_history.push_back(torque_joint1);
    torque_joint2_history.push_back(torque_joint2);

    angle_joint1_history.push_back(angle_joint1);
    angle_joint2_history.push_back(angle_joint2);

    speed_joint1_history.push_back(speed_joint1);
    speed_joint2_history.push_back(speed_joint2);

    torque_joint1_dif_value = torque_joint1 - torque_joint1_last;
    torque_joint2_dif_value = torque_joint2 - torque_joint2_last;

    angle_joint1_dif_value = angle_joint1 - angle_joint1_last;
    angle_joint2_dif_value = angle_joint2 - angle_joint2_last;

    speed_joint1_dif_value = speed_joint1 - speed_joint1_last;
    speed_joint2_dif_value = speed_joint2 - speed_joint2_last;

    torque_joint1_last = torque_joint1;
    torque_joint2_last = torque_joint2;

    angle_joint1_last = angle_joint1;
    angle_joint2_last = angle_joint2;

    speed_joint1_last = speed_joint1;
    speed_joint2_last = speed_joint2;

    torque_joint1_dif_value_history.push_back(torque_joint1_dif_value);
    torque_joint2_dif_value_history.push_back(torque_joint2_dif_value);

    angle_joint1_dif_value_history.push_back(angle_joint1_dif_value);
    angle_joint2_dif_value_history.push_back(angle_joint2_dif_value);

    speed_joint1_dif_value_history.push_back(speed_joint1_dif_value);
    speed_joint2_dif_value_history.push_back(speed_joint2_dif_value);

    if (torque_joint1_history.size() > max_history_size) {
    torque_joint1_history.pop_front();
    }
    if (torque_joint2_history.size() > max_history_size) {
    torque_joint2_history.pop_front();
    }

    if (angle_joint1_history.size() > max_history_size) {
    angle_joint1_history.pop_front();
    }
    if (angle_joint2_history.size() > max_history_size) {
    angle_joint2_history.pop_front();
    }

    if (speed_joint1_history.size() > max_history_size) {
    speed_joint1_history.pop_front();
    }
    if (speed_joint2_history.size() > max_history_size) {
    speed_joint2_history.pop_front();
    }

    rclcpp::Time now = this->get_clock()->now();

    // double time_sec = now.seconds();

    int64_t time_nsec = now.nanoseconds();
    std::ofstream file("data/joint_data.csv", std::ios::app); 
    if (file.tellp() == 0) { 
        file << "time, torque_joint1,torque_joint2,angle_joint1,angle_joint2,"
            << "speed_joint1,speed_joint2,"
            << "torque_joint1_dif_value,torque_joint2_dif_value,"
            << "angle_joint1_dif_value,angle_joint2_dif_value,"
            << "speed_joint1_dif_value,speed_joint2_dif_value"
            << std::endl;
    }
    if (file.is_open()) {
    file << std::fixed << std::setprecision(4); 
    file << time_nsec << "," 
        << torque_joint1 << "," 
        << torque_joint2 << "," 
        << angle_joint1  << "," 
        << angle_joint2  << "," 
        << speed_joint1  << "," 
        << speed_joint2  << ","
        << torque_joint1_dif_value << "," 
        << torque_joint2_dif_value << "," 
        << angle_joint1_dif_value  << "," 
        << angle_joint2_dif_value  << "," 
        << speed_joint1_dif_value  << "," 
        << speed_joint2_dif_value  << std::endl; 
        file.close();
    }
    else {
    RCLCPP_ERROR(this->get_logger(), "Unable to open file to save joint data.");
    }
}

float Motor_Control::adaptive_downforce(int joint_control_choose, float kp_i, float torque_joint_filtered, bool anti_gravity)
{
    float final_torque_limit = 0.0;
    float RECOVERY_STEP = 0.0002*10000;

    if(joint_control_choose == 1){
        float torque_joint2_safe = 2.0;
        float torque_joint2_max = I2_MAX * desired_torque2_ / 10000 / 2.0;
        const float torque_joint1_max = 0.040*10000;
        const float torque_joint1_min = 0.015*10000;

        float ideal_torque_limit = torque_joint1_min;

        float raw = std::abs(torque_sample_joint2);
        float filtered_load_j2 = j2_filter_->update(raw);

        auto filter_data = std_msgs::msg::Float32();
        filter_data.data = filtered_load_j2;
        actual_value_info_publisher_->publish(filter_data);
        auto filter_data2 = std_msgs::msg::Float32();
        filter_data2.data = torque_sample_joint1;
        set_value_info_publisher_->publish(filter_data2);

        float torque_sample_joint1_now = std::abs(torque_sample_joint1);

        float current_torque_limit = 0.0;
        

        // RCLCPP_INFO(this->get_logger(), "filtered_load_j2: %f", filtered_load_j2);
        if(anti_gravity){
            filtered_load_j2 = filtered_load_j2 - 3.5;
        }
        if(filtered_load_j2 > torque_joint2_max){
            ideal_torque_limit = torque_joint1_min;
        }
        else if(filtered_load_j2 <= torque_joint2_safe){
            ideal_torque_limit = torque_joint1_max;
        }
        else{
            float ratio = (filtered_load_j2 - torque_joint2_safe) / (torque_joint2_max - torque_joint2_safe);
            // RCLCPP_INFO(this->get_logger(), "ratio: %f", ratio);
            ratio = (ratio <= 0.0) ? 0.0 : ratio;
            ratio = (ratio >= 1.0) ? 1.0 : ratio;
            ideal_torque_limit = torque_joint1_max - ratio * (torque_joint1_max - torque_joint1_min);
        }
        // RCLCPP_INFO(this->get_logger(), "ideal_torque_limit: %f", ideal_torque_limit);

        final_torque_limit = last_cmd_torque_limit_M1;
        // RCLCPP_INFO(this->get_logger(), "final_torque_limit: %f", final_torque_limit);
        if (ideal_torque_limit < final_torque_limit) {
            final_torque_limit = ideal_torque_limit;
        } 
        else{
            final_torque_limit += RECOVERY_STEP;
            if (final_torque_limit > ideal_torque_limit) {
                final_torque_limit = ideal_torque_limit;
            }
        }

        last_cmd_torque_limit_M1 = final_torque_limit;

        // RCLCPP_INFO(this->get_logger(), "final_torque_limit: %f", final_torque_limit);

    }
    else if(joint_control_choose == 2){
        const float torque_joint2_max = 0.010*10000;
        const float torque_joint2_min = 0.002*10000;
        float VEL_DEADBAND = 0.005;       // 实际速度死区
        const float STUCK_RATIO_THRESHOLD = 0.5;

        float ideal_torque_limit = torque_joint2_min;

        float abs_target_vel = std::abs(desired_velocity1_);

        float active_real_vel = std::abs(speed_sample_joint1)*100;
        RCLCPP_INFO(this->get_logger(), "active_real_vel: %f", active_real_vel);

        if (abs_target_vel < VEL_DEADBAND) {
            ideal_torque_limit = torque_joint2_min; 
        }
        else {
            float performance_ratio = active_real_vel / std::max(abs_target_vel, 0.001f);
            RCLCPP_INFO(this->get_logger(), "performance_ratio: %f", performance_ratio);
            if(performance_ratio > 1.0) performance_ratio = 1.0;
            if (performance_ratio < STUCK_RATIO_THRESHOLD) {
                ideal_torque_limit = torque_joint2_min;
                RCLCPP_INFO(this->get_logger(), "Motor is considered stuck. Setting ideal torque limit to minimum: %f", ideal_torque_limit);
            }
            else {
                float normalized_factor = (performance_ratio - STUCK_RATIO_THRESHOLD) / (1.0 - STUCK_RATIO_THRESHOLD);
                ideal_torque_limit = torque_joint2_min + normalized_factor * (torque_joint2_max - torque_joint2_min);
                RCLCPP_INFO(this->get_logger(), "Motor is operating normally. Calculated ideal torque limit: %f", ideal_torque_limit);
            }
        }

        final_torque_limit = last_cmd_torque_limit_M2;

        if (ideal_torque_limit < final_torque_limit) {
            final_torque_limit = ideal_torque_limit;
        }
        else {
            final_torque_limit += 0.00002*10000;
            if(final_torque_limit > ideal_torque_limit) final_torque_limit = ideal_torque_limit;
        }

        last_cmd_torque_limit_M2 = final_torque_limit;

        auto filter_data = std_msgs::msg::Float32();
        filter_data.data = final_torque_limit;
        // filter_data.data = filtered_vel;
        actual_value_info_publisher_->publish(filter_data);

        // float torque_joint1_safe = 2.0;
        // float torque_joint1_max = I1_MAX * desired_torque1_ / 10000 / 2.0;
        // const float torque_joint2_max = 0.025*10000;
        // const float torque_joint2_min = 0.002*10000;

        // float ideal_torque_limit = torque_joint2_min;
        // // float torque_sample_joint1_now = std::abs(torque_sample_joint1);

        // // float alpha = 0.1; 
        // // float raw_load = std::abs(torque_sample_joint1);
        // // filtered_load_j1 = (1.0 - alpha) * filtered_load_j1 + alpha * raw_load;

        // float raw = std::abs(torque_sample_joint1);
        // float filtered_load_j1 = j1_filter_->update(raw);

        // auto filter_data = std_msgs::msg::Float32();
        // filter_data.data = filtered_load_j1;
        // actual_value_info_publisher_->publish(filter_data);
        // auto filter_data2 = std_msgs::msg::Float32();
        // filter_data2.data = torque_sample_joint2;
        // set_value_info_publisher_->publish(filter_data2);

        // float torque_sample_joint2_now = std::abs(torque_sample_joint2);

        // float current_torque_limit = 0.0;

        // if(filtered_load_j1 > torque_joint1_max){
        //     ideal_torque_limit = torque_joint2_min;
        // }
        // else if(filtered_load_j1 <= torque_joint1_safe){
        //     ideal_torque_limit = torque_joint2_max;
        // }
        // else{
        //     float ratio = (filtered_load_j1 - torque_joint1_safe) / (torque_joint1_max - torque_joint1_safe);
        //     ratio = (ratio <= 0.0) ? 0.0 : ratio;
        //     ratio = (ratio >= 1.0) ? 1.0 : ratio;
        //     ideal_torque_limit = torque_joint2_max - ratio * (torque_joint2_max - torque_joint2_min);
        // }

        // // float k_i = torque_sample_joint2_now/I2_MAX;
        // final_torque_limit = last_cmd_torque_limit_M2;

        // if (ideal_torque_limit < final_torque_limit) {
        //     final_torque_limit = ideal_torque_limit;
        // } 
        // else {
        //     final_torque_limit += RECOVERY_STEP;
            
        //     if (final_torque_limit > ideal_torque_limit) {
        //         final_torque_limit = ideal_torque_limit;
        //     }
        // }
        
        // last_cmd_torque_limit_M2 = final_torque_limit;
    }

    // RCLCPP_INFO(this->get_logger(), "Joint1 torque: now=%.3f, max=%.3f; Joint2 torque: now=%.3f, limit=%.3f",
    //             filtered_load_j1, torque_joint1_max,
    //             torque_sample_joint2_now, final_torque_limit);
    return final_torque_limit;
}

// --- 初始化函数 ---
void Motor_Control::init_soft_start() {
    // 关键点：这一步是为了让软启动的起点 = 电机当前的真实位置
    // 如果不加这一步，smooth_cmd_pos_ 默认为0，电机可能从 0 猛冲到当前位置
    // 假设你有 API 能读当前角度：
    smooth_cmd_pos1_ = angle_sample_joint1; 
    smooth_cmd_pos2_ = angle_sample_joint2;

    current_step_vel1_ = 0.0f;
    current_step_vel2_ = 0.0f;

    RCLCPP_INFO(this->get_logger(), "Initializing soft start..., smooth_cmd_pos1_: %.3f, smooth_cmd_pos2_: %.3f", smooth_cmd_pos1_, smooth_cmd_pos2_);
    
    is_initialized_ = true;
}

void Motor_Control::update_profile_accel_only(float &current_pos, float &current_vel, float target_pos, float max_step, float accel_step) 
{
    float dist = target_pos - current_pos;
    float desired_vel = 0.0f;

    // --- [修改点 1] 死区判定 ---
    // 0.1 度 ≈ 0.0017 弧度
    // 我们用 0.002f (约 0.11度) 作为停止阈值
    if (std::abs(dist) < 0.002f) { 
        desired_vel = 0.0f;
        current_vel = 0.0f; 
    } 
    else {
        desired_vel = (dist > 0) ? max_step : -max_step;
    }

    // ... 下面的加速度逻辑不用变 ...
    if (current_vel < desired_vel) {
        current_vel += accel_step;
        if (current_vel > desired_vel) current_vel = desired_vel;
    } 
    else if (current_vel > desired_vel) {
        current_vel -= accel_step;
        if (current_vel < desired_vel) current_vel = desired_vel;
    }

    current_pos += current_vel;
}

void Motor_Control::move_checking()
{
    desired_position1_ = angle_sample_joint1;   desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.010*10000;
    desired_position2_ = angle_sample_joint2;   desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.030*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    
    // RCLCPP_INFO(this->get_logger(), "............Moving down............");
    // RCLCPP_INFO(this->get_logger(), "...................................");
}

void Motor_Control::move_go_left_down()
{
    if(flag_hollow_motor_rotation == true){
        move_hollow_motor_down();
    }
    
    desired_position1_ = 0.0;               desired_velocity1_ = 0.20*100;   desired_torque1_ = 0.015*10000;
    desired_position2_ = angle2_down_min;   desired_velocity2_ = 0.20*100;   desired_torque2_ = 0.030*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);

    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_left_down_right()
{
    float dieta_length = 0.0;
    int local_obstacle_count_max = 5;
    float dis_moveover_arm = 0.50;
    float pipline_width_half = pipline_width / 2.0;
    // // for test
    // pipline_width_half = 0.60;
    if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
        if(flag_local_obstacle_avoidance){
            if(dis_odom_x_obstacle_ >= dis_moveover_arm){
                // dieta_length = local_througth_width - rader_dis_left - 0.04;
                dieta_length = local_througth_width - rader_dis_left;
            }
            else{
                dieta_length = pipline_width_half - rader_dis_left;
            }   
        }
        else{
            dieta_length = pipline_width_half - rader_dis_left;
        }
        inverse_kinematics_wihtout_q2(dieta_length, arm_angle_keep_limit_lidar);
        // arm_angle_keep_limit_lidar = arm_angle_keep_limit_lidar - 3.0/180.0*M_PI - rader_angle_left/180.0*M_PI;
        arm_angle_keep_limit_lidar = arm_angle_keep_limit_lidar - 0.0/180.0*M_PI - rader_angle_left/180.0*M_PI;
    }
    else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
        if(flag_local_obstacle_avoidance){
            if(dis_odom_x_obstacle_ >= dis_moveover_arm){
                dieta_length = local_througth_width - rader_dis_right;
            }
            else{
                dieta_length = pipline_width_half - rader_dis_right;
            }   
        }
        else{
            dieta_length = pipline_width_half - rader_dis_right;
        }
        inverse_kinematics_wihtout_q2(dieta_length, arm_angle_keep_limit_lidar);
        arm_angle_keep_limit_lidar = arm_angle_keep_limit_lidar - 0.0/180.0*M_PI + rader_angle_right/180.0*M_PI;
        arm_angle_keep_limit_lidar = - arm_angle_keep_limit_lidar;
    }
    else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
        arm_angle_keep_limit_lidar = angle1_left_max;
    }
    
    desired_position1_ = arm_angle_keep_limit_lidar;   desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.040*10000;
    desired_position2_ = angle2_down_min;              desired_velocity2_ = 0.40*100;   desired_torque2_ = 0.002*10000;

    float final_torque_limit = adaptive_downforce(2, 1.0, 1.0, false);

    roller_brush_control_function(true);
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, final_torque_limit);
    // control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::move_right_down_left()
{
    if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
        desired_position1_ = angle1_right_min;   desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.040*10000;
    }
    else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
        desired_position1_ = angle1_left_max;    desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.040*10000;
    }
    else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
        desired_position1_ = angle1_right_min;   desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.040*10000;
    }
    desired_position2_ = angle2_down_min;    desired_velocity2_ = 0.40*100;   desired_torque2_ = 0.002*10000;

    float final_torque_limit = adaptive_downforce(2, 1.0, 1.0, false);

    roller_brush_control_function(false);
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, final_torque_limit);
    // control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::move_go_right_down()
{
    if(flag_hollow_motor_rotation == true){
        move_hollow_motor_left();
    }

    desired_position1_ = angle1_right_min;  desired_velocity1_ = 0.15*100;   desired_torque1_ = 0.030*10000;
    desired_position2_ = 25.0/180.0*M_PI;   desired_velocity2_ = 0.20*100;   desired_torque2_ = 0.040*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);

    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_right_down_floor_up()
{
    // 安全检查：第一次运行时同步位置
    if (!is_initialized_) {
        init_soft_start();
        return; 
    }

    // move_hollow_motor_adative(angle_sample_joint2);

    desired_position1_ = angle1_right_min;   desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.025*10000;
    desired_position2_ = angle2_up_max;      desired_velocity2_ = 0.50*100;   desired_torque2_ = 0.070*10000;
    
    // float final_torque_limit = adaptive_downforce(1, 1.0, 1.0, true);

    // // ===========================
    // // 步骤 1: 设定最终要去哪里 (终点)
    // // ===========================
    // float target_pos1 = desired_position1_; // 比如 100 度
    // float target_pos2 = desired_position2_;   // 比如 50 度

    // // ===========================
    // // 步骤 2: 设定“速度” (步长)
    // // ===========================
    // // 这是核心调参点！
    // // 含义：每次函数调用（比如每10ms），电机角度允许变化多少。
    // // 计算公式：实际速度 (度/秒) = step_per_loop * 线程频率 (Hz)
    // float step_per_loop = 0.001f; 

    // // ===========================
    // // 步骤 3: 计算这一帧的指令 (更新 smooth_cmd_pos_)
    // // ===========================
    // // 在这里，smooth_cmd_pos1_ 会从起点慢慢变成 target_pos1
    // // approach_target(smooth_cmd_pos1_, target_pos1, step_per_loop);
    // // approach_target(smooth_cmd_pos2_, target_pos2, step_per_loop);

    // // RCLCPP_INFO(this->get_logger(), "The smooth_cmd_pos1_: %.3f, smooth_cmd_pos2_: %.3f", smooth_cmd_pos1_, smooth_cmd_pos2_);


    // // [M1 横向运动] - 防翘头参数
    // // max_step = 0.005 -> 速度约 0.8 rad/s (45度/秒)
    // // accel = 0.00005  -> 需要 100帧 (0.6秒) 才能从0加速到全速 -> 极其柔和
    // float m1_max_step = 0.005f;  
    // float m1_accel    = 0.00005f; 

    // // [M2 下压运动]
    // // max_step = 0.01 -> 速度约 1.6 rad/s (90度/秒)
    // // accel = 0.0001 -> 0.6秒加速完成
    // float m2_max_step = 0.005f; 
    // float m2_accel    = 0.00001f; 

    // // 调用算法
    // update_profile_accel_only(smooth_cmd_pos1_, current_step_vel1_, target_pos1, m1_max_step, m1_accel);
    // update_profile_accel_only(smooth_cmd_pos2_, current_step_vel2_, target_pos2, m2_max_step, m2_accel);
    // // RCLCPP_INFO(this->get_logger(), "The smooth_cmd_pos1_: %.3f, smooth_cmd_pos2_: %.3f", smooth_cmd_pos1_, smooth_cmd_pos2_);

    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    // control_pos_force(M1, desired_position1_, desired_velocity1_, final_torque_limit);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);

    // control_pos_force(M1, smooth_cmd_pos1_, desired_velocity1_, final_torque_limit);
    // control_pos_force(M2, smooth_cmd_pos2_, desired_velocity2_, desired_torque2_);

    // // plan1: fixed control, did not test
    // float rad_brush = 20.0/180.0*M_PI;      //just for the brush now, if you replace the bursh with the adaptive brush, you should change this value  
    // float arm_theta2 = angle_sample_joint2 - 25.0/180.0*M_PI;
    // float arm_theta3 = acos(tan(rad_brush) * tan(arm_theta2));
    // RCLCPP_INFO(this->get_logger(), "The rad of brush: %.3f, ang: %.3f", rad_brush, arm_theta3*180/M_PI);


    // // plan2: adaptive control by tao of motor, did not test
    // acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
    // float hollow_motor_rot_pos = 90.0 - hollow_motor_abs_pos;
    // hollow_motor_rot_pos =  (hollow_motor_rot_pos > 180.0) ? (hollow_motor_rot_pos - 360.0) : 
    //                         (hollow_motor_rot_pos < -180.0) ? (hollow_motor_rot_pos + 360.0) : 
    //                         hollow_motor_rot_pos;
    // acmemach_motor_->motor_control(acme_motor_id, hollow_motor_rot_pos, 2.0, 2.0, 10, 1, this->get_sender());
}

void Motor_Control::move_floor_up_right_down()
{
    if (!is_initialized_) {
        init_soft_start();
        return; 
    }

    // move_hollow_motor_adative(angle_sample_joint2);

    desired_position1_ = angle1_right_min;   desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    if(angle_sample_joint2 > 20.0/180.0*M_PI){
        desired_position2_ = angle2_down_min;    desired_velocity2_ = 0.50*100;   desired_torque2_ = 0.030*10000;
    }
    else{
        desired_position2_ = angle2_down_min;    desired_velocity2_ = 0.50*100;   desired_torque2_ = 0.030*10000;
    }

    // float final_torque_limit = adaptive_downforce(1, 1.0, 1.0, false);

    // // ===========================
    // // 步骤 1: 设定最终要去哪里 (终点)
    // // ===========================
    // float target_pos1 = desired_position1_; // 比如 100 度
    // float target_pos2 = desired_position2_;   // 比如 50 度

    // // ===========================
    // // 步骤 2: 设定“速度” (步长)
    // // ===========================
    // // 这是核心调参点！
    // // 含义：每次函数调用（比如每10ms），电机角度允许变化多少。
    // // 计算公式：实际速度 (度/秒) = step_per_loop * 线程频率 (Hz)
    // float step_per_loop = 0.001f; 

    // // ===========================
    // // 步骤 3: 计算这一帧的指令 (更新 smooth_cmd_pos_)
    // // ===========================
    // // 在这里，smooth_cmd_pos1_ 会从起点慢慢变成 target_pos1
    // // approach_target(smooth_cmd_pos1_, target_pos1, step_per_loop);
    // // approach_target(smooth_cmd_pos2_, target_pos2, step_per_loop);

    // // RCLCPP_INFO(this->get_logger(), "The smooth_cmd_pos1_: %.3f, smooth_cmd_pos2_: %.3f", smooth_cmd_pos1_, smooth_cmd_pos2_);


    // // [M1 横向运动] - 防翘头参数
    // // max_step = 0.005 -> 速度约 0.8 rad/s (45度/秒)
    // // accel = 0.00005  -> 需要 100帧 (0.6秒) 才能从0加速到全速 -> 极其柔和
    // float m1_max_step = 0.005f;  
    // float m1_accel    = 0.00005f; 

    // // [M2 下压运动]
    // // max_step = 0.01 -> 速度约 1.6 rad/s (90度/秒)
    // // accel = 0.0001 -> 0.6秒加速完成
    // float m2_max_step = 0.005f; 
    // float m2_accel    = 0.0001f; 

    // // 调用算法
    // update_profile_accel_only(smooth_cmd_pos1_, current_step_vel1_, target_pos1, m1_max_step, m1_accel);
    // update_profile_accel_only(smooth_cmd_pos2_, current_step_vel2_, target_pos2, m2_max_step, m2_accel);
    // // RCLCPP_INFO(this->get_logger(), "The smooth_cmd_pos1_: %.3f, smooth_cmd_pos2_: %.3f", smooth_cmd_pos1_, smooth_cmd_pos2_);
    

    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    // control_pos_force(M1, desired_position1_, desired_velocity1_, final_torque_limit);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);

    // control_pos_force(M1, smooth_cmd_pos1_, desired_velocity1_, final_torque_limit);
    // control_pos_force(M2, smooth_cmd_pos2_, desired_velocity2_, desired_torque2_);

    // // plan1: fixed control, did not test
    // float rad_brush = 20.0/180.0*M_PI;      //just for the brush now, if you replace the bursh with the adaptive brush, you should change this value  
    // float arm_theta2 = angle_sample_joint2;
    // float arm_theta3 = acos(tan(rad_brush) * tan(arm_theta2));
    // RCLCPP_INFO(this->get_logger(), "The rad of brush: %.3f, ang: %.3f", rad_brush, arm_theta3*180/M_PI);


    // // plan2: adaptive control by tao of motor, did not test
    // acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
    // float hollow_motor_rot_pos = 90.0 - hollow_motor_abs_pos;
    // hollow_motor_rot_pos =  (hollow_motor_rot_pos > 180.0) ? (hollow_motor_rot_pos - 360.0) : 
    //                         (hollow_motor_rot_pos < -180.0) ? (hollow_motor_rot_pos + 360.0) : 
    //                         hollow_motor_rot_pos;
    // acmemach_motor_->motor_control(acme_motor_id, hollow_motor_rot_pos, 2.0, 2.0, 10, 1, this->get_sender());
}

void Motor_Control::move_go_floor()
{
    if(flag_hollow_motor_rotation){
        move_hollow_motor_up();
    }

    desired_position1_ = zero_pos;         desired_velocity1_ = 0.55*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = angle2_up_max;    desired_velocity2_ = 0.20*100;   desired_torque2_ = 0.070*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_floor_left()
{
    desired_position1_ = angle1_left_max;   desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.040*10000;
    desired_position2_ = angle2_up_max;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.050*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::move_floor_right()
{
    desired_position1_ = angle1_right_min;    desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.040*10000;
    desired_position2_ = angle2_up_max;       desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.050*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::move_go_floor_right()
{
    if(flag_hollow_motor_rotation){
        move_hollow_motor_up();
    }
    if(std::abs(angle_sample_joint1) >= M_PI_2){
        if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
            desired_position1_ =-M_PI;              desired_velocity1_ = 0.55*100;   desired_torque1_ = 0.020*10000;
        }
        else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
            desired_position1_ = M_PI;              desired_velocity1_ = 0.55*100;   desired_torque1_ = 0.020*10000;
        }
    }
    else{
        desired_position1_ = zero_pos;              desired_velocity1_ = 0.55*100;   desired_torque1_ = 0.020*10000;
    }
    
    desired_position2_ = angle2_up_max;    desired_velocity2_ = 0.10*100;   desired_torque2_ = 0.060*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_floor_left_right()
{
    float dieta_length = 0.0;
    float pipline_width_half = pipline_width / 2.0;
    // // for test
    // pipline_width_half = 0.60;
    
    if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
        dieta_length = pipline_width_half - rader_dis_right;
        inverse_kinematics_wihtout_q2(dieta_length, arm_angle_keep_limit_lidar);
        if(std::abs(angle_sample_joint1) >= M_PI_2){
            arm_angle_keep_limit_lidar = M_PI + arm_angle_keep_limit_lidar;
        }
        else{
            arm_angle_keep_limit_lidar = - arm_angle_keep_limit_lidar;
        }
        
    }
    else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
        dieta_length = pipline_width_half - rader_dis_left;
        inverse_kinematics_wihtout_q2(dieta_length, arm_angle_keep_limit_lidar);
        if(std::abs(angle_sample_joint1) >= M_PI_2){
            arm_angle_keep_limit_lidar = -(M_PI + arm_angle_keep_limit_lidar);
        }
        else{
            arm_angle_keep_limit_lidar = arm_angle_keep_limit_lidar;
        }
    }

    // RCLCPP_INFO(this->get_logger(), "The arm_angle_keep_limit_lidar: %.3f", arm_angle_keep_limit_lidar);
    
    desired_position1_ = arm_angle_keep_limit_lidar;   desired_velocity1_ = 0.45*100;   desired_torque1_ = 0.050*10000;
    desired_position2_ = angle2_up_max;                desired_velocity2_ = 0.60*100;   desired_torque2_ = 0.060*10000;
    
    float final_torque_limit = adaptive_downforce(2, 1.0, 1.0, false);

    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    // control_pos_force(M2, desired_position2_, desired_velocity2_, final_torque_limit);
}

void Motor_Control::move_floor_right_left()
{
    if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
        desired_position1_ = angle1_left_max;     desired_velocity1_ = 0.45*100;   desired_torque1_ = 0.050*10000;
    }
    else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
        desired_position1_ = angle1_right_min;    desired_velocity1_ = 0.45*100;   desired_torque1_ = 0.050*10000;
    }

    desired_position2_ = angle2_up_max;       desired_velocity2_ = 0.60*100;   desired_torque2_ = 0.060*10000;

    float final_torque_limit = adaptive_downforce(2, 1.0, 1.0, false);

    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    // control_pos_force(M2, desired_position2_, desired_velocity2_, final_torque_limit);
}

void Motor_Control::move_go_left_down_left()
{
    if(flag_hollow_motor_rotation == true){
        move_hollow_motor_right();
    }

    // RCLCPP_INFO(this->get_logger(), "............Moving left down left............");
    
    desired_position1_ = angle1_left_max;   desired_velocity1_ = 0.15*100;   desired_torque1_ = 0.030*10000;
    desired_position2_ = 25.0/180.0*M_PI;   desired_velocity2_ = 0.20*100;   desired_torque2_ = 0.040*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);

    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_left_down_floor_up()
{
    desired_position1_ = angle1_left_max;    desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = angle2_up_max;      desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.070*10000;

    float final_torque_limit = adaptive_downforce(1, 1.0, 1.0, true);
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    // control_pos_force(M1, desired_position1_, desired_velocity1_, final_torque_limit);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::move_floor_up_left_down()
{
    desired_position1_ = angle1_left_max;   desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    if(angle_sample_joint2 > 20.0/180.0*M_PI){
        desired_position2_ = angle2_down_min;    desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.030*10000;
    }
    else{
        desired_position2_ = angle2_down_min;    desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.030*10000;
    }

    float final_torque_limit = adaptive_downforce(1, 1.0, 1.0, false);
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    // control_pos_force(M1, desired_position1_, desired_velocity1_, final_torque_limit);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::move_up()
{
    desired_position1_ = 0.00;            desired_velocity1_ = 0.00*100;   desired_torque1_ = 0.005*10000;
    desired_position2_ = angle2_up_max;   desired_velocity2_ = 0.40*100;   desired_torque2_ = 0.040*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
	
    // RCLCPP_INFO(this->get_logger(), "............Moving up..............");
    // RCLCPP_INFO(this->get_logger(), "...................................");
}

void Motor_Control::move_left_keep_lidar()
{
    // if(flag_hollow_motor_rotation == true){
    //     hollow_motor_state_ = HollowMotorState::LEFTUP;
    // }
    float dieta_length = 0.0;
    int local_obstacle_count_max = 8;
    float pipline_width_half = pipline_width / 2.0;
    if(flag_local_obstacle_avoidance){
        if(local_obstacle_count > local_obstacle_count_max){
            dieta_length = local_througth_width - rader_dis_left - 0.04;
        }
        else{
            dieta_length = pipline_width_half - rader_dis_left;
        }   
    }
    else{
        dieta_length = pipline_width_half - rader_dis_left;
    }
    RCLCPP_INFO(this->get_logger(), "The left rader distance: %d", local_obstacle_count);
    RCLCPP_INFO(this->get_logger(), "The dieta length for local obstacle avoidance: %.3f", dieta_length);
    
    // 0.33 0.46  0.218
    //      50°   21°       0.60722621942365311092874344162339
    // float rad_calc_ = 0.0;
    // inverse_kinematics(dieta_length, 0.0, rad_calc_);
    // RCLCPP_INFO(this->get_logger(), "The rad is : %.3f", rad_calc_*180.0/M_PI);
    // arm_angle_keep_limit_lidar = rad_calc_ - 20.0/180.0*M_PI;
    // RCLCPP_INFO(this->get_logger(), "The calc of the rad is : %.3f", arm_angle_keep_limit_lidar*180/M_PI);
    
    inverse_kinematics_wihtout_q2(dieta_length, arm_angle_keep_limit_lidar);
    // inverse_kinematics(dieta_length, 0.0, arm_angle_keep_limit_lidar);
    // arm_angle_keep_limit_lidar = arm_angle_keep_limit_lidar - 7.0/180.0*M_PI - rader_angle_left/180.0*M_PI;
    // arm_angle_keep_limit_lidar = arm_angle_keep_limit_lidar + rader_angle_left/180.0*M_PI;
    arm_angle_keep_limit_lidar = arm_angle_keep_limit_lidar - 3.0/180.0*M_PI - rader_angle_left/180.0*M_PI;
    desired_position1_ = arm_angle_keep_limit_lidar;   desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.015*10000;
    desired_position2_ = angle2_up_max;                desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.020*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    // flag_hollow_motor_rotation = false;
}

void Motor_Control::move_left_keep()
{
    desired_position1_ = arm_angle_keep_limit;   desired_velocity1_ = 0.70*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = angle2_up_max;          desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.030*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::move_left()
{
    if(flag_hollow_motor_rotation == true){
        hollow_motor_state_ = HollowMotorState::LEFTUP;
    }
    if(hollow_motor_state_ == HollowMotorState::NONE){
        desired_position1_ = angle1_left_max;   desired_velocity1_ = 0.70*100;   desired_torque1_ = 0.015*10000;
        desired_position2_ = angle2_up_max;     desired_velocity2_ = 0.50*100;   desired_torque2_ = 0.020*10000;

        control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
        control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);

        // RCLCPP_INFO(this->get_logger(), "............Moving left............");
        // RCLCPP_INFO(this->get_logger(), "...................................");
    }
    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_left_down()
{
    if(flag_hollow_motor_rotation == true){
        hollow_motor_state_ = HollowMotorState::LEFTUP_LIDAR;
    }
    if(hollow_motor_state_ == HollowMotorState::NONE){
        desired_position1_ = arm_angle_keep_limit_lidar;   desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.015*10000;
        desired_position2_ = angle2_down_min;              desired_velocity2_ = 0.80*100;   desired_torque2_ = 0.020*10000;
    
        control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
        control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    }
    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_down()
{
    if(flag_hollow_motor_rotation == true){
        hollow_motor_state_ = HollowMotorState::LEFTDOWN;
    }
    if(hollow_motor_state_ == HollowMotorState::NONE){
        if(angle_sample_joint2 > angle2_up_set + 0.04)     //left up
        {    
            desired_position1_ = angle1_left_max;   desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.015*10000;
        }
        else
        {    
            desired_position1_ = angle1_left_max;   desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.015*10000;
        }
        // desired_position1_ = angle1_left_set;   desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.010*10000;
        desired_position2_ = angle2_down_min;   desired_velocity2_ = 0.65*100;   desired_torque2_ = 0.030*10000;

        control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
        control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
        
        // RCLCPP_INFO(this->get_logger(), "............Moving down............");
        // RCLCPP_INFO(this->get_logger(), "...................................");
    }
    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_right_up()
{
    if(flag_hollow_motor_rotation == true){
        hollow_motor_state_ = HollowMotorState::RIGHTDOWN_LIDAR;
    }
    if(hollow_motor_state_ == HollowMotorState::NONE){
        // inverse_kinematics(rader_dis_right, angle_sample_joint2, arm_angle_keep_limit_lidar);
        desired_position1_ =-arm_angle_keep_limit_lidar;   desired_velocity1_ = 0.20*100;   desired_torque1_ = 0.015*10000;
        desired_position2_ = angle2_up_max;                desired_velocity2_ = 0.80*100;   desired_torque2_ = 0.030*10000;
        
        control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
        control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    }

    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_right_keep_lidar()
{
    float dieta_length = 0.0;
    int local_obstacle_count_max = 8;
    float pipline_width_half = pipline_width / 2.0;

    if(flag_hollow_motor_rotation == true){
        hollow_motor_state_ = HollowMotorState::RIGHTDOWN;
    }
    if(hollow_motor_state_ == HollowMotorState::NONE){
        if(flag_local_obstacle_avoidance){
            if(local_obstacle_count > local_obstacle_count_max){
                dieta_length = local_througth_width - rader_dis_right;
            }
            else{
                dieta_length = pipline_width_half - rader_dis_right;
            }   
        }
        else{
            dieta_length = pipline_width_half - rader_dis_right;
        }

        RCLCPP_INFO(this->get_logger(), "The left rader distance: %d", local_obstacle_count);
        RCLCPP_INFO(this->get_logger(), "The dieta length for local obstacle avoidance: %.3f", dieta_length);
    
        inverse_kinematics_wihtout_q2(dieta_length, arm_angle_keep_limit_lidar);
        // inverse_kinematics(dieta_length, 0.0, arm_angle_keep_limit_lidar);
        // arm_angle_keep_limit_lidar = arm_angle_keep_limit_lidar - 3.0/180.0*M_PI - rader_angle_right/180.0*M_PI;
        // arm_angle_keep_limit_lidar = arm_angle_keep_limit_lidar -4.0/180.0*M_PI + rader_angle_right/180.0*M_PI;
        desired_position1_ =-arm_angle_keep_limit_lidar;   desired_velocity1_ = 0.40*100;   desired_torque1_ = 0.025*10000;
        desired_position2_ = angle2_down_min;              desired_velocity2_ = 0.50*100;   desired_torque2_ = 0.010*10000;
        
        control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
        control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    }

    flag_hollow_motor_rotation = false;  
}

void Motor_Control::move_right_keep()
{
    if(flag_hollow_motor_rotation == true){
        hollow_motor_state_ = HollowMotorState::RIGHTDOWN;
    }
    if(hollow_motor_state_ == HollowMotorState::NONE){
        desired_position1_ =-arm_angle_keep_limit;   desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.025*10000;
        desired_position2_ = angle2_down_min;        desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.010*10000;
        
        control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
        control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    }
    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_right() 
{
    if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT || car_move_area_ == Car_Move_State_Back::CAR_MOVE_MIDDLE){
        if(flag_hollow_motor_rotation == true){
            hollow_motor_state_ = HollowMotorState::LEFTDOWN_LIDAR;
        }
        if(hollow_motor_state_ == HollowMotorState::NONE){
            desired_position1_ = angle1_right_min;      desired_velocity1_ = 0.20*100;   desired_torque1_ = 0.025*10000;
            desired_position2_ = angle2_down_min;       desired_velocity2_ = 0.10*100;   desired_torque2_ = 0.010*10000;

            control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
            control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
        }

        flag_hollow_motor_rotation = false;
    }
    else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
        if(flag_hollow_motor_rotation == true){
            hollow_motor_state_ = HollowMotorState::LEFTDOWN_LIDAR;
        }
        if(hollow_motor_state_ == HollowMotorState::NONE){
            desired_position1_ = angle1_right_min;      desired_velocity1_ = 0.40*100;   desired_torque1_ = 0.025*10000;
            desired_position2_ = angle2_down_min;       desired_velocity2_ = 0.40*100;   desired_torque2_ = 0.010*10000;

            control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
            control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
        }

        flag_hollow_motor_rotation = false;
    }
    else{
        if(hollow_motor_state_ == HollowMotorState::NONE){
            desired_position1_ = angle1_right_min;      desired_velocity1_ = 0.40*100;   desired_torque1_ = 0.025*10000;
            desired_position2_ = angle2_down_min;       desired_velocity2_ = 0.40*100;   desired_torque2_ = 0.010*10000;

            control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
            control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
        }
    }
}

void Motor_Control::move_rightup()
{
    if(flag_hollow_motor_rotation == true){
        hollow_motor_state_ = HollowMotorState::RIGHTUP;
    }
    if(hollow_motor_state_ == HollowMotorState::NONE){
        if(angle_sample_joint2 > angle2_up_set + 0.04)     //right up
        {
            desired_position1_ = angle1_right_min;   desired_velocity1_ = 0.40*100;   desired_torque1_ = 0.010*10000;
        }    
        else                                        //right down
        {
            desired_position1_ = angle1_right_min;   desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.010*10000;
        }                                     
        
        // desired_position1_ =-angle1_right_set;   desired_velocity1_ = 0.50*100;   desired_torque1_ =-0.020*10000;
        desired_position2_ = angle2_up_max;   desired_velocity2_ = 0.70*100;   desired_torque2_ = 0.080*10000;

        control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
        control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
        
        // RCLCPP_INFO(this->get_logger(), "............Moving rightup............");
        // RCLCPP_INFO(this->get_logger(), "......................................");
    }
    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_upleft()
{
    if(flag_hollow_motor_rotation == true){
        if(car_move_area_ == 3){
            hollow_motor_state_ = HollowMotorState::RIGHTUP_LIDAR;
        }
        else{
            hollow_motor_state_ = HollowMotorState::LEFTUP;
        }
    }
    if(hollow_motor_state_ == HollowMotorState::NONE){
        desired_position1_ = 0.00;              desired_velocity1_ = 0.70*100;   desired_torque1_ = 0.030*10000;
        desired_position2_ = angle2_up_max;     desired_velocity2_ = 0.35*100;   desired_torque2_ = 0.030*10000;

        control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
        control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);

        // RCLCPP_INFO(this->get_logger(), "............Moving RIGHT TO left............");
        // RCLCPP_INFO(this->get_logger(), "...................................");
    }
    flag_hollow_motor_rotation = false;
}

void Motor_Control::move_finish()
{
    desired_position1_ = 0.00;                        desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.030*10000;
    desired_position2_ = angle2_up_set_auto - 0.15;   desired_velocity2_ = 0.50*100;   desired_torque2_ = 0.050*10000;

    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::move_restore_init()
{
    if(flag_arm_postive_){
        if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_LEFT){
            desired_position1_ = -M_PI;  desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.030*10000;
        }
        else if(car_move_area_ == Car_Move_State_Back::CAR_MOVE_RIGHT){
            desired_position1_ = M_PI;   desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.030*10000;
        }     
    }
    else{
        desired_position1_ = 0.00;   desired_velocity1_ = 0.50*100;   desired_torque1_ = 0.030*10000;
    }

    // move_hollow_motor_up();

    desired_position2_ = angle2_up_set_auto - 10.0/180.0*M_PI;     desired_velocity2_ = 0.50*100;   desired_torque2_ = 0.060*10000;

    // desired_position1_ = 0.0;
    // desired_position2_ = 25.0/180.0*M_PI;

    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::move_stop()
{
    desired_position1_ = angle_sample_joint1;   desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.010*10000;
    desired_position2_ = angle_sample_joint2;   desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.050*10000;
    
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

void Motor_Control::move_keep_stay()
{
    desired_position1_ = angle_sample_joint1_now;        desired_velocity1_ = 0.45*100;   desired_torque1_ = 0.015*10000;
    desired_position2_ = angle_sample_joint2_now;        desired_velocity2_ = 0.50*100;   desired_torque2_ = 0.065*10000;
 
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);

    // std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
    // float hollow_motor_rot_pos = 180.0 - hollow_motor_abs_pos;
    // hollow_motor_rot_pos =  (hollow_motor_rot_pos > 180.0) ? (hollow_motor_rot_pos - 360.0) : 
    //                         (hollow_motor_rot_pos < -180.0) ? (hollow_motor_rot_pos + 360.0) : 
    //                         hollow_motor_rot_pos;
    // acmemach_motor_->motor_control(acme_motor_id, hollow_motor_rot_pos, 2.0, 0.5, 1, 1, this->get_sender());
}

void Motor_Control::move_U_turn()
{
    float M2_zero_pos = angle2_up_set_auto - 0.20;    
    float start_yaw_calc_ = start_yaw_ * 180.0 / M_PI;
    // RCLCPP_INFO(this->get_logger(), "The start yaw1 angle: %.3f", start_yaw_);
    if(start_yaw_calc_ < 0.0f)
        start_yaw_calc_ = start_yaw_calc_ + 360.0f;
        
    // RCLCPP_INFO(this->get_logger(), "The start yaw angle: %.3f", start_yaw_calc_);

    double diff = imu_data_current_ - start_yaw_calc_;

    double rad_2_calc = normalizeAngleDifference((diff));
    // double rad_2_calc = normalizeAngle_0_to_360((diff));

    const double SAFE_LIMIT = 180.0;
    
    if (std::abs(last_safe_val_) > 90.0) { 
        if ((rad_2_calc * last_safe_val_) < 0) {
            if (rad_2_calc > 0) rad_2_calc -= 360.0;
            else rad_2_calc += 360.0;
        }
    }

    if (std::abs(rad_2_calc) <= SAFE_LIMIT) {
        last_safe_val_ = rad_2_calc;
    } 
    else {
        if (last_safe_val_ >= 0.0) {
            rad_2_calc = SAFE_LIMIT;
        } else {
            rad_2_calc = -SAFE_LIMIT;
        }
    }

    // RCLCPP_INFO(this->get_logger(), "The imu_data_current_ yaw angle: %.3f", imu_data_current_);

    // RCLCPP_INFO(this->get_logger(), "............Moving U turn............");
    // RCLCPP_INFO(this->get_logger(), ".......................................");
    // RCLCPP_INFO(this->get_logger(), "The rad_2_calc yaw angle: %.3f", rad_2_calc);

    // RCLCPP_INFO(this->get_logger(), "The init yaw angle: %.3f", init_rad_arm_);
    rad_2_calc = init_rad_arm_ - rad_2_calc * M_PI / 180.0;
    // RCLCPP_INFO(this->get_logger(), "The imu_data_current_ yaw angle: %.3f", imu_data_current_);
    // RCLCPP_INFO(this->get_logger(), "The rad_2_calc yaw angle: %.3f", rad_2_calc);
    if(rad_2_calc >= M_PI){
        rad_2_calc = M_PI;
    }
    else if(rad_2_calc <= -M_PI){
        rad_2_calc = -M_PI;
    }


    desired_position1_ = rad_2_calc;    desired_velocity1_ = 0.45*100;   desired_torque1_ = 0.030*10000;
    desired_position2_ = M2_zero_pos;   desired_velocity2_ = 0.50*100;   desired_torque2_ = 0.060*10000;
 
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
}

bool Motor_Control::move_overcoming_obstacles()
{
    RCLCPP_INFO(this->get_logger(), "............Moving obstacle............");
    RCLCPP_INFO(this->get_logger(), ".......................................");
    if(arm_stuck_obstacle_ == Arm_Stuck_Obstacle::OBSTACLE_UP_LEFT_RIGHT){
        move_overcoming_obstacles_up_left_right();
    }
    else if(arm_stuck_obstacle_ == Arm_Stuck_Obstacle::OBSTACLE_UP_RIGHT_LEFT){
        move_overcoming_obstacles_up_right_left();
    }
    else if(arm_stuck_obstacle_ == Arm_Stuck_Obstacle::OBSTACLE_DOWN_LEFT_RIGHT){
        move_overcoming_obstacles_down_left_right();
    }
    else if(arm_stuck_obstacle_ == Arm_Stuck_Obstacle::OBSTACLE_DOWN_RIGHT_LEFT){
        move_overcoming_obstacles_down_right_left();
    }
    else if(arm_stuck_obstacle_ == Arm_Stuck_Obstacle::OBSTACLE_LEFT_UP_DOWN){
        move_overcoming_obstacles_left_up_down();
    }
    else if(arm_stuck_obstacle_ == Arm_Stuck_Obstacle::OBSTACLE_LEFT_DOWN_UP){
        move_overcoming_obstacles_left_down_up();
    }
    else if(arm_stuck_obstacle_ == Arm_Stuck_Obstacle::OBSTACLE_RIGHT_UP_DOWN){
        move_overcoming_obstacles_right_up_down();
    }
    else if(arm_stuck_obstacle_ == Arm_Stuck_Obstacle::OBSTACLE_RIGHT_DOWN_UP){
        move_overcoming_obstacles_right_down_up();
    }
    else{
        RCLCPP_WARN(this->get_logger(), "The last state is invalid, cannot overcome the obstacle.");
        return false;
    }

    arm_stuck_obstacle_ = Arm_Stuck_Obstacle::OBSTACLE_NOTHING;
    return true;
}

void Motor_Control::controlLoop()
{
    std::lock_guard<std::mutex> lock(mtx_);
    auto now = this->now();
    float dt = 0.0f;

    if (last_update_time_.nanoseconds() == 0) {
        last_update_time_ = now;
        return;
    }

    dt = (now - last_update_time_).seconds();
    last_update_time_ = now;

    // RCLCPP_INFO(this->get_logger(), "Received dt: %.3f", dt);

    // auto mode
    if(is_auto_mode_)
    {
        // only go in once on the first time 
        if(last_mode_ != Control_Mode::POS_FORCE_MODE || is_auto_mode_init_)
        {
            RCLCPP_INFO(this->get_logger(), "Switch the arm mode to auto mode .");
            current_state_ = MoveState::CHECKING;
            flag_trajectory_tracking = false;
            flag_arm_homing_complete = false;
            flag_calculate_size = false;
            switchControlMode(M1, Control_Mode::POS_FORCE_MODE);
            switchControlMode(M2, Control_Mode::POS_FORCE_MODE);
            if(hollow_motor_abs_pos <= 178 || hollow_motor_abs_pos >= 182){
                RCLCPP_INFO(this->get_logger(), "The hollow motor is at the initial position.");
                move_hollow_motor_up();
            }
            control_pos_force(M1, 0.00,            0.2*100, 0.04*10000);
            control_pos_force(M2, 25.0/180.0*M_PI, 0.2*100, 0.05*10000);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            // while(!flag_arm_homing_complete && is_auto_mode_ && rclcpp::ok()){
            //     std::this_thread::sleep_for(std::chrono::milliseconds(50));
            // }

            last_mode_ = Control_Mode::POS_FORCE_MODE;
            is_auto_mode_init_ = false;
            // car_move_status_last_ = true;
            // flag_arm_clean_status = false;
            // rotation_counts_ = 0;
            // std::this_thread::sleep_for(std::chrono::milliseconds(3500));

            // //reset the state of arm 
            // arm_clean_area_set_ = NOTHING;

            // // let arm move up to check the height of pipeline
            // flag_calculate_size = true;
        }

        if(flag_arm_homing_complete && !flag_trajectory_tracking ){
            // last_mode_ = Control_Mode::POS_FORCE_MODE;
            // is_auto_mode_init_ = false;
            car_move_status_last_ = true;
            flag_arm_clean_status = false;
            rotation_counts_ = 0;
            // std::this_thread::sleep_for(std::chrono::milliseconds(3500));

            //reset the state of arm 
            arm_clean_area_set_ = NOTHING;

            arm_clean_single_side_ = ARM_CLEAN_LEFT_SIDE;

            // let arm move up to check the height of pipeline
            flag_calculate_size = true;

            is_auto_mode_change_init_ = false;

            clean_task_result_.clear();
        }

        if(flag_trajectory_tracking){
            std::lock_guard<std::mutex> lock(mtx_calc_height_);
            trajectory_tracking();
        }   
    }
    else //manul mode
    {
        if(car_operation_mode_ == 5){
            move_U_turn();
            flag_U_turn_complete_ = true;
        }
        else{
            if(last_mode_ != Control_Mode::POS_FORCE_MODE || !is_auto_mode_init_ || flag_U_turn_complete_)
            {
                // std::lock_guard<std::mutex> lock(mtx_);
                RCLCPP_INFO(this->get_logger(), "Switch the arm mode to manul mode.");
                switchControlMode(M1, Control_Mode::POS_FORCE_MODE);
                switchControlMode(M2, Control_Mode::POS_FORCE_MODE);
                float target_M1 = 0.0;
                if(flag_arm_postive_){
                    if(angle_sample_joint1 > M_PI_2){
                        target_M1 = M_PI;
                        RCLCPP_INFO(this->get_logger(), "go to M_PI");
                    }
                    else if(angle_sample_joint1 < -M_PI_2){
                        target_M1 = -M_PI;
                        RCLCPP_INFO(this->get_logger(), "go to -M_PI");
                    }
                }
                else{
                    target_M1 = 0.0;
                    RCLCPP_INFO(this->get_logger(), "go to zero");
                }
                control_pos_force(M1, target_M1,       0.2*100, 0.04*10000);
                control_pos_force(M2, 25.0/180.0*M_PI, 0.2*100, 0.05*10000);
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                // p_v_position1 = angle_sample_joint1;
                // p_v_position2 = angle_sample_joint2;
                p_v_position1 = target_M1;
                p_v_position2 = 25.0/180.0*M_PI;
                arm_clean_area_set_ = NOTHING;
                flag_arm_clean_status = false;
                last_mode_ = Control_Mode::POS_FORCE_MODE;
                is_auto_mode_init_ = true;
                flag_trajectory_tracking = false;

                flag_U_turn_complete_ = false;
                is_auto_mode_change_init_ = true;
                arm_clean_single_side_ = ARM_CLEAN_NOTHING_SIDE;
                
                arm_init_finish_ = false;
                task_status_ = -1;
                pipe_type_ = -1;
            }
            
            // RCLCPP_INFO(this->get_logger(), "Auto mode is disabled.");
            // RCLCPP_INFO(this->get_logger(), "...............................................");
            // manual control of the motor zhongkong
            float vel = 3.0;
            float torque = 4.0;
            uint16_t kp = 10.0;
            uint16_t kd = 1.0;
            float hollow_motor_position = 90;

            // p_v_velocity1 = 0.5, p_v_velocity2 = 0.5;
            if(arm_speed_gear_ == 1){
                p_v_velocity1 = 0.3, p_v_velocity2 = 0.3;
            }
            else if(arm_speed_gear_ == 2){
                p_v_velocity1 = 0.6, p_v_velocity2 = 0.6;
            }
            else if(arm_speed_gear_ == 3){
                p_v_velocity1 = 1.0, p_v_velocity2 = 1.0;
                vel = 3.0;
                hollow_motor_position = 360.0;
            }
            
            float p_v_velocity1_calc = arm_yaw_cmd_kp_ * p_v_velocity1;
            float p_v_velocity2_calc = arm_pitch_cmd_kp_ * p_v_velocity2;
            // RCLCPP_INFO(this->get_logger(), "Received desired_velocity1_: %.3f", p_v_velocity1_calc);
            // RCLCPP_INFO(this->get_logger(), "Received desired_velocity2_: %.3f", p_v_velocity2_calc);
            if(p_v_velocity1_calc * p_v_velocity1_last < 0.0f) 
                p_v_velocity1_calc = 0.0;
            if(p_v_velocity2_calc * p_v_velocity2_last < 0.0f) 
                p_v_velocity2_calc = 0.0; 
            float delta_pos1 = p_v_velocity1_calc * dt;
            p_v_position1 += delta_pos1;
            float delta_pos2 = p_v_velocity2_calc * dt;
            p_v_position2 += delta_pos2;

            const float kBaseErrorLimit = 0.05f; 
            const float kDynamicFactor = 2.0f;

            float current_actual_pos1 = angle_sample_joint1;
            float current_actual_pos2 = angle_sample_joint2;

            float max_allowed_error1 = kBaseErrorLimit + (kDynamicFactor * std::abs(delta_pos1));
            float max_allowed_error2 = kBaseErrorLimit + (kDynamicFactor * std::abs(delta_pos2));
           
            float error1 = p_v_position1 - current_actual_pos1;
            float error2 = p_v_position2 - current_actual_pos2;

            if (error1 > max_allowed_error1 && arm_yaw_cmd_kp_ != 0) {
                p_v_position1 = current_actual_pos1 + max_allowed_error1;
            } 
            else if (error1 < -max_allowed_error1 && arm_yaw_cmd_kp_ != 0) {
                p_v_position1 = current_actual_pos1 - max_allowed_error1;
            }
            if (error2 > max_allowed_error2 && arm_pitch_cmd_kp_ != 0) {
                p_v_position2 = current_actual_pos2 + max_allowed_error2;
            } 
            else if (error2 < -max_allowed_error2 && arm_pitch_cmd_kp_ != 0) {
                p_v_position2 = current_actual_pos2 - max_allowed_error2;
            } 

            // RCLCPP_INFO(this->get_logger(), "Received desired_position1_: %.3f", p_v_position1);
            // RCLCPP_INFO(this->get_logger(), "Received desired_position2_: %.3f", p_v_position2);
            p_v_velocity1_last = p_v_velocity1_calc;
            p_v_velocity2_last = p_v_velocity2_calc;

            if(p_v_position1 > max_pos1) p_v_position1 = max_pos1;
            if(p_v_position1 < min_pos1) p_v_position1 = min_pos1;
            if(p_v_position2 < min_pos2) p_v_position2 = min_pos2;
            if(p_v_position2 > max_pos2) p_v_position2 = max_pos2;

            // control_pos_vel(M1, p_v_position1, 0.5);
            // control_pos_vel(M2, p_v_position2, 0.5);
            
            // RCLCPP_INFO(this->get_logger(), "Received desired_position1_: %.3f", p_v_position1);
            // RCLCPP_INFO(this->get_logger(), "Received desired_position2_: %.3f", p_v_position2);
            // {
            //     // std::lock_guard<std::mutex> lock(mtx_);
            //     control_pos_force(M1, p_v_position1, 0.5*100, 0.03*10000);
            //     control_pos_force(M2, p_v_position2, 0.5*100, 0.05*10000);
            // }

            control_pos_force(M1, p_v_position1, 0.5*100, 0.04*10000);
            control_pos_force(M2, p_v_position2, 0.5*100, 0.07*10000);
            
            if(is_hollow_motor_left_cmd_last_ != is_hollow_motor_left_cmd_)
            {
                hollow_motor_cmd_count_++;
                acmemach_motor_->motor_control(acme_motor_id, hollow_motor_position, vel, torque, kp, kd, this->get_sender());
                acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
            }
            if(is_hollow_motor_right_cmd_last_ != is_hollow_motor_right_cmd_)
            {
                // hollow_motor_cmd_count_--;
                // acmemach_motor_->motor_control(acme_motor_id, -hollow_motor_position, vel, torque, kp, kd, this->get_sender());
                // acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
                // // flag_debug_circle_once_ = !flag_debug_circle_once_;
            }
            is_hollow_motor_left_cmd_last_ = is_hollow_motor_left_cmd_;
            is_hollow_motor_right_cmd_last_ = is_hollow_motor_right_cmd_;
            // RCLCPP_INFO(this->get_logger(), "Received hollow_motor_cmd_count_: %d", hollow_motor_cmd_count_);

            // float rad_up_now = angle_sample_joint2 - rad_init;
            // float length_arm_xz = length_arm * cos(rad_up_now);
            // float angle_clac_right = calculateMaxRotationAngle(length_arm_xz, dis_offset, rader_dis_right);
            // float angle_clac_left = calculateMaxRotationAngle(length_arm_xz, dis_offset, rader_dis_left);
            // RCLCPP_INFO(this->get_logger(), "The max right angle of calc is : %.3f, the max left angle of calc is : %.3f", angle_clac_right*180/M_PI, angle_clac_left*180/M_PI);
            // RCLCPP_INFO(this->get_logger(), "The version of calc : the max right angle of calc is : %.3f, the max left angle of calc is : %.3f", angle_clac_right*180/M_PI - rader_angle_right, angle_clac_left*180/M_PI + rader_angle_left);

            // // float angle_left_test = 0.0;
            // // inverse_kinematics(0.70 - rader_dis_left, angle_sample_joint2, angle_left_test);
            // // float angle_right_test = 0.0;
            // // inverse_kinematics(rader_dis_right, angle_sample_joint2, angle_right_test);
            // // RCLCPP_INFO(this->get_logger(), "The test left angle of calc is : %.3f, the test right angle of calc is : %.3f", angle_left_test*180/M_PI, angle_right_test*180/M_PI);

            // float angle_left_test = 0.0;    float angle_right_test = 0.0;
            // inverse_kinematics_wihtout_q2(0.46 - rader_dis_left, angle_right_test);
            // inverse_kinematics_wihtout_q2(0.46 - rader_dis_right, angle_left_test);
            // RCLCPP_INFO(this->get_logger(), "The calc left angle of calc is : %.3f, the test right angle of calc is : %.3f", angle_left_test*180/M_PI, angle_right_test*180/M_PI);

            // float angle_left_test = 0.0;    float angle_right_test = 0.0;
            // inverse_kinematics(rader_dis_right, 0.0, angle_right_test);
            // // angle_right_test = angle_right_test - rader_angle_left/180.0*M_PI;
            // inverse_kinematics(rader_dis_left, 0.0, angle_left_test);
            // RCLCPP_INFO(this->get_logger(), "The calc left angle of calc is : %.3f, the test right angle of calc is : %.3f", angle_left_test*180/M_PI, angle_right_test*180/M_PI);
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(1000/control_freq_)); 
    }
}

void Motor_Control::trajectory_tracking()
{
	// RCLCPP_INFO(this->get_logger(), "............trajectory_tracking test............");

    switch(current_state_) {
        case MoveState::CHECKING:
                move_checking();
            break;

        case MoveState::GO_LEFT_DOWN:
                move_go_left_down();
            break;

        case MoveState::GO_RIGHT_DOWN:
                move_go_right_down();
            break;

        case MoveState::GO_FLOOR:
                move_go_floor();
            break;

        case MoveState::GO_FLOOR_RIGHT:
                move_go_floor_right();
            break;

        case MoveState::GO_LEFT_DOWN_LEFT:
                move_go_left_down_left();
            break;

        case MoveState::LEFT_DOWN_RIGHT:
                move_left_down_right();
            break;

        case MoveState::RIGHT_DOWN_LEFT:
                move_right_down_left();
            break;

        case MoveState::RIGHT_DOWN_FLOOR_UP:
                move_right_down_floor_up();
            break;

        case MoveState::FLOOR_UP_RIGHT_DOWN:
                move_floor_up_right_down();
            break;

        case MoveState::FLOOR_LEFT:
                move_floor_left();
            break;

        case MoveState::FLOOR_RIGHT:
                move_floor_right();
            break;
        
        case MoveState::FLOOR_LEFT_RIGHT:
                move_floor_left_right();
            break;

        case MoveState::FLOOR_RIGHT_LEFT:
                move_floor_right_left();
            break;

        case MoveState::LEFT_DOWN_FLOOR_UP:
                move_left_down_floor_up();
            break;

        case MoveState::FLOOR_UP_LEFT_DOWN:
                move_floor_up_left_down();
            break;

        case MoveState::UP:
                move_up();
            break;

        case MoveState::LEFT_KEEP_LIDAR:
                move_left_keep_lidar();
            break;

        case MoveState::LEFT_KEEP:
                move_left_keep();
            break;

        case MoveState::LEFT:
                move_left();
            break;

        case MoveState::LEFT_DOWN:
                move_left_down();
            break; 

        case MoveState::DOWN:
                move_down();
            break;

        case MoveState::RIGHT_UP:
                move_right_up();
            break; 

        case MoveState::RIGHT_KEEP_LIDAR:
                move_right_keep_lidar();
            break;

        case MoveState::RIGHT_KEEP:
                move_right_keep();
            break;
        
        case MoveState::RIGHT:
                move_right();
            break;

		case MoveState::RIGHTUP:
                move_rightup();
            break;

        case MoveState::UPLEFT:
                move_upleft();
            break;

        case MoveState::STUCK:
                // flag_stuck = true;
                // move_overcoming_obstacles();
            break;

        case MoveState::U_TURN:
                move_U_turn();
            break;

        case MoveState::FINISHED:
                move_finish();
            break;

        case MoveState::RESTORE_INIT:
                move_restore_init();
            break;

        case MoveState::STOP:
                move_stop();
            break;

        case MoveState::KEEP_STAY:
                move_keep_stay();
            break;
    }
}

void Motor_Control::move_hollow_motor_left()
{
    acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
    float hollow_motor_rot_pos = 90.0 - hollow_motor_abs_pos;
    hollow_motor_rot_pos =  (hollow_motor_rot_pos > 180.0) ? (hollow_motor_rot_pos - 360.0) : 
                            (hollow_motor_rot_pos < -180.0) ? (hollow_motor_rot_pos + 360.0) : 
                            hollow_motor_rot_pos;
    acmemach_motor_->motor_control(acme_motor_id, hollow_motor_rot_pos, 2.0, 4.0, 5.0, 1.0, this->get_sender());
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
}

void Motor_Control::move_hollow_motor_up()
{
    acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
    float hollow_motor_rot_pos = 180.0 - hollow_motor_abs_pos;
    hollow_motor_rot_pos =  (hollow_motor_rot_pos > 180.0) ? (hollow_motor_rot_pos - 360.0) : 
                            (hollow_motor_rot_pos < -180.0) ? (hollow_motor_rot_pos + 360.0) : 
                            hollow_motor_rot_pos;
    acmemach_motor_->motor_control(acme_motor_id, hollow_motor_rot_pos, 3.0, 4.0, 5.0, 2.0, this->get_sender());
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
}

void Motor_Control::move_hollow_motor_right()
{
    acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
    float hollow_motor_rot_pos = 270 - hollow_motor_abs_pos;
    hollow_motor_rot_pos =  (hollow_motor_rot_pos > 180.0) ? (hollow_motor_rot_pos - 360.0) : 
                            (hollow_motor_rot_pos < -180.0) ? (hollow_motor_rot_pos + 360.0) : 
                            hollow_motor_rot_pos;
    acmemach_motor_->motor_control(acme_motor_id, hollow_motor_rot_pos, 2.0, 2.0, 5.0, 1.0, this->get_sender());
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
}

void Motor_Control::move_hollow_motor_down()
{
    acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());
    float hollow_motor_rot_pos = 360 - hollow_motor_abs_pos;
    hollow_motor_rot_pos =  (hollow_motor_rot_pos > 180.0) ? (hollow_motor_rot_pos - 360.0) : 
                            (hollow_motor_rot_pos < -180.0) ? (hollow_motor_rot_pos + 360.0) : 
                            hollow_motor_rot_pos;
    acmemach_motor_->motor_control(acme_motor_id, hollow_motor_rot_pos, 3.0, 4.0, 10, 2.0, this->get_sender());
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
}

void Motor_Control::move_hollow_motor_adative(float pitch_rad)
{
    float pitch_angle = pitch_rad * 180.0 / M_PI;
    pitch_angle = pitch_angle <= 0.0 ? 0.0 : pitch_angle; 

    float roll = 90.0;
    if (pitch_angle > 20.0){
        roll = -0.605 * pitch_angle + 100.0;
    }
    else{
        roll = -0.605 * pitch_angle + 110.0;
    }
    
    
    float roll_need = 0.0;

    // RCLCPP_INFO(this->get_logger(), "The pitch angle is : %.3f, The roll angle is : %.3f", pitch_angle, roll);

    // acmemach_motor_->motor_enable(acme_motor_id, this->get_sender());

    // RCLCPP_INFO(this->get_logger(), "The roll angle is : %.3f, the last roll angle is : %.3f", roll, roll_last);
    float roll_delta = roll - roll_last;
    
    roll_need =  (roll_delta > 180.0) ? (roll_delta - 360.0) : 
                (roll_delta < -180.0) ? (roll_delta + 360.0) : 
                roll_delta;

    if(std::abs(roll_delta) > 2.0){
        acmemach_motor_->motor_control(acme_motor_id, roll_need, 4.0, 4.0, 5.0, 1.0, this->get_sender());
        // RCLCPP_INFO(this->get_logger(), "The hollow motor rotate angle is : %.3f, the hollow_motor_abs_pos is : %.3f", roll, hollow_motor_abs_pos);
        // RCLCPP_INFO(this->get_logger(), "Test for the hollow motor adaptive control, the roll change is too large, skip this command.");
        roll_last = roll;
        return ;
    }
    // RCLCPP_INFO(this->get_logger(), "The hollow motor rotate angle is : %.3f, the hollow_motor_abs_pos is : %.3f", roll, hollow_motor_abs_pos);
    // RCLCPP_INFO(this->get_logger(), "Test for outside............");
    // if(std::abs(hollow_motor_abs_pos) - 1.0 >  roll_last){
    //     roll_last = hollow_motor_abs_pos;
    // }
    
    // RCLCPP_INFO(this->get_logger(), "The hollow motor rotate angle is : %.3f, the hollow_motor_abs_pos is : %.3f", roll, hollow_motor_abs_pos);

    // acmemach_motor_->motor_control(acme_motor_id, roll , 4.0, 4.0, 5.0, 1.0, this->get_sender());
    // std::this_thread::sleep_for(std::chrono::milliseconds(1500));
}

bool Motor_Control::move_overcoming_obstacles_up_left_right()
{
    // 先退
    float pos_move_M1 = angle_sample_joint1 - 0.10;
    float pos_move_M2 = angle_sample_joint2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 再退
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 - 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 越过障碍
    pos_move_M1 = pos_move_M1 + 0.20;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 复位到管壁
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 + 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return true;
}

bool Motor_Control::move_overcoming_obstacles_up_right_left()
{
    // 先退
    float pos_move_M1 = angle_sample_joint1 + 0.10;
    float pos_move_M2 = angle_sample_joint2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 再退
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 - 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 越过障碍
    pos_move_M1 = pos_move_M1 - 0.20;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 复位到管壁
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 + 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return true;
}

bool Motor_Control::move_overcoming_obstacles_down_left_right()
{
    // 先退
    float pos_move_M1 = angle_sample_joint1 - 0.10;
    float pos_move_M2 = angle_sample_joint2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 再退
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 + 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 越过障碍
    pos_move_M1 = pos_move_M1 + 0.20;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 复位到管壁
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 - 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return true;
}

bool Motor_Control::move_overcoming_obstacles_down_right_left()
{
    // 先退
    float pos_move_M1 = angle_sample_joint1 + 0.10;
    float pos_move_M2 = angle_sample_joint2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 再退
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 + 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 越过障碍
    pos_move_M1 = pos_move_M1 - 0.20;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 复位到管壁
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 - 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return true;
}

bool Motor_Control::move_overcoming_obstacles_left_up_down()
{
    // 先退
    float pos_move_M1 = angle_sample_joint1;
    float pos_move_M2 = angle_sample_joint2 + 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 再退
    pos_move_M1 = pos_move_M1 + 0.10;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 越过障碍
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 - 0.20;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 复位到管壁
    pos_move_M1 = pos_move_M1 - 0.10;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return true;
}

bool Motor_Control::move_overcoming_obstacles_left_down_up()
{
    // 先退
    float pos_move_M1 = angle_sample_joint1;
    float pos_move_M2 = angle_sample_joint2 - 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 再退
    pos_move_M1 = pos_move_M1 + 0.10;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 越过障碍
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 + 0.20;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 复位到管壁
    pos_move_M1 = pos_move_M1 - 0.10;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return true;
}

bool Motor_Control::move_overcoming_obstacles_right_up_down()
{
    // 先退
    float pos_move_M1 = angle_sample_joint1;
    float pos_move_M2 = angle_sample_joint2 + 0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 再退
    pos_move_M1 = pos_move_M1 - 0.10;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 越过障碍
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 - 0.20;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 复位到管壁
    pos_move_M1 = pos_move_M1 + 0.10;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return true;
}

bool Motor_Control::move_overcoming_obstacles_right_down_up()
{
    // 先退
    float pos_move_M1 = angle_sample_joint1;
    float pos_move_M2 = angle_sample_joint2 -0.10;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 再退
    pos_move_M1 = pos_move_M1 - 0.10;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 越过障碍
    pos_move_M1 = pos_move_M1;
    pos_move_M2 = pos_move_M2 + 0.20;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // 复位到管壁
    pos_move_M1 = pos_move_M1 + 0.10;
    pos_move_M2 = pos_move_M2;
    desired_position1_ = pos_move_M1;     desired_velocity1_ = 0.30*100;   desired_torque1_ = 0.020*10000;
    desired_position2_ = pos_move_M2;     desired_velocity2_ = 0.30*100;   desired_torque2_ = 0.040*10000;
    control_pos_force(M1, desired_position1_, desired_velocity1_, desired_torque1_);
    control_pos_force(M2, desired_position2_, desired_velocity2_, desired_torque2_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return true;
}

}
