#include "robot_control.h"

RobotControl::RobotControl() : Node("robot_control")
{
    // Read/set parameters
    this->declare_parameter("u_turn_channel_Indx", U_TURN_CHANNEL_INDX); 
    this->declare_parameter("cmd_rotation_counts_index", CMD_ROTATION_COUNTS_INDX); 
    this->declare_parameter("cmd_light_channel_Indx", CMD_LIGHT_CHANNEL_INDX);		 
    this->declare_parameter("cmd_fan_channel_Indx", CMD_FAN_CHANNEL_INDX);
    // this->declare_parameter("car_automatic_channel_Indx", CAR_AUTOMATIC_CHANNEL_INDX);		 
    this->declare_parameter("speed_gear_channel_Indx", SPEED_GEAR_CHANNEL_INDX);	
    this->declare_parameter("line_patrol_mode_channel_index", LINE_PATROL_MODE_CHANNEL_INDEX);
    this->declare_parameter("line_patrol_mode_enable_channel_index", LINE_PATROL_MODE_ENABLE_CHANNEL_INDEX);
    // this->declare_parameter("operation_mode_enable_index", OPERATION_MODE_ENABLE_CHANNEL_INDEX);
    this->declare_parameter("light_relay_port", "/dev/ttyUSB_Relay");
    this->declare_parameter("turn_in_place_topic", "/car/turn_in_place");
    this->declare_parameter("sbus_topic", "sbus");
    // 贴边距离设置topic
    this->declare_parameter("sides_distance_topic", "sides_distance");
    this->declare_parameter("slambutton_topic", "/robot/control/slambutton");

    // this->declare_parameter("arm_mode_channel_Indx", ARM_MODE_CHANNEL_INDX);
    // this->declare_parameter("hollow_motor_turn_left_Indx", HOLLOW_MOTOR_TURN_LEFT_CHANNEL_INDX);
    // this->declare_parameter("hollow_motor_turn_right_Indx", HOLLOW_MOTOR_TURN_RIGHT_CHANNEL_INDX);

    this->declare_parameter("debug", false);
    this->declare_parameter("is_open_fan", false);

    this->get_parameter("u_turn_channel_Indx", u_turn_channel_Indx_);
    this->get_parameter("cmd_rotation_counts_index", cmd_rotation_counts_index_);
    this->get_parameter("cmd_light_channel_Indx", cmd_light_channel_Indx_);
    this->get_parameter("cmd_fan_channel_Indx", cmd_fan_channel_Indx_);
    // this->get_parameter("car_automatic_channel_Indx", car_automatic_channelIndx_);
    this->get_parameter("speed_gear_channel_Indx", speed_gear_channel_Indx_);
    this->get_parameter("line_patrol_mode_channel_index", line_patrol_mode_channel_index_);
    this->get_parameter("line_patrol_mode_enable_channel_index", line_patrol_mode_enable_channel_index_);
    // this->get_parameter("operation_mode_enable_index", operation_mode_enable_index_);
    this->get_parameter("light_relay_port", light_relay_port_);
    this->get_parameter("turn_in_place_topic", turn_in_place_topic_);
    this->get_parameter("sbus_topic", sbus_topic_);
    this->get_parameter("sides_distance_topic", sides_distance_topic_);
    this->get_parameter("slambutton_topic", slambutton_topic_);


    // this->get_parameter("arm_mode_channel_Indx", arm_mode_channel_Indx_);
    // this->get_parameter("hollow_motor_turn_left_Indx", hollow_motor_turn_left_Indx_);
    // this->get_parameter("hollow_motor_turn_right_Indx", hollow_motor_turn_right_Indx_);

    this->get_parameter("debug", debug_);
    this->get_parameter("is_open_fan", is_open_fan_);

    if(debug_){
        csv_file_.open("/data/ductcleanrob/src/data/sbus_data.csv", std::ios::out | std::ios::app);
        if (csv_file_.tellp() == 0) {
            // 如果是新文件，写表头
            csv_file_ << "timestamp,";
            for (int i = 0; i < 16; ++i) {
                csv_file_ << "mapped_channel_" << i << ",";
            }
            csv_file_ << "failsafe,frame_lost\n";
        }
    }

    std::string path = light_relay_port_;		//relay usb port
    // int baudrate = 9600;
    // fd = initSerialPort(path, baudrate);
    // if (fd < 0){
    //     RCLCPP_ERROR(this->get_logger(), "Failed to open serial port");
    //     return;
    // }

    // 尝试一次
    fd = initSerialPort(light_relay_port_, baudrate_);
    if (fd < 0) {
        RCLCPP_WARN(get_logger(), "Serial open failed, will retry in background");
    }

    // 定时重试（例如每2秒）
    // retry_timer_ = this->create_wall_timer(std::chrono::seconds(2), [this](){
    //     if (fd >= 0) return;
    //     fd = initSerialPort(light_relay_port_, 9600);
    //     if (fd >= 0) {
    //         RCLCPP_INFO(get_logger(), "Serial opened after retry");
    //         retry_timer_->cancel();
    //     }
    // });

    // 调整QoS设置以提高消息传递可靠性
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

    sbus_sub_ = this->create_subscription<sbus_tcp_process::msg::Sbus>(sbus_topic_, qos, 
        std::bind(&RobotControl::sbusCallback, this, std::placeholders::_1));
    
    tcp_sub_ = this->create_subscription<std_msgs::msg::String>("/tcp", qos, std::bind(&RobotControl::tcpCallback, this, std::placeholders::_1));

    turn_in_place_sub_ = this->create_subscription<std_msgs::msg::Bool>(turn_in_place_topic_, qos, 
        std::bind(&RobotControl::uTrunCallback, this, std::placeholders::_1));

    u_turn_status_pub_ = this->create_subscription<std_msgs::msg::Int32>("/driving/control/uturn/result", qos, 
        std::bind(&RobotControl::uTrun_statusCallback, this, std::placeholders::_1));

    // cmd_U_turn_pub_ = this->create_publisher<std_msgs::msg::Bool>("/output/sbus/cmd_U_turn", qos);

    // cmd_rotation_counts_pub_ = this->create_publisher<std_msgs::msg::Bool>("/output/sbus/cmd_rotation_counts", qos);

    cmd_light_pub_ = this->create_publisher<std_msgs::msg::Bool>("/output/sbus/cmd_light", qos);

    cmd_fan_pub_ = this->create_publisher<std_msgs::msg::Bool>("/output/sbus/cmd_fan", qos);
    cmd_brush_head_pub_ = this->create_publisher<std_msgs::msg::Bool>("/output/sbus/cmd_brush_head", qos);

    slambutton_pub_ = this->create_publisher<std_msgs::msg::Bool>(slambutton_topic_, qos);

    // cmd_car_automatic_pub_ = this->create_publisher<std_msgs::msg::Bool>("/output/sbus/cmd_car_automatic", qos);

    cmd_speed_gear_pub_ = this->create_publisher<std_msgs::msg::Int32>("/output/sbus/cmd_speed_gear", qos);
    // cmd_line_patrol_mode_pub_ = this->create_publisher<std_msgs::msg::Int32>("/output/sbus/cmd_line_patrol_mode", qos);
    cmd_line_patrol_mode_enable_pub_ = this->create_publisher<std_msgs::msg::Bool>("/output/sbus/cmd_line_patrol_enable_mode", qos);
    operation_mode_ = this->create_publisher<std_msgs::msg::Int32>("/robot/control/operation_mode", qos);
    


    // cmd_target_point_pub_ = this->create_publisher<std_msgs::msg::Bool>("/output/sbus/target_point", qos);
    // cmd_origin_point_pub_ = this->create_publisher<std_msgs::msg::Bool>("/output/sbus/origin_point", qos);
    
    // 创建max_speed发布�?
    max_speed_pub_ = this->create_publisher<std_msgs::msg::Float32>("/robot/control/max_speed", qos);

    // 设置贴边距离
    sides_distance_pub_ = this->create_publisher<std_msgs::msg::Int32>("/sides_distance", qos);

    // 强弱避障
    eoa_pub_ = this->create_publisher<std_msgs::msg::Bool>("/robot/control/eoa", qos);


    // is_init_pub_ = this->create_publisher<std_msgs::msg::Bool>("/robot/control/is_init", qos);
    // is_debug_pub_ = this->create_publisher<std_msgs::msg::Bool>("/robot/control/is_debug", qos);
    // clean_area_pub_ = this->create_publisher<std_msgs::msg::Int8MultiArray>("/robot/control/clean_area", qos);
    // re_measurement_pub_ = this->create_publisher<std_msgs::msg::Bool>("/robot/control/re_measurement", qos);

    robot_control_pub_ = this->create_publisher<obstacle_dect_msgs::msg::RobotControl>("/robot/control/robot_control", qos);
    turn_info_sub_ = this->create_subscription<obstacle_dect_msgs::msg::TurnInfo>("/turn_info", qos, 
        std::bind(&RobotControl::turnInfoCallback, this, std::placeholders::_1));

    // RTSP 配置发布器
    rtsp_config_pub_ = this->create_publisher<image2rtsp::msg::RtspConfigParams>("/robot/control/rtsp_config", qos);
    send_rtsp_config(channel, is_record);

    // arm_mode_pub_   = this->create_publisher<std_msgs::msg::Bool>("/sbus/arm_mode", qos);
    // hollow_motor_turn_left_pub_  = this->create_publisher<std_msgs::msg::Bool>("/sbus/hollow_motor_left", qos);
    // hollow_motor_turn_right_pub_  = this->create_publisher<std_msgs::msg::Bool>("/sbus/hollow_motor_right", qos);

    // RCLCPP_INFO(this->get_logger(), "构造函数内: operation_mode_status=%d", operation_mode_status);
    // RCLCPP_INFO(this->get_logger(), "构造函数内: operation_mode=%d", operation_mode);

    // RCLCPP_INFO(this->get_logger(), "%s started: min/max input = %d/%d, max speed = %.2f m/s, max turn rate = %.2f radians/s", this->get_name(), sbusMinValue_, sbusMaxValue_, maxSpeed_, maxTurn_);
    
    
    carIsTurning_=false;
    operation_mode_status=0;
    operation_mode=0;
    clean_area_message.data = {9, 9, 9, 9, 9};

    RCLCPP_INFO(this->get_logger(), "-------------------robot control node initialized finish.------------------------");
}

RobotControl::~RobotControl(){ // 释放读写资源
    if (csv_file_.is_open()) {
        csv_file_.close();
    }
}

void RobotControl::uTrunCallback(const std_msgs::msg::Bool::SharedPtr msg){
    carIsTurning_ = msg->data;  // 获取机器人旋转时的状态
}

void RobotControl::uTrun_statusCallback(const std_msgs::msg::Int32::SharedPtr msg){
    u_turn_status = msg->data;
}

void RobotControl::turnInfoCallback(const obstacle_dect_msgs::msg::TurnInfo::SharedPtr msg){
    is_turning_ = msg->is_turning;
    received_turn_ = msg->received_turn;
}

void RobotControl::tcpCallback(const std_msgs::msg::String::SharedPtr msg) 
{
    // std_msgs::msg::Int32 sides_distance_msg;
    // sides_distance_msg.data = 51;

    // // RCLCPP_DEBUG(this->get_logger(), "sides_distance_msg.data: %d", sides_distance_msg.data);
    // sides_distance_pub_->publish(sides_distance_msg);
    // 减少日志输出频率，只在调试模式下输出
    // RCLCPP_INFO(this->get_logger(), "tcpCallback is running ......");
    // 1. 在函数最开始记录时间
    // auto start_time = this->get_clock()->now();
    // 注意：这里用 INFO 级别，确保它能被打印出来
    // RCLCPP_INFO(this->get_logger(), "==> tcpCallback START");

    const std::string& data = msg->data;  // 使用const引用避免拷贝
    Json::Value root;
    Json::CharReaderBuilder builder;
    std::string errors;
    std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
    is_re_measurement = false;



    // // 解析JSON数据 - 使用现代API提升性能
    if (!reader->parse(data.c_str(), data.c_str() + data.size(), &root, &errors)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Failed to parse JSON data: %s", errors.c_str());
        // auto end_time_0 = this->get_clock()->now();
        // auto duration_0 = (end_time_0 - start_time).seconds();
        // RCLCPP_INFO(this->get_logger(), "<== tcpCallback END (Parse Fail) duration_0 . Duration: %.6f seconds", duration_0);

        return;
    }
    
    // // 先进入 data 字段
    if (!root.isMember("data") || !root["data"].isObject()) {
        return;  // 静默返回，避免频繁日志
    }
    
    const auto& data_obj = root["data"];


    
    // // // 添加调试日志，查看data对象的内容
    // // Json::StreamWriterBuilder writerBuilder;
    // // writerBuilder["indentation"] = "";
 
    // RCLCPP_INFO(this->get_logger(), "JSON data received: %s", data.c_str());
    // // 使用if-else if链来避免多次检查（每个JSON只有一个成员）
    if (data_obj.isMember("light")) {
        bool lightValue = data_obj["light"].asBool();
        // RCLCPP_INFO(this->get_logger(), "Processing light: %s", lightValue ? "true" : "false");
        if (lightValue != light) {
            RCLCPP_DEBUG(this->get_logger(), "Received light command: %s", lightValue ? "ON" : "OFF");
            light = lightValue;   
            cmd_control_light(lightValue);
        }
    }
    else if (data_obj.isMember("max_speed")) {
        float maxSpeedValue = data_obj["max_speed"].asFloat();
        // RCLCPP_INFO(this->get_logger(), "Processing max_speed: %.2f", maxSpeedValue);
        std_msgs::msg::Float32 max_speed_msg;
        max_speed_msg.data = maxSpeedValue;
        max_speed_pub_->publish(max_speed_msg);
        // auto end_time_1 = this->get_clock()->now();
        // auto duration_1 = (end_time_1 - start_time).seconds();
        // RCLCPP_INFO(this->get_logger(), "<== tcpCallback END . duration_1 Duration: %.6f seconds", duration_1);
    }
    else if (data_obj.isMember("eoa")) {
        bool eoaValue = data_obj["eoa"].asBool();
        // RCLCPP_INFO(this->get_logger(), "Processing eoa: %s", eoaValue ? "true" : "false");
        std_msgs::msg::Bool eoa_msg;
        eoa_msg.data = eoaValue;
        eoa_pub_->publish(eoa_msg);
        // auto end_time_2 = this->get_clock()->now();
        // auto duration_2 = (end_time_2 - start_time).seconds();
        // RCLCPP_INFO(this->get_logger(), "<== tcpCallback END . duration_2 Duration: %.6f seconds", duration_2);
    } 
    else if (data_obj.isMember("sides_distance")) {
        int sides_distance_value = data_obj["sides_distance"].asInt();
        // RCLCPP_INFO(this->get_logger(), "Processing sides_distance: %d", sides_distance_value);

        std_msgs::msg::Int32 sides_distance_msg;
        sides_distance_msg.data = sides_distance_value;

        // RCLCPP_DEBUG(this->get_logger(), "sides_distance_msg.data: %d", sides_distance_msg.data);
        sides_distance_pub_->publish(sides_distance_msg);
        // auto end_time_3 = this->get_clock()->now();
        // auto duration_3 = (end_time_3 - start_time).seconds();
        // RCLCPP_INFO(this->get_logger(), "<== tcpCallback END . duration_3 Duration: %.6f seconds", duration_3);
    } 
    else if (data_obj.isMember("slambutton")) {
        bool slambutton = data_obj["slambutton"].asBool();
        std_msgs::msg::Bool slambutton_msg;
        slambutton_msg.data = slambutton;
        slambutton_pub_->publish(slambutton_msg);
        

    }
    else if (data_obj.isMember("debug")) {
        is_debug = data_obj["debug"].asBool();


    }
    else if (data_obj.isMember("Cleanarea") && data_obj["Cleanarea"].isArray()) {
 
 
        // 2. 获取 JSON 数组对象
        const Json::Value& clean_area_json = data_obj["Cleanarea"];
        
        // 3. 将 JSON 数组元素逐个转为 int8 并存入 a1.data
        clean_area_message.data.clear(); // Clear previous data before adding new values
        for (const auto& val : clean_area_json) {
            // asInt() 转为 int，然后存入 vector<int8_t>
            clean_area_message.data.push_back(static_cast<int8_t>(val.asInt()));

        }

    }
    else if (data_obj.isMember("reMeasurement")) {
        is_re_measurement = data_obj["reMeasurement"].asBool();
        // RCLCPP_INFO(this->get_logger(), "[INFO] 清扫相关数据更新: is_re_measurement=%d", 
        //         is_re_measurement);
    }
    else if (data_obj.isMember("autoMode")) {
        auto_mode = data_obj["autoMode"].asBool();
    }
    else if (data_obj.isMember("pause")) {
        pause = data_obj["pause"].asBool();
    }
    
    else if (data_obj.isMember("query_confirm")) {
        query_confirm = data_obj["query_confirm"].asBool();
    }
    else if (data_obj.isMember("go_back")) {
        go_back = data_obj["go_back"].asBool();
    }

    else if (data_obj.isMember("arm_pitch_speed_set")) {
        arm_pitch_speed_set = data_obj["arm_pitch_speed_set"].asFloat();
    }
    else if (data_obj.isMember("arm_yaw_speed_set")) {
        arm_yaw_speed_set = data_obj["arm_yaw_speed_set"].asFloat();
    }
    else if (data_obj.isMember("forward_speed")) {
        //RCLCPP_INFO(this->get_logger(), "Processing forward_speed: %.2f", data_obj["forward_speed"].asFloat());
        forward_speed = data_obj["forward_speed"].asFloat();
    }
    else if (data_obj.isMember("tao_m1_set")) {
        tao_m1_set = data_obj["tao_m1_set"].asFloat();
    }
    else if (data_obj.isMember("tao_m2_min")) {
        tao_m2_min = data_obj["tao_m2_min"].asFloat();
    }
    else if (data_obj.isMember("tao_m2_max")) {
        tao_m2_max = data_obj["tao_m2_max"].asFloat();
    }
    else if (data_obj.isMember("channel")) {
        channel = static_cast<int8_t>(data_obj["channel"].asInt());
        
    }
    else if (data_obj.isMember("is_record")) {
        is_record = data_obj["is_record"].asBool();
        
    }

    else {
        // If none of the robot_control related fields were updated, don't publish
        return;
    }
    
    // Only publish robot_control_msg if one of its fields was actually updated
    if (data_obj.isMember("debug") || data_obj.isMember("Cleanarea") || 
        data_obj.isMember("reMeasurement") || data_obj.isMember("autoMode") || 
        data_obj.isMember("pause") || data_obj.isMember("query_confirm") ||
        data_obj.isMember("go_back") ||
        data_obj.isMember("arm_pitch_speed_set") || data_obj.isMember("arm_yaw_speed_set") ||
        data_obj.isMember("forward_speed")|| data_obj.isMember("tao_m1_set") || 
        data_obj.isMember("tao_m2_min") || data_obj.isMember("tao_m2_max")||
        data_obj.isMember("channel") || data_obj.isMember("is_record")) {
        obstacle_dect_msgs::msg::RobotControl robot_control_msg;
        
        robot_control_msg.header.stamp = this->get_clock()->now();
        robot_control_msg.re_measurement = is_re_measurement;
        robot_control_msg.debug = is_debug;
        robot_control_msg.clean_area = clean_area_message;
        robot_control_msg.auto_mode = auto_mode;
        robot_control_msg.pause = pause;
        robot_control_msg.query_confirm = query_confirm;
        robot_control_msg.go_back = go_back;
        robot_control_msg.arm_pitch_speed_set = arm_pitch_speed_set;
        robot_control_msg.arm_yaw_speed_set   = arm_yaw_speed_set;
        robot_control_msg.forward_speed       = forward_speed;
        robot_control_msg.tao_m1_set          = tao_m1_set;
        robot_control_msg.tao_m2_min          = tao_m2_min;
        robot_control_msg.tao_m2_max          = tao_m2_max;


        robot_control_pub_->publish(robot_control_msg);
        send_rtsp_config(channel, is_record);
    }

}




void RobotControl::sbusCallback(const sbus_tcp_process::msg::Sbus::SharedPtr msg)
{
    if(msg->failsafe){
        prev_sbus_u_turn_value = 15;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "SBUS in failsafe mode! Continue processing with caution.");
        return;
    }
    // 获取 ROS2 时间戳（�? + 纳秒�?
    auto sec = msg->header.stamp.sec;
    auto nsec = msg->header.stamp.nanosec;
    
    if(debug_){
        std::time_t raw_time = static_cast<std::time_t>(sec);
        // �? time_t 转为本地时间结构
        std::tm* timeinfo = std::localtime(&raw_time);

        // 格式化写入年月日时分�?
        char time_buffer[32];
        std::strftime(time_buffer, sizeof(time_buffer), "%Y-%m-%d %H:%M:%S", timeinfo);

        // 写入CSV
        csv_file_ << time_buffer << "." << std::setw(9) << std::setfill('0') << nsec << ",";
        for (const auto& ch : msg->mapped_channels) {
            csv_file_ << ch << ",";
        }
        csv_file_ << (msg->failsafe ? "1" : "0") << ",";
        csv_file_ << (msg->frame_lost ? "1" : "0") << "\n";
    }

    // Speed gear
    int current_speed_gear_value = msg->mapped_channels[speed_gear_channel_Indx_];
    if(current_speed_gear_value <= value_mid - 50){
        speed_gear = 1;
    }
    else if(current_speed_gear_value >= value_mid - 50 && current_speed_gear_value <= value_mid +50){
        speed_gear = 2;
    }
    else if(current_speed_gear_value > value_mid + 50){
        speed_gear = 3;
    }
    std_msgs::msg::Int32 cmd_speed_gear_msg;
    cmd_speed_gear_msg.data = speed_gear;
    cmd_speed_gear_pub_->publish(cmd_speed_gear_msg);

    if(!auto_mode){
        if(auto_mode_last){
            light = false;  fan = false;
            cmd_control_light(light);
            cmd_control_fan(fan);
            cmd_control_brush_head(fan);
        }
        // Light
        int current_cmd_light_value = msg->mapped_channels[cmd_light_channel_Indx_];
        if (check_button_event(cmd_light_channel_Indx_, current_cmd_light_value)){
            light = !light;
        }
        if (light != last_light) {
            cmd_control_light(light);
        }
        last_light = light;

        // Fan
        int current_cmd_fan_value = msg->mapped_channels[cmd_fan_channel_Indx_];
        if (check_button_event(cmd_fan_channel_Indx_, current_cmd_fan_value)){
            fan = !fan;
        }
        if (fan != last_fan) {
            cmd_control_fan(fan);
            cmd_control_brush_head(fan);
        }
        last_fan = fan;

        //if(is_debug){
            // line patrol mode enable 
            int16_t current_cmd_line_patrol_mode_enable_value = msg->mapped_channels[line_patrol_mode_enable_channel_index_];
            // RCLCPP_INFO(this->get_logger(), "current_cmd_line_patrol_mode_enable_value :%d", current_cmd_line_patrol_mode_enable_value);
            if (check_button_event(line_patrol_mode_enable_channel_index_, current_cmd_line_patrol_mode_enable_value)){
                cmd_line_patrol_mode_enable = !cmd_line_patrol_mode_enable;
            }
            std_msgs::msg::Bool cmd_line_patrol_mode_enable_msg;
            cmd_line_patrol_mode_enable_msg.data = cmd_line_patrol_mode_enable;
            cmd_line_patrol_mode_enable_pub_->publish(cmd_line_patrol_mode_enable_msg);

            // // navigation Mode mode enable 
            // int16_t current_cmd_navigation_mode_enable_value = msg->mapped_channels[operation_mode_enable_index_];
            // if (check_button_event(operation_mode_enable_index_, current_cmd_navigation_mode_enable_value)){
            //     if(operation_mode_status == 0){
            //         // navigation_mode_enable = true;
            //         operation_mode_status = 2;
            //     }
            //     else if(operation_mode_status == 2){
            //         operation_mode_status = 0;
            //     }
            // }

            // line patrol mode 
            int current_line_patrol_mode_value = msg->mapped_channels[line_patrol_mode_channel_index_];
            if(current_line_patrol_mode_value == value_low){
                line_patrol_mode_set_ = 3;
            }
            else if(current_line_patrol_mode_value == value_mid){
                line_patrol_mode_set_ = 2;
            }
            else if(current_line_patrol_mode_value == value_high){
                line_patrol_mode_set_ = 1;
            }
            // std_msgs::msg::Int32 cmd_line_patrol_mode_msg;
            // cmd_line_patrol_mode_msg.data = line_patrol_mode_set_;
            // cmd_line_patrol_mode_pub_->publish(cmd_line_patrol_mode_msg);
        
            // U-turn
            int current_u_turn_value = msg->mapped_channels[u_turn_channel_Indx_];
            u_turn = false;
            if(current_u_turn_value >15 && current_u_turn_value < 239){
                return;
            }
            if(prev_sbus_u_turn_value == -1 && current_u_turn_value == 15){
                prev_sbus_u_turn_value = current_u_turn_value;
                return;
            }
            if(prev_sbus_u_turn_value != current_u_turn_value && abs(prev_sbus_u_turn_value - current_u_turn_value) == 224){
                prev_sbus_u_turn_value = current_u_turn_value;
                u_turn = true;
                cmd_u_turn = !cmd_u_turn;
            }
            
            // if (operation_mode==0 || operation_mode==5){ // 默认手动模式下触发调头
            //     std_msgs::msg::Bool u_turn_msg;
            //     u_turn_msg.data = u_turn;
            //     cmd_U_turn_pub_->publish(u_turn_msg);
            // }
            
            // if (carIsTurning_){ // 判断当前是否进行旋转调头
            //     if (operation_mode_status==0){
            //         operation_mode_status=3;
            //     }
            // }else{
            //     if (operation_mode_status==3){
            //         operation_mode_status=0;
            //     }
            // }

            if(cmd_line_patrol_mode_enable){
                if(line_patrol_mode_set_ == 1)
                    operation_mode = 1;
                else if(line_patrol_mode_set_ == 2)
                    operation_mode = 2;
                else if(line_patrol_mode_set_ == 3)
                    operation_mode = 3;
            }
            else{
                if(operation_mode == 5)
                    operation_mode = 5;
                    // RCLCPP_INFO(this->get_logger(), "Line patrol mode disabled. Exiting U-turn mode.");
                else
                    operation_mode = 0;
            }
            
            if(operation_mode == 0 || operation_mode == 5){
                if(u_turn){
                    // RCLCPP_INFO(this->get_logger(), "U-turn command received. Current operation_mode: %d", operation_mode);
                    if(operation_mode == 0){
                        // RCLCPP_INFO(this->get_logger(), "Switching to U-turn mode.");
                        operation_mode = 5;     // 5代表调头模式
                    }
                    else{
                        // RCLCPP_INFO(this->get_logger(), "Already in U-turn mode. No change.");
                        operation_mode = 0; // 其他模式不受调头影响
                    }
                }
                else{
                    // RCLCPP_INFO(this->get_logger(), "No U-turn command. Current operation_mode remains: %d", operation_mode);
                    if(!received_turn_){
                        // RCLCPP_INFO(this->get_logger(), "U-turn completed. Resetting to manual mode.");
                        operation_mode = 0;    
                        u_turn_status = 0;
                    }
                    else{
                        // RCLCPP_INFO(this->get_logger(), "U-turn in progress or not started. Maintaining current operation_mode: %d", operation_mode);
                        operation_mode = operation_mode;
                    }   
                }
            }

            

            std_msgs::msg::Int32 operation_mode_msg;
            operation_mode_msg.data = operation_mode;
            operation_mode_->publish(operation_mode_msg);

            // //ratataion count
            // int current_ratation_counts_value = msg->mapped_channels[cmd_rotation_counts_index_];
            // if(current_ratation_counts_value >15 && current_ratation_counts_value < 239){
            //     return;
            // }
            // if(current_ratation_counts_value >= 127){
            // cmd_rotation_counts = true;
            // }
            // else{
            //     cmd_rotation_counts = false;
            // }
            // std_msgs::msg::Bool cmd_rotation_counts_msg;
            // cmd_rotation_counts_msg.data = cmd_rotation_counts;
            // cmd_rotation_counts_pub_->publish(cmd_rotation_counts_msg);

            // if(operation_mode_status == 1){
            //     if(current_line_patrol_mode_value == value_low){
            //         line_patrol_mode = 3;
            //         operation_mode = 3;
            //     }
            //     else if(current_line_patrol_mode_value == value_mid){
            //         line_patrol_mode = 2;
            //         operation_mode = 2;
            //     }
            //     else if(current_line_patrol_mode_value == value_high){
            //         line_patrol_mode = 1;
            //         operation_mode = 1;
            //     }
            // }else if(operation_mode_status == 2){
            //     operation_mode = 4;
            // }else if(operation_mode_status == 3){
            //     operation_mode = 5;
            // }else{
            //     line_patrol_mode = 0;
            //     operation_mode = 0;
            // }
            
            // std_msgs::msg::Int32 operation_mode_msg;
            // operation_mode_msg.data = operation_mode;
            // operation_mode_->publish(operation_mode_msg);
        //}
    }
    else{
        if(!auto_mode_last){
            light = true;
            cmd_control_light(light);
            if(is_open_fan_){
                fan = true;
                cmd_control_fan(fan);
            }
            // cmd_control_brush_head(fan);
        }
        // Light
        int current_cmd_light_value = msg->mapped_channels[cmd_light_channel_Indx_];
        if (check_button_event(cmd_light_channel_Indx_, current_cmd_light_value)){
            light = !light;
        }
        if (light != last_light) {
            cmd_control_light(light);
        }
        last_light = light;

        // Fan
        int current_cmd_fan_value = msg->mapped_channels[cmd_fan_channel_Indx_];
        if (check_button_event(cmd_fan_channel_Indx_, current_cmd_fan_value)){
            fan = !fan;
        }
        if (fan != last_fan) {
            cmd_control_fan(fan);
            // cmd_control_brush_head(fan);
        }
        last_fan = fan;
    }
    auto_mode_last = auto_mode;
}

bool RobotControl::check_button_event(int channel_id, int current_value)
{
    int value_botton = value_high - 50; // 按钮触发阈值
    bool &pressed = pressed_flags_[channel_id];

    if (!pressed  && current_value > value_botton) {
        pressed  = true;
    }

    if (pressed  && current_value < value_botton) {
        pressed  = false;
        return true;
    }
    return false; 
}

int RobotControl::initSerialPort(const std::string& devicePath, int baudrate) {
    int fd = open(devicePath.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0) {
        std::cerr << "Failed to open serial port: " << devicePath << " Error: " << strerror(errno) << std::endl;
        return -1;
    }

    struct termios tty;
    memset(&tty, 0, sizeof tty);
    if (tcgetattr(fd, &tty) != 0) {
        std::cerr << "Error from tcgetattr: " << strerror(errno) << std::endl;
        close(fd);
        return -1;
    }

    cfsetospeed(&tty, baudrate);
    cfsetispeed(&tty, baudrate);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_iflag &= ~IGNBRK;
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_cc[VMIN]  = 1;
    tty.c_cc[VTIME] = 1;

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        std::cerr << "Error from tcsetattr: " << strerror(errno) << std::endl;
        close(fd);
        return -1;
    }

    return fd;
}


void RobotControl::cmd_control_light(bool light) 
{
    std_msgs::msg::Bool cmd_light_msg;
    cmd_light_msg.data = light;
    cmd_light_pub_->publish(cmd_light_msg);
    
   
    if(cmd_light_msg.data){
        // system("gpio write 19 1");
        // if (openRelay(fd)) {
        if (open_light(fd)) {
            std::cout << "Relay_light has open.\n";
            RCLCPP_INFO(this->get_logger(), "Relay_light has open.");
        } else {
            std::cerr << "Relay_light open failed...\n";
            RCLCPP_ERROR(this->get_logger(), "Relay_light open failed...");
        }													
    }else{
        // system("gpio write 19 0");
        // if (closeRelay(fd)) {
        if (close_light(fd)) {
            std::cout << "Relay_light has closed.\n";
            RCLCPP_INFO(this->get_logger(), "Relay_light has closed.");
        } else {
            std::cerr << "Relay_light closed failed...\n";
            RCLCPP_ERROR(this->get_logger(), "Relay_light closed failed...");
        }
    }
}

void RobotControl::cmd_control_fan(bool fan) 
{
    std_msgs::msg::Bool cmd_fan_msg;
    cmd_fan_msg.data = fan;
    cmd_fan_pub_->publish(cmd_fan_msg);
    
    // 减少串口操作的超时时间，从50ms降低到10ms
    if(cmd_fan_msg.data){
        // system("gpio write 19 1");
        // if (openRelay(fd)) {
        if (open_fan(fd)) {
            std::cout << "Relay_fan has open.\n";
            RCLCPP_INFO(this->get_logger(), "Relay_fan has open.");
        } else {
            std::cerr << "Relay_fan open failed...\n";
            RCLCPP_ERROR(this->get_logger(), "Relay_fan open failed...");
        }													
    }else{
        // system("gpio write 19 0");
        // if (closeRelay(fd)) {
        if (close_fan(fd)) {
            std::cout << "Relay_fan has closed.\n";
            RCLCPP_INFO(this->get_logger(), "Relay_fan has closed.");
        } else {
            std::cerr << "Relay_fan closed failed...\n";
            RCLCPP_ERROR(this->get_logger(), "Relay_fan closed failed...");
        }
    }
}

void RobotControl::cmd_control_brush_head(bool brush_head) 
{
    std_msgs::msg::Bool cmd_brush_head_msg;
    cmd_brush_head_msg.data = brush_head;
    cmd_brush_head_pub_->publish(cmd_brush_head_msg);
    
    // 减少串口操作的超时时间，从50ms降低到10ms
    if(cmd_brush_head_msg.data){
        // system("gpio write 19 1");
        // if (openRelay(fd)) {
        if (open_brush_head(fd)) {
            std::cout << "Relay_fan has open.\n";
            RCLCPP_INFO(this->get_logger(), "Relay_fan has open.");
        } else {
            std::cerr << "Relay_fan open failed...\n";
            RCLCPP_ERROR(this->get_logger(), "Relay_fan open failed...");
        }													
    }else{
        // system("gpio write 19 0");
        // if (closeRelay(fd)) {
        if (close_brush_head(fd)) {
            std::cout << "Relay_fan has closed.\n";
            RCLCPP_INFO(this->get_logger(), "Relay_fan has closed.");
        } else {
            std::cerr << "Relay_fan closed failed...\n";
            RCLCPP_ERROR(this->get_logger(), "Relay_fan closed failed...");
        }
    }
}

void RobotControl::send_rtsp_config(int8_t channel, bool record) 
{
    auto msg = image2rtsp::msg::RtspConfigParams();
    msg.header.stamp = this->now();
    msg.channel = channel;
    msg.is_record = is_record;
    
    rtsp_config_pub_->publish(msg);
    
    RCLCPP_INFO(this->get_logger(), 
                "RTSP config sent: channel=%d (%s), is_record=%s",
                channel, 
                channel == 0 ? "关闭" : (channel == 1 ? "主摄" : "副摄"),
                record ? "true" : "false");
}

bool RobotControl::tryReconnect() {
    // 1. 先关闭旧的（如果有）
    {
        // 这一步不需要加锁，因为调用它的 sendAndWaitResponse 已经持有了锁
        // 但为了安全起见，确认 fd 有效再关
        if (fd >= 0) {
            ::close(fd);
            fd = -1;
        }
    }

    RCLCPP_WARN(this->get_logger(), "Serial connection lost! Attempting to reconnect...");

    // 2. 尝试重连循环 (例如尝试 3 次，每次间隔 200ms)
    // 次数不宜过多，否则会阻塞主线程太久
    for (int i = 0; i < 3; ++i) {
        // 使用保存的路径和波特率重新初始化
        if ((fd = initSerialPort(light_relay_port_, this->baudrate_)) >= 0) {
            RCLCPP_INFO(this->get_logger(), "Reconnected successfully!");
            return true;
        }
        // 等待 udev 刷新设备节点
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    RCLCPP_ERROR(this->get_logger(), "Reconnect failed. Hardware may be unplugged.");
    return false;
}



bool RobotControl::sendAndWaitResponse(int fd,
                                       const std::vector<uint8_t>& cmd,
                                       const std::vector<uint8_t>& expectedResponse,
                                       int timeout_ms=50 /*=500*/)
{
    std::lock_guard<std::mutex> lk(serial_mtx_);  // 串口操作串行化

    if (fd < 0) {
        RCLCPP_WARN(this->get_logger(), "Serial not ready, skip send");
        if (!tryReconnect()) 
           return false;
    }

    // 清空历史
    if (tcflush(fd, TCIFLUSH) < 0) {
        // 如果连 flush 都报错，说明设备肯定断了
        if (!tryReconnect()) return false;
    }

    // 循环写满
    size_t sent = 0;
    while (sent < cmd.size()) {
        ssize_t n = ::write(fd, cmd.data() + sent, cmd.size() - sent);
        if (n < 0) {
            RCLCPP_WARN(this->get_logger(), "write() error: %s", strerror(errno));
            if (errno == EIO || errno == ENODEV || errno == EBADF) {
                // 触发重连
                if (tryReconnect()) {
                    // 可选：重连成功后，是“重发”还是“本轮放弃”？
                    // 为了简单稳健，通常本轮放弃，下一轮控制周期再发
                    return false; 
                }
            }
            return false;
        }
        sent += static_cast<size_t>(n);
    }
    // 确保写完落地（可选）
    tcdrain(fd);

    // RCLCPP_DEBUG(this->get_logger(), "TX: %s", bytes_to_hex(cmd).c_str());

    // 用 poll 等待可读，逐步累积到 rx 缓冲
    std::vector<uint8_t> rx;
    rx.reserve(64);

    struct pollfd pfd{ .fd = fd, .events = POLLIN, .revents = 0 };
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

    while (std::chrono::steady_clock::now() < deadline) {
        int remain_ms = (int)std::chrono::duration_cast<std::chrono::milliseconds>(
                            deadline - std::chrono::steady_clock::now()).count();
        int pr = ::poll(&pfd, 1, remain_ms);
        if (pr < 0) {
            RCLCPP_WARN(this->get_logger(), "poll() error: %s", strerror(errno));
            if (errno == EIO || errno == ENODEV || errno == EBADF) {
                tryReconnect();
            }
            return false;
        } else if (pr == 0) {
            // 超时
            break;
        }

        if (pfd.revents & POLLIN) {
            uint8_t buf[64];
            ssize_t n = ::read(fd, buf, sizeof(buf));
            if (n > 0) {
                rx.insert(rx.end(), buf, buf + n);

                // 滑动窗口查找 expected 子序列
                if (rx.size() >= expectedResponse.size()) {
                    for (size_t i = 0; i + expectedResponse.size() <= rx.size(); ++i) {
                        if (std::equal(expectedResponse.begin(), expectedResponse.end(), rx.begin() + i)) {
                            RCLCPP_DEBUG(this->get_logger(), "RX: received success!");
                            return true;
                        }
                    }
                }
            }
            if (n < 0) {
                RCLCPP_WARN(this->get_logger(), "read() error: %s", strerror(errno));
                if (errno == EIO || errno == ENODEV || errno == EBADF) {
                    tryReconnect();
                }
                return false;
            }
        }
    }
    return false;
}

// bool RobotControl::open_fan(int fd) {
//     std::vector<uint8_t> cmd = {0xA0, 0x02, 0x03, 0xA5};
//     std::vector<uint8_t> expected = {0xA0, 0x02, 0x01, 0xA3};
//     return sendAndWaitResponse(fd, cmd, expected);
// }

// bool RobotControl::close_fan(int fd) {
//     std::vector<uint8_t> cmd = {0xA0, 0x02, 0x02, 0xA4};
//     std::vector<uint8_t> expected = {0xA0, 0x02, 0x00, 0xA2};
//     return sendAndWaitResponse(fd, cmd, expected);
// }

// bool RobotControl::open_light(int fd) {
//     std::vector<uint8_t> cmd = {0xA0, 0x01, 0x03, 0xA4};
//     std::vector<uint8_t> expected = {0xA0, 0x01, 0x01, 0xA2};
//     return sendAndWaitResponse(fd, cmd, expected);
// }

// bool RobotControl::close_light(int fd) {
//     std::vector<uint8_t> cmd = {0xA0, 0x01, 0x02, 0xA3};
//     std::vector<uint8_t> expected = {0xA0, 0x01, 0x00, 0xA1};
//     return sendAndWaitResponse(fd, cmd, expected);
// }

// bool RobotControl::open_brush_head(int fd){
//     std::vector<uint8_t> cmd = {0xA0, 0x01, 0x02, 0xA3};
//     std::vector<uint8_t> expected = {0xA0, 0x01, 0x00, 0xA1};
//     return sendAndWaitResponse(fd, cmd, expected);
// }

// bool RobotControl::close_brush_head(int fd){
//     std::vector<uint8_t> cmd = {0xA0, 0x01, 0x02, 0xA3};
//     std::vector<uint8_t> expected = {0xA0, 0x01, 0x00, 0xA1};
//     return sendAndWaitResponse(fd, cmd, expected);
// }

bool RobotControl::open_brush_head(int fd) {
    std::vector<uint8_t> cmd = {0xA0, 0x02, 0x01, 0xA3};
    std::vector<uint8_t> expected = {0x43, 0x48, 0x32, 0x3A, 0x4F, 0x4E, 0x0D, 0x0A};
    return sendAndWaitResponse(fd, cmd, expected);
}

bool RobotControl::close_brush_head(int fd) {
    std::vector<uint8_t> cmd = {0xA0, 0x02, 0x00, 0xA2};
    std::vector<uint8_t> expected = {0x43, 0x48, 0x32, 0x3A, 0x4F, 0x46, 0x46, 0x0D, 0x0A};
    return sendAndWaitResponse(fd, cmd, expected);
}

bool RobotControl::open_light(int fd) {
    std::vector<uint8_t> cmd = {0xA0, 0x01, 0x01, 0xA2};
    std::vector<uint8_t> expected = {0x43, 0x48, 0x31, 0x3A, 0x4F, 0x4E, 0x0D, 0x0A};
    return sendAndWaitResponse(fd, cmd, expected);
}

bool RobotControl::close_light(int fd) {
    std::vector<uint8_t> cmd = {0xA0, 0x01, 0x00, 0xA1};
    std::vector<uint8_t> expected = {0x43, 0x48, 0x31, 0x3A, 0x4F, 0x46, 0x46, 0x0D, 0x0A};
    return sendAndWaitResponse(fd, cmd, expected);
}

bool RobotControl::open_fan(int fd){
    std::vector<uint8_t> cmd = {0xA0, 0x03, 0x01, 0xA4};
    std::vector<uint8_t> expected = {0x43, 0x48, 0x33, 0x3A, 0x4F, 0x4E, 0x0D, 0x0A};
    return sendAndWaitResponse(fd, cmd, expected);
}

bool RobotControl::close_fan(int fd){
    std::vector<uint8_t> cmd = {0xA0, 0x03, 0x00, 0xA3};
    std::vector<uint8_t> expected = {0x43, 0x48, 0x33, 0x3A, 0x4F, 0x46, 0x46, 0x0D, 0x0A};
    return sendAndWaitResponse(fd, cmd, expected);
}