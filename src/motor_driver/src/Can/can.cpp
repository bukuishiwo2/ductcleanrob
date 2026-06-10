#include "motor_driver/can.h"

float uint16_to_float(uint16_t x,float x_min,float x_max,int bits)
{ // 4位16进制数据to浮点型数据
    uint32_t span = (1 << bits) - 1;
    float offset = x_max - x_min;
    return offset * x / span + x_min;
}

robstrideCan::canDriver::canDriver(string node_name, string sub_topic, string pub_topic)
: rclcpp::Node(node_name)
{
    this->declare_parameter<int>("frequency", 10);
    this->declare_parameter<bool>("debug", false);

    this->get_parameter_or<int>("frequency", frequency_, 10);
    this->get_parameter_or<bool>("debug", debug_, false);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    can_msgs_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        sub_topic, qos, bind(&canDriver::canSender, this, std::placeholders::_1));
    can_msg_pub_ = this->create_publisher<can_msgs::msg::Frame>(pub_topic, qos);
    // 初始化 receiver_
    try {
        receiver_ = std::make_unique<SocketCanReceiver>("can0", false);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize SocketCanReceiver: %s", e.what());
    }

    // 创建 10Hz 的计时器
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1000/(frequency_*4)),
        std::bind(&canDriver::canReceiver, this));
    
    RCLCPP_INFO(this->get_logger(), "CAN Community Start Success! 😊");
}

void robstrideCan::canDriver::canSender(can_msgs::msg::Frame::SharedPtr msg){
    stringstream cmd_ss;
    cmd_ss << "cansend can0 ";
    if(msg->is_extended){ // 扩展帧
        cmd_ss << std::hex << std::setw(8) << std::setfill('0') << msg->id << "#";
    }else { // 标准帧
        cmd_ss << std::hex << std::setw(3) << std::setfill('0') << msg->id << "#";
    }
    for (size_t i = 0; i < msg->data.size(); ++i)
    {
        cmd_ss << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(msg->data[i]);
    }

    int ret = std::system(cmd_ss.str().c_str()); // can指令下发
    if (debug_){
        RCLCPP_INFO(this->get_logger(), "ret: %d", ret);
    }
    
    if (debug_) RCLCPP_INFO(this->get_logger(), "Executing CAN command: %s", cmd_ss.str().c_str());
    
    if(ret==1){
        RCLCPP_WARN(this->get_logger(), "System error : cannot send command ! error_code : %d", ret);
    }else{
        if(debug_){
            RCLCPP_INFO(this->get_logger(),"CAN command sent : %s", cmd_ss.str().c_str());
        }
    }
}

void robstrideCan::canDriver::canReceiver(){
    try {
        receive_id = receiver_->receive(CAN_RxDataFrame_, interval_ns_);
        // canRobStride_paraParse(receive_id.get()); // robstrideCan的扩展ID进行解析
        if(uint8_t((receive_id.get()>>8)&0xFF) == robstride1_motor_canId){ // RobStride1关节电机
            can_feedBack_frame.header.frame_id = "joint1_feedBack";
        }else if(uint8_t((receive_id.get()>>8)&0xFF) == robstride2_motor_canId){ // RobStride2关节电机
            can_feedBack_frame.header.frame_id = "joint2_feedBack";
        }else if(receive_id.is_extended()==false){ // 轮毂电机
            can_feedBack_frame.header.frame_id = "wheel_feedBack";
        }
        can_feedBack_frame.header.stamp = this->now();
        can_feedBack_frame.is_extended = receive_id.is_extended() ? true : false;
        can_feedBack_frame.is_rtr = false;
        can_feedBack_frame.is_error = false;
        can_feedBack_frame.dlc = 8;
        can_feedBack_frame.id = receive_id.get();
        for (size_t i = 0; i < 8; i++){
            can_feedBack_frame.data[i] = CAN_RxDataFrame_[i];
        }
        can_msg_pub_->publish(std::move(can_feedBack_frame));
    } catch (const std::exception & ex) {
        if (debug_){
            RCLCPP_WARN(this->get_logger(), "---------CAN receive-------");
        }
    }
}

void robstrideCan::canDriver::canRobStride_paraParse(uint32_t extendedID){
// 对 robstrideCan的扩展ID进行解析
    // 提取 Bit28~bit24
    uint8_t bit28_24 = (extendedID >> 24) & 0x1F;
    std::cout << "Bit28~Bit24: 0x" << std::hex << static_cast<int>(bit28_24) << std::endl;

    // 提取 Bit8~Bit15（当前电机 CAN ID）
    uint8_t motorCANID = (extendedID >> 8) & 0xFF;
    std::cout << "Current Motor CAN ID: 0x" << std::hex << static_cast<int>(motorCANID) << std::endl;

    // 提取 Bit21~16（故障信息）
    uint8_t faultInfo = (extendedID >> 16) & 0x3F;
    std::cout << "Fault Information: 0x" << std::hex << static_cast<int>(faultInfo) << std::endl;

    // 解析故障信息
    bool uncalibrated = (faultInfo & (1 << 5)) != 0;
    bool overload = (faultInfo & (1 << 4)) != 0;
    bool magneticEncodingFault = (faultInfo & (1 << 3)) != 0;
    bool overTemperature = (faultInfo & (1 << 2)) != 0;
    bool driveFault = (faultInfo & (1 << 1)) != 0;
    bool underVoltage = (faultInfo & (1 << 0)) != 0;

    std::cout << "Uncalibrated: " << (uncalibrated ? "Yes" : "No") << std::endl;
    std::cout << "Overload: " << (overload ? "Yes" : "No") << std::endl;
    std::cout << "Magnetic Encoding Fault: " << (magneticEncodingFault ? "Yes" : "No") << std::endl;
    std::cout << "Over Temperature: " << (overTemperature ? "Yes" : "No") << std::endl;
    std::cout << "Drive Fault: " << (driveFault ? "Yes" : "No") << std::endl;
    std::cout << "Under Voltage: " << (underVoltage ? "Yes" : "No") << std::endl;

    // 提取 Bit22~23（模式状态）
    uint8_t modeStatus = (extendedID >> 22) & 0x03;
    std::cout << "Mode Status: ";
    switch (modeStatus) {
        case 0:
            std::cout << "Reset Mode" << std::endl;
            break;
        default:
            std::cout << "Unknown Mode" << std::endl;
            break;
    }

    // 提取 Bit7~0（主机 CAN ID）
    uint8_t hostCANID = extendedID & 0xFF;
    std::cout << "Host CAN ID: 0x" << std::hex << static_cast<int>(hostCANID) << std::endl;
}
