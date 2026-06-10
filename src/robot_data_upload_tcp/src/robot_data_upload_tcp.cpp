#include "robot_data_upload_tcp.h"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <unordered_map>
#include <cmath>
#include "nlohmann/json.hpp"
#include "TcpClient.h" // 包含 TcpClient 的完整定义
#include <openssl/md5.h>
#include <openssl/evp.h>
#include <ifaddrs.h>
#include <netpacket/packet.h>
#include <fstream>
#include <vector>
#include <algorithm>
#include <iomanip>
#include <sstream>

using json = nlohmann::json;
using namespace std::chrono_literals;


RobotDataUploadTcpNode::RobotDataUploadTcpNode()
    : Node("robot_data_upload_tcp_node"),
      start_time_(std::chrono::steady_clock::now()) // 初始化启动时间
{
    RCLCPP_INFO(this->get_logger(), "[DEBUG] 开始构造 RobotDataUploadTcpNode");
    
    // 声明并获取参数
    RCLCPP_INFO(this->get_logger(), "[DEBUG] 开始声明和获取参数");
    this->declare_parameter<std::string>("host", "192.168.31.9");
    // this->declare_parameter<std::string>("host", "192.168.144.20");
    this->declare_parameter<std::string>("port", "18888");

    // 声明默认处理间隔参数
    this->declare_parameter<int>("default_process_interval_ms", 1000);
    // 获取默认处理间隔参数
    default_process_interval_ms_ = this->get_parameter("default_process_interval_ms").as_int();
    
    // 声明各模块的处理间隔参数
    this->declare_parameter<int>("vision_status_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("lidar_status_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("ptz_status_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("light_status_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("battery_data_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("operation_mode_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("driver_status_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("gear_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("speed_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("distance_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("zoom_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("oas_interval_ms", default_process_interval_ms_);
    // 清洁机器人相关处理时间间隔参数
    this->declare_parameter<int>("angle_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("clear_mode_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("fan_switch_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("size_width_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("size_height_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("arm_end_pose_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("arm_clean_info_interval_ms", default_process_interval_ms_);

    this->declare_parameter<int>("arm_clean_update_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("obstacle_counter_interval_ms", default_process_interval_ms_);
    this->declare_parameter<int>("enable_second_joystick_interval_ms", default_process_interval_ms_);
    

    // 获取各模块的处理间隔参数并存储到映射表中
    module_process_intervals_["vision_status"] = this->get_parameter("vision_status_interval_ms").as_int();
    module_process_intervals_["lidar_status"] = this->get_parameter("lidar_status_interval_ms").as_int();
    module_process_intervals_["ptz_status"] = this->get_parameter("ptz_status_interval_ms").as_int();
    module_process_intervals_["light_status"] = this->get_parameter("light_status_interval_ms").as_int();
    module_process_intervals_["battery_data"] = this->get_parameter("battery_data_interval_ms").as_int();
    module_process_intervals_["operation_mode"] = this->get_parameter("operation_mode_interval_ms").as_int();
    module_process_intervals_["driver_status"] = this->get_parameter("driver_status_interval_ms").as_int();
    module_process_intervals_["gear"] = this->get_parameter("gear_interval_ms").as_int();
    module_process_intervals_["speed"] = this->get_parameter("speed_interval_ms").as_int();
    module_process_intervals_["distance"] = this->get_parameter("distance_interval_ms").as_int();
    module_process_intervals_["zoom"] = this->get_parameter("zoom_interval_ms").as_int();
    module_process_intervals_["oas"] = this->get_parameter("oas_interval_ms").as_int();

    // 清洁机器人相关
    module_process_intervals_["angle"] = this->get_parameter("angle_interval_ms").as_int();
    module_process_intervals_["clear_mode"] = this->get_parameter("clear_mode_interval_ms").as_int();
    module_process_intervals_["fan_switch"] = this->get_parameter("fan_switch_interval_ms").as_int();

    module_process_intervals_["size_width"] = this->get_parameter("size_width_interval_ms").as_int();
    module_process_intervals_["size_height"] = this->get_parameter("size_height_interval_ms").as_int();
    module_process_intervals_["arm_end_pose"] = this->get_parameter("arm_end_pose_interval_ms").as_int();
    module_process_intervals_["arm_clean_info"] = this->get_parameter("arm_clean_info_interval_ms").as_int();

    module_process_intervals_["arm_clean_update"] = this->get_parameter("arm_clean_update_interval_ms").as_int();
    module_process_intervals_["obstacle_count"] = this->get_parameter("obstacle_counter_interval_ms").as_int();
    module_process_intervals_["enable_second_joystick"] = this->get_parameter("enable_second_joystick_interval_ms").as_int();

    // 声明参数（host和port已在上面声明）
    
    // topic 默认值
    this->declare_parameter<std::string>("vision_status_topic", "/camera/color/image_raw"); // 已核对
    this->declare_parameter<std::string>("lidar_status_topic", "/scan"); // 已核对
    this->declare_parameter<std::string>("ptz_status_topic", "ptz_state"); // 已核对
    this->declare_parameter<std::string>("light_status_topic", "/output/sbus/cmd_light"); // 已核对
    this->declare_parameter<std::string>("battery_topic", "battery_level"); // 已核对
    this->declare_parameter<std::string>("operation_mode_topic", "/output/sbus/operation_mode"); // 操作模式,待核对
    this->declare_parameter<std::string>("gear_topic", "output/sbus/cmd_speed_gear"); // 档位,待核对
    this->declare_parameter<std::string>("speed_topic", "wheel_joint_states");  // 速度, 待核对
    this->declare_parameter<std::string>("distance_topic", "wheel_absolute_odom"); // 里程,待核对
    this->declare_parameter<std::string>("zoom_topic", "/zoom_value"); // 变焦
    this->declare_parameter<std::string>("oas_topic", "ObstacleMinDist"); // 避障

    this->declare_parameter<std::string>("angle_topic", "arm_joint_states"); // 角度
    this->declare_parameter<std::string>("clear_mode_topic", "/sbus/arm_mode"); // 清洁模式
    this->declare_parameter<std::string>("fan_switch_topic", "/output/sbus/cmd_fan"); // 风扇开关

    this->declare_parameter<std::string>("size_width_topic", "/pipeline_size_width"); // 管道宽度
    this->declare_parameter<std::string>("size_height_topic", "pipeline_size_height"); // 管道高度
    this->declare_parameter<std::string>("arm_end_pose_topic", "/arm_end_pose"); // 机械臂末端位姿
    this->declare_parameter<std::string>("arm_clean_info_topic", "arm_clean_info"); // 机械臂清洁信息
    this->declare_parameter<std::string>("arm_clean_update_topic", "arm_clean_update");
    this->declare_parameter<std::string>("obstacle_counter_topic", "/obstacle_count");
    this->declare_parameter<std::string>("enable_second_joystick_topic", "/sbus/hollow_motor_right_enable"); // 是否启用第二个遥控


    this->declare_parameter<double>("max_speed_limit", 2.0);
    this->declare_parameter<std::string>("device_name", "名称: 管道巡检机器人");
    this->declare_parameter<std::string>("model_name", "型号: ZHROB-X1");
    this->declare_parameter<std::string>("version_number", "版本号: V1.024");
    this->declare_parameter<std::string>("serial_number", "序列号: 0000000000000000000002");
    this->declare_parameter<std::string>("size", "尺寸(长×宽×高): 419×346×362mm");
    this->declare_parameter<std::string>("weight", "重量: 19kg");
    this->declare_parameter<int>("app_model_name", 1);

    // 获取topic
    this->get_parameter("vision_status_topic", vision_status_topic_);
    this->get_parameter("lidar_status_topic", lidar_status_topic_);
    this->get_parameter("ptz_status_topic", ptz_status_topic_);
    this->get_parameter("light_status_topic", light_status_topic_);
    this->get_parameter("battery_topic", battery_topic_);
    this->get_parameter("operation_mode_topic", operation_mode_topic_);
    this->get_parameter("gear_topic", gear_topic_);
    this->get_parameter("speed_topic", speed_topic_);
    this->get_parameter("distance_topic", distance_topic_);
    this->get_parameter("zoom_topic", zoom_topic_);
    this->get_parameter("oas_topic", oas_topic_);
    this->get_parameter("angle_topic", angle_topic_);
    this->get_parameter("clear_mode_topic", clear_mode_topic_);
    this->get_parameter("fan_switch_topic", fan_switch_topic_);

    this->get_parameter("size_width_topic", size_width_topic_);
    this->get_parameter("size_height_topic", size_height_topic_);
    this->get_parameter("arm_end_pose_topic", arm_end_pose_topic_);
    this->get_parameter("arm_clean_info_topic", arm_clean_info_topic_);
    this->get_parameter("arm_clean_update_topic", arm_clean_update_topic_);
    this->get_parameter("obstacle_counter_topic", obstacle_counter_topic_);
    this->get_parameter("enable_second_joystick_topic", enable_second_joystick_topic_);




    this->get_parameter("max_speed_limit", max_speed_limit_);
    this->get_parameter("device_name", device_name_);
    this->get_parameter("model_name", model_name_);
    this->get_parameter("version_number", version_number_);
    this->get_parameter("serial_number", serial_number_);
    this->get_parameter("size", size_);
    this->get_parameter("weight", weight_);
    this->get_parameter("app_model_name", app_model_name_);




    // sub topic  
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 开始创建订阅者");
    vision_status_sub_ = this->create_subscription<sensor_msgs::msg::Image>(vision_status_topic_, 1, std::bind(&RobotDataUploadTcpNode::visionStatusCallback, this, std::placeholders::_1));
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 创建 vision_status_sub_ 成功");
    lidar_status_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(lidar_status_topic_, 1, std::bind(&RobotDataUploadTcpNode::lidarStatusCallback, this, std::placeholders::_1));
    ptz_status_sub_ = this->create_subscription<std_msgs::msg::Bool>(ptz_status_topic_, 1, std::bind(&RobotDataUploadTcpNode::ptzStatusCallback, this, std::placeholders::_1));
    light_status_sub_ = this->create_subscription<std_msgs::msg::Bool>(light_status_topic_, 1, std::bind(&RobotDataUploadTcpNode::lightStatusCallback, this, std::placeholders::_1));
    battery_sub_ = this->create_subscription<std_msgs::msg::Float32>(battery_topic_, 1, std::bind(&RobotDataUploadTcpNode::batteryDataCallback, this, std::placeholders::_1));
    operation_mode_sub_ = this->create_subscription<std_msgs::msg::Int32>(operation_mode_topic_, 10, std::bind(&RobotDataUploadTcpNode::operationModeCallback, this, std::placeholders::_1));
    gear_sub_ = this->create_subscription<std_msgs::msg::Int32>(gear_topic_, 10, std::bind(&RobotDataUploadTcpNode::gearCallback, this, std::placeholders::_1));
    speed_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(speed_topic_, 10, std::bind(&RobotDataUploadTcpNode::speedCallback, this, std::placeholders::_1));
    distance_sub_ = this->create_subscription<std_msgs::msg::Float64>(distance_topic_, 10, std::bind(&RobotDataUploadTcpNode::distanceCallback, this, std::placeholders::_1));
    zoom_sub_ = this->create_subscription<std_msgs::msg::Float64>(zoom_topic_, 10, std::bind(&RobotDataUploadTcpNode::zoomCallback, this, std::placeholders::_1));
    // 避障距离
    oas_sub_ = this->create_subscription<obstacle_dect_msgs::msg::ObstacleInfo>(oas_topic_, 10, std::bind(&RobotDataUploadTcpNode::oasCallback, this, std::placeholders::_1));
    
    // 清洁机器人相关订阅
    angle_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(angle_topic_, 10, std::bind(&RobotDataUploadTcpNode::angleCallback, this, std::placeholders::_1));
    clear_mode_sub_ = this->create_subscription<std_msgs::msg::Bool>(clear_mode_topic_, 10, std::bind(&RobotDataUploadTcpNode::clearModeCallback, this, std::placeholders::_1));
    fan_switch_sub_ = this->create_subscription<std_msgs::msg::Bool>(fan_switch_topic_, 10, std::bind(&RobotDataUploadTcpNode::fanSwitchCallback, this, std::placeholders::_1));
    
    size_width_sub_ = this->create_subscription<std_msgs::msg::Float32>(size_width_topic_, 10, std::bind(&RobotDataUploadTcpNode::sizeWidthCallback, this, std::placeholders::_1));
    size_height_sub_ = this->create_subscription<std_msgs::msg::Float32>(size_height_topic_, 10, std::bind(&RobotDataUploadTcpNode::sizeHeightCallback, this, std::placeholders::_1));
    arm_end_pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(arm_end_pose_topic_, 10, std::bind(&RobotDataUploadTcpNode::armEndPoseCallback, this, std::placeholders::_1));
    arm_clean_info_sub_ = this->create_subscription<obstacle_dect_msgs::msg::ArmCleanInfo>(arm_clean_info_topic_, 10, std::bind(&RobotDataUploadTcpNode::armCleanInfoCallback, this, std::placeholders::_1));
    arm_clean_update_sub_ = this->create_subscription<obstacle_dect_msgs::msg::ArmCleanUpdate>(arm_clean_update_topic_, 10, std::bind(&RobotDataUploadTcpNode::armCleanUpdateCallback, this, std::placeholders::_1));
    obstacle_counter_sub_ = this->create_subscription<std_msgs::msg::Int32>(obstacle_counter_topic_, 10, std::bind(&RobotDataUploadTcpNode::obstacleCountCallback, this, std::placeholders::_1));
    enable_second_joystick_sub_ = this->create_subscription<std_msgs::msg::Bool>(enable_second_joystick_topic_, 10, std::bind(&RobotDataUploadTcpNode::enableSecondJoystickCallback, this, std::placeholders::_1));
    
    
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 所有订阅者创建完成");



    // 定时器将在 initialize() 方法中创建，确保在 client_ 初始化后才开始工作

    RCLCPP_INFO(this->get_logger(), "[DEBUG] RobotDataUploadTcpNode 构造函数完成");
}


void RobotDataUploadTcpNode::initialize() {

    // RCLCPP_INFO(this->get_logger(), "Initializing TCP client and network thread...");

    // Get parameters
    std::string host = this->get_parameter("host").as_string();
    std::string port = this->get_parameter("port").as_string();


    // NOW it is safe to call shared_from_this()
    auto node_ptr = std::dynamic_pointer_cast<rclcpp::Node>(this->shared_from_this());
    client_ = std::make_shared<TcpClient>(io_context_, node_ptr);
    // RCLCPP_INFO(this->get_logger(), "Connecting to TCP server at %s:%s", host.c_str(), port.c_str());
    client_->connect(host, port);

    // Start the network thread
    network_thread_ = std::thread([this]() {
        // RCLCPP_INFO(this->get_logger(), "Network thread started.");
        try {
            io_context_.run();
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Network thread exception: %s", e.what());
        }
        // RCLCPP_INFO(this->get_logger(), "Network thread finished.");
    });
    
    // 创建定时器，确保在 client_ 初始化后才创建
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 开始创建各种定时器");

    running_time_timer_ = this->create_wall_timer(
        std::chrono::seconds(3),
        std::bind(&RobotDataUploadTcpNode::sendRunningTimeData, this)
    );

    max_speed_limit_timer_ = this->create_wall_timer(
        std::chrono::seconds(3),
        std::bind(&RobotDataUploadTcpNode::sendMaxSpeedLimit, this)
    );
    device_name_timer_ = this->create_wall_timer(
        std::chrono::seconds(3),
        std::bind(&RobotDataUploadTcpNode::sendDeviceName, this)
    );
    model_name_timer_ = this->create_wall_timer(
        std::chrono::seconds(3),
        std::bind(&RobotDataUploadTcpNode::sendModelName, this)
    );
    version_number_timer_ = this->create_wall_timer(
        std::chrono::seconds(3),
        std::bind(&RobotDataUploadTcpNode::sendVersionNumber, this)
    );
    serial_number_timer_ = this->create_wall_timer(
        std::chrono::seconds(3),
        std::bind(&RobotDataUploadTcpNode::sendSerialNumber, this)
    );
    size_timer_ = this->create_wall_timer(
        std::chrono::seconds(3),
        std::bind(&RobotDataUploadTcpNode::sendSize, this)
    );
    weight_timer_ = this->create_wall_timer(
        std::chrono::seconds(3),
        std::bind(&RobotDataUploadTcpNode::sendWeight, this)
    );
    app_model_name_timer_ = this->create_wall_timer(
        std::chrono::seconds(3),
        std::bind(&RobotDataUploadTcpNode::sendAppModelName, this)
    );

    uuid_timer_ = this->create_wall_timer(
        std::chrono::seconds(3),
        std::bind(&RobotDataUploadTcpNode::sendUuid, this)
    );

    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 所有定时器创建完成");

    // RCLCPP_INFO(this->get_logger(), "Initialization complete.");

}


// 双目视觉
void RobotDataUploadTcpNode::visionStatusCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
    // RCLCPP_DEBUG(this->get_logger(), "[DEBUG] 进入 visionStatusCallback");
    // 检查是否达到处理间隔时间，如果没有达到则跳过处理
    // 可以直接使用模块名称，会自动使用该模块配置的处理间隔时间
    if (!shouldProcess("vision_status")) {
        return;
    }
    
    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] visionStatusCallback: TCP client is not initialized");
        return;
    }
    
    // 更新相机状态
    vision_status = !msg->data.empty();

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    // 构建JSON消息
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "status";
    j["data"]["vision"] = vision_status;

    // 发送数据
    client_->write(j.dump());
}

// 雷达状态
void RobotDataUploadTcpNode::lidarStatusCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    // RCLCPP_DEBUG(this->get_logger(), "[DEBUG] 进入 lidarStatusCallback");

    if (!shouldProcess("lidar_status")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] lidarStatusCallback: TCP client is not initialized");
        return;
    }

    lidar_status = !msg->ranges.empty();

        // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();


    json j;

    j["timestamp"] = timestamp;
    j["type"] = "status";
    j["data"]["lidar"] = lidar_status;

    // 发送数据
    client_->write(j.dump());

}

// 云台ptz状态
void RobotDataUploadTcpNode::ptzStatusCallback(const std_msgs::msg::Bool::SharedPtr msg) {
    
    if(!shouldProcess("ptz_status")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] ptzStatusCallback: TCP client is not initialized");
        return;
    }

    ptz_status = msg->data;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;

    j["timestamp"] = timestamp;
    j["type"] = "status";
    j["data"]["ptz"] = ptz_status;

    // 发送数据
    client_->write(j.dump());
}


// 第二路遥控启用状态
void RobotDataUploadTcpNode::enableSecondJoystickCallback(const std_msgs::msg::Bool::SharedPtr msg) {

    if(!shouldProcess("enable_second_joystick")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] enableSecondJoystickCallback: TCP client is not initialized");
        return;
    }

    enable_second_joystick = msg->data;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
    
    json j;

    j["timestamp"] = timestamp;
    j["type"] = "status";
    j["data"]["joystick"] = enable_second_joystick;

    // RCLCPP_WARN(this->get_logger(), "[joystick] enableSecondJoystickCallback: %d", enable_second_joystick);
    // 发送数据
    client_->write(j.dump());
}

void RobotDataUploadTcpNode::lightStatusCallback(const std_msgs::msg::Bool::SharedPtr msg) {
    if(!shouldProcess("light_status")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] lightStatusCallback: TCP client is not initialized");
        return;
    }

    light_status = msg->data;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();

    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;

    j["timestamp"] = timestamp;
    j["type"] = "status";
    j["data"]["light"] = light_status;

    // 发送数据
    client_->write(j.dump());

}

// 电池电量
void RobotDataUploadTcpNode::batteryDataCallback(const std_msgs::msg::Float32::SharedPtr msg) {
    if(!shouldProcess("battery_data")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] batteryDataCallback: TCP client is not initialized");
        return;
    }

    battery_value = msg->data;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;

    j["timestamp"] = timestamp;
    j["type"] = "status";
    j["data"]["battery"] = battery_value;

    // 发送数据
    client_->write(j.dump());

    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 开始发送电池数据: %f", battery_value);

}


// 操作模式
void RobotDataUploadTcpNode::operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg) {
    if(!shouldProcess("operation_mode")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] operationModeCallback: TCP client is not initialized");
        return;
    }

    operation_mode = msg->data;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;

    j["timestamp"] = timestamp;
    j["type"] = "drive";
    j["data"]["operation_mode"] = operation_mode;

    // 发送数据
    client_->write(j.dump());
}

// 挡位
void RobotDataUploadTcpNode::gearCallback(const std_msgs::msg::Int32::SharedPtr msg) {
    if(!shouldProcess("gear")) {
        return;
    }
    
    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] gearCallback: TCP client is not initialized");
        return;
    }
    
    gear_value = msg->data;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    gear_value = msg->data;
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "drive";
    j["data"]["gear"] = gear_value;

    // 发送数据
    client_->write(j.dump());

}


// 速度
void RobotDataUploadTcpNode::speedCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if(!shouldProcess("speed")) {
        return;
    }

    // 检查消息是否有效以及velocity数组大小
    if (!msg || msg->velocity.empty()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] speedCallback: Invalid message or empty velocity data");
        return;
    }

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
  
    // speed_value = std::round(std::abs(msg->velocity[0]) * 10.0) / 10.0;

    json j;
    j["timestamp"] = timestamp;
    j["type"] = "drive";
    j["data"]["speed"] = std::abs(msg->velocity[0]);;

    // 检查client_是否有效再发送数据
    if (client_) {
        client_->write(j.dump());
    } else {
        RCLCPP_WARN(this->get_logger(), "[WARNING] speedCallback: TCP client is not initialized");
    }
}

// 里程
void RobotDataUploadTcpNode::distanceCallback(const std_msgs::msg::Float64::SharedPtr msg) {
    if(!shouldProcess("distance")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] distanceCallback: TCP client is not initialized");
        return;
    }

    double t = std::abs(msg->data);
    if (t < 0.1) {
        distance_value = 0.0;
    } else {
        distance_value = static_cast<double>(t);
    }
    

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;

    j["timestamp"] = timestamp;
    j["type"] = "drive";
    j["data"]["odometer"] = distance_value;

    // 发送数据
    client_->write(j.dump());
}


// 变焦
void RobotDataUploadTcpNode::zoomCallback(const std_msgs::msg::Float64::SharedPtr msg) {
    if(!shouldProcess("zoom")) {
        return;
    }
    
    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] zoomCallback: TCP client is not initialized");
        return;
    }
    
    zoom_value= msg->data;
    // 获取系统时间用于时间戳   
    
    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;

    j["timestamp"] = timestamp;
    j["type"] = "drive";
    j["data"]["zoom"] = zoom_value;

    // 发送数据
    client_->write(j.dump());

}


// 障碍物距离
void RobotDataUploadTcpNode::oasCallback(const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg) {
    if(!shouldProcess("oas")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] oasCallback: TCP client is not initialized");
        return;
    }

    front_dist = msg->front_obs_min_dist;
    left_dist = msg->left_obs_min_dist; 
    right_dist = msg->right_obs_min_dist;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
    
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "oas";
    j["data"]["f"] = front_dist;
    j["data"]["l"] = left_dist;
    j["data"]["r"] = right_dist;

    // 发送数据
    client_->write(j.dump());

    json j2;
    j2["timestamp"] = timestamp;
    j2["type"] = "message";
    j2["data"]["oasf"] = front_dist;

    client_->write(j2.dump());
}

// // 角度
void RobotDataUploadTcpNode::angleCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    // RCLCPP_INFO(this->get_logger(), "[DEBUG]  进入到angleCallback");

    if(!shouldProcess("angle")) {
        // RCLCPP_INFO(this->get_logger(), "[DEBUG]  进入到angleCallback未到时间结束运行");

        return;
    }

    // 检查消息是否有效以及position数组大小
    if (!msg || msg->position.size() < 3) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] angleCallback: Invalid message or insufficient position data (size: %zu)", 
                    msg ? msg->position.size() : 0);
        return;
    }

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    int32_t left_and_right_angle = static_cast<int32_t>(std::round(msg->position[0]));
    int32_t up_and_down_angle = static_cast<int32_t>(std::round(msg->position[1]));
    int32_t rotation_angle = static_cast<int32_t>(std::round(msg->position[2]));  

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] angleCallback: TCP client is not initialized");
        return;
    }

    try {
        // 左右角度
        json j = json::object();
        j["timestamp"] = timestamp;
        j["type"] = "swing";
        j["data"] = json::object();
        j["data"]["DeflectionAngle"] = left_and_right_angle;
        // 发送数据
        std::string json_str = j.dump();
        client_->write(json_str);
        //RCLCPP_INFO(this->get_logger(), "[DEBUG] 左右角度: %d", left_and_right_angle);

        // 上下角度
        json j2 = json::object();
        j2["timestamp"] = timestamp;
        j2["type"] = "swing";
        j2["data"] = json::object();
        j2["data"]["PitchAngle"] = up_and_down_angle;
        // 发送数据
        std::string json_str2 = j2.dump();
        client_->write(json_str2);
        //RCLCPP_INFO(this->get_logger(), "[DEBUG] 上下角度: %d", up_and_down_angle);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "angleCallback JSON error: %s", e.what());
        return;
    }

    try {
        // 旋转角度
        json j3 = json::object();
        j3["timestamp"] = timestamp;
        j3["type"] = "swing";
        j3["data"] = json::object();
        j3["data"]["BrushAngle"] = rotation_angle;
        std::string json_str3 = j3.dump();
        client_->write(json_str3);
        // RCLCPP_INFO(this->get_logger(), "[DEBUG] 旋转角度: %d", rotation_angle);

        // 读取msg->data 是否有数据,判断摆臂是否正常
        json j4 = json::object();
        j4["data"] = json::object();
        if(msg && msg->position.size() > 0) {
            // 发送数据
            j4["data"]["Swing"] = true;
            // RCLCPP_INFO(this->get_logger(), "[DEBUG] 摆臂状态: %d", 1);
        } else {
            j4["data"]["Swing"] = false;
            // RCLCPP_INFO(this->get_logger(), "[DEBUG] 摆臂状态: %d", 0);
        }
        j4["timestamp"] = timestamp;
        j4["type"] = "status";
        std::string json_str4 = j4.dump();
        client_->write(json_str4);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "angleCallback rotation JSON error: %s", e.what());
        return;
    }

}


// 管道宽度
void RobotDataUploadTcpNode::sizeWidthCallback(const std_msgs::msg::Float32::SharedPtr msg) {
    if(!shouldProcess("size_width")) {
        return;
    }
    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] sizeWidthCallback: TCP client is not initialized");
        return;
    }

    size_width = msg->data;
    // 打印日志
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 管道宽度: %.2f", size_width);
    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;
    j["timestamp"] = timestamp;
    j["type"] = "swing";
    j["data"]["width"] = size_width;
    // 发送数据
    client_->write(j.dump());

}

// 管道高度
void RobotDataUploadTcpNode::sizeHeightCallback(const std_msgs::msg::Float32::SharedPtr msg) {
    if(!shouldProcess("size_height")) {
        return;
    }
    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] sizeHeightCallback: TCP client is not initialized");
        return;
    }
    size_height = msg->data;
    // 打印日志
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 管道高度: %.2f", size_height);
    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "swing";
    j["data"]["height"] = size_height;
    // 发送数据
    client_->write(j.dump());

}

// 机械臂末端位姿
void RobotDataUploadTcpNode::armEndPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg) {
    if(!shouldProcess("arm_end_pose")) {
        return;
    }
    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] armEndPoseCallback: TCP client is not initialized");
        return;
    }

    arm_end_x = msg->position.x;
    arm_end_y = msg->position.z;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "swing";
    j["data"]["x"] = arm_end_x;

    // 打印日志
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 机械臂末端位姿 x: %.2f, y: %.2f", arm_end_x, arm_end_y);
    // 发送数据
    client_->write(j.dump());

    json j2;
    j2["timestamp"] = timestamp;
    j2["type"] = "swing";
    j2["data"]["y"] = arm_end_y;
    client_->write(j2.dump());

}


// // 清洁模式
// // 清洁模式
void RobotDataUploadTcpNode::clearModeCallback(const std_msgs::msg::Bool::SharedPtr msg) {
    if(!shouldProcess("clear_mode")) {
        return;
    }
    
    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] clearModeCallback: TCP client is not initialized");
        return;
    }
    
    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;
    j["timestamp"] = timestamp;
    j["type"] = "swing";
    j["data"]["ArmStatus"] =  msg->data;

    // 发送数据
    client_->write(j.dump());

    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 清洁模式: %d", msg->data);
}

// // 风扇开关
void RobotDataUploadTcpNode::fanSwitchCallback(const std_msgs::msg::Bool::SharedPtr msg) {
    if(!shouldProcess("fan_switch")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] fanSwitchCallback: TCP client is not initialized");
        return;
    }

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;
    j["timestamp"] = timestamp;
    j["type"] = "swing";
    j["data"]["VacuumMotor"] = msg->data;

    // 发送数据
    // 发送数据
    client_->write(j.dump());
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 风扇开关: %d", msg->data);

}

// 机械臂清洁信息
void RobotDataUploadTcpNode::armCleanInfoCallback(const obstacle_dect_msgs::msg::ArmCleanInfo::SharedPtr msg) {
    if(!shouldProcess("arm_clean_info")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] armCleanInfoCallback: TCP client is not initialized");
        return;
    }

    // 映射 clean_single_area 到 Cleanposition
    // clean_single_area: 0:nothing 1:left side 2:floor side 3:right side 4:ground side

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;
    j["timestamp"] = timestamp;
    j["type"] = "swing";
    j["data"]["Cleanposition"] = msg->clean_single_area;

    // 发送数据
    client_->write(j.dump());
}


// 检查是否达到处理间隔时间
bool RobotDataUploadTcpNode::shouldProcess(const std::string& module_name, int interval_ms) {
    // 获取当前时间
    auto current_time = std::chrono::steady_clock::now();
    
    // 如果没有指定间隔时间，则从映射表中获取对应模块的处理间隔时间
    if (interval_ms <= 0) {
        // 如果映射表中存在该模块的处理间隔时间，则使用该值
        if (module_process_intervals_.find(module_name) != module_process_intervals_.end()) {
            interval_ms = module_process_intervals_[module_name];
        } else {
            // 否则使用默认处理间隔时间
            interval_ms = default_process_interval_ms_;
        }
    }
    
    // 如果模块没有记录上次处理时间，则初始化为时间点零值
    if (last_process_times_.find(module_name) == last_process_times_.end()) {
        last_process_times_[module_name] = std::chrono::steady_clock::time_point();
    }
    
    // 获取上次处理时间
    auto& last_time = last_process_times_[module_name];
    
    // 计算距离上次处理的时间间隔（毫秒）
    auto time_diff = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - last_time).count();
    
    // 如果距离上次处理时间不足指定间隔，则返回false
    if (time_diff < interval_ms && last_time != std::chrono::steady_clock::time_point()) {
        return false;
    }
    
    // 更新上次处理时间
    last_time = current_time;
    return true;
}

// 设置模块的处理间隔时间
void RobotDataUploadTcpNode::setModuleProcessInterval(const std::string& module_name, int interval_ms) {
    if (interval_ms > 0) {
        module_process_intervals_[module_name] = interval_ms;
    }
}

// 获取模块的处理间隔时间
int RobotDataUploadTcpNode::getModuleProcessInterval(const std::string& module_name) {
    if (module_process_intervals_.find(module_name) != module_process_intervals_.end()) {
        return module_process_intervals_[module_name];
    }
    return default_process_interval_ms_;
}


// 获取小车从启动到当前的运行时间（分钟）
int RobotDataUploadTcpNode::getRunningTimeMinutes() const {
    // 获取当前时间
    auto current_time = std::chrono::steady_clock::now();
    
    // 计算从启动到现在的时间差（以毫秒为单位）
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time_).count();
    
    // 转换为分钟并返回
    return static_cast<int>(duration_ms) / (1000 * 60);
}

// 发送运行时间数据
void RobotDataUploadTcpNode::sendRunningTimeData() {
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 开始发送运行时间数据");
    
    // 检查 client_ 是否已初始化和连接
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "client_ 未初始化或未连接，无法发送运行时间数据");
        return;
    }
    
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] client_ 已初始化，准备发送数据");
    
    // 获取运行时间（分钟）
    int running_time_minutes = getRunningTimeMinutes();
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 获取运行时间: %d 分钟", running_time_minutes);
    
    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 时间戳: %ld", timestamp);
    
    // 创建JSON消息
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "drive";
    j["data"]["time"] = running_time_minutes;
    
    std::string json_data = j.dump();
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 准备发送JSON数据: %s", json_data.c_str());
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] JSON数据长度: %zu 字节", json_data.length());
    
    // 发送数据
    try {
        // RCLCPP_INFO(this->get_logger(), "[DEBUG] 调用 client_->write() 开始发送...");
        client_->write(json_data);
        // RCLCPP_INFO(this->get_logger(), "[DEBUG] ✓ 成功调用 client_->write(), 运行时间: %d 分钟", running_time_minutes);
        // RCLCPP_INFO(this->get_logger(), "[DEBUG] ========== 发送运行时间数据完成 ==========");
    } catch (const std::exception& e) {
        RCLCPP_INFO(this->get_logger(), "[ERROR] 发送数据异常: %s", e.what());
    } catch (...) {
        RCLCPP_INFO(this->get_logger(), "[ERROR] 发送数据时发生未知异常");
    }
}

void RobotDataUploadTcpNode::sendMaxSpeedLimit() {
    // 检查 client_ 是否已初始化和连接
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "client_ 未初始化或未连接，无法发送最大速度限制数据");
        return;
    }

    // 获取最大速度限制
    double max_speed_limit = max_speed_limit_;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    // 创建JSON消息
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "drive";
    j["data"]["DefaultMaxSpeedLimit"] = max_speed_limit;

    // 发送数据
    try {
        client_->write(j.dump());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "发送最大速度限制数据异常: %s", e.what());
    }
}

void RobotDataUploadTcpNode::sendDeviceName() {
    // 检查 client_ 是否已初始化和连接
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "client_ 未初始化或未连接，无法发送设备名称数据");
        return;
    }

    // 检查是否达到处理间隔时间，如果没有达到则跳过处理
    if (!shouldProcess("device_name")) {
        return;
    }

    // 获取设备名称
    std::string device_name = device_name_;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    // 创建JSON消息
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "info";
    j["data"]["vethName"] = device_name;

    // 发送数据
    try {
        client_->write(j.dump());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "发送设备名称数据异常: %s", e.what());
    }
}

// 发送设备型号数据
void RobotDataUploadTcpNode::sendModelName() {
    // 检查 client_ 是否已初始化和连接
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "client_ 未初始化或未连接，无法发送设备型号数据");
        return;
    }

    // 获取设备型号
    std::string model_name = model_name_;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    // 创建JSON消息
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "info";
    j["data"]["modelName"] = model_name;

    // 发送数据
    try {
        client_->write(j.dump());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "发送设备型号数据异常: %s", e.what());
    }
}

// 发送设备版本号 versionNumber
void RobotDataUploadTcpNode::sendVersionNumber() {
    // 检查 client_ 是否已初始化和连接
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "client_ 未初始化或未连接，无法发送设备版本号数据");
        return;
    }

    // 获取设备版本号
    std::string version_number = version_number_;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    // 创建JSON消息
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "info";
    j["data"]["versionNumber"] = version_number;

    // 发送数据
    try {
        client_->write(j.dump());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "发送设备版本号数据异常: %s", e.what());
    }
}

// 发送设备序列号 serialNumber
void RobotDataUploadTcpNode::sendSerialNumber() {
    // 检查 client_ 是否已初始化和连接
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "client_ 未初始化或未连接，无法发送设备序列号数据");
        return;
    }

    // 获取设备序列号
    std::string serial_number = serial_number_;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    // 创建JSON消息
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "info";
    j["data"]["serialNumber"] = serial_number;

    // 发送数据
    try {
        client_->write(j.dump());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "发送设备序列号数据异常: %s", e.what());
    }
}

// 发送设备尺寸 size
void RobotDataUploadTcpNode::sendSize() {
    // 检查 client_ 是否已初始化和连接
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "client_ 未初始化或未连接，无法发送设备尺寸数据");
        return;
    }

    // 获取设备尺寸
    std::string size = size_;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    // 创建JSON消息
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "info";
    j["data"]["size"] = size;

    // 发送数据
    try {
        client_->write(j.dump());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "发送设备尺寸数据异常: %s", e.what());
    }
}

// 发送设备重量 weight
void RobotDataUploadTcpNode::sendWeight() {
    // 检查 client_ 是否已初始化和连接
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "client_ 未初始化或未连接，无法发送设备重量数据");
        return;
    }

    // 获取设备重量
    std::string weight = weight_;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    // 创建JSON消息
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "info";
    j["data"]["weight"] = weight;

    // 发送数据
    try {
        client_->write(j.dump());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "发送设备重量数据异常: %s", e.what());
    }
}

void RobotDataUploadTcpNode::sendAppModelName() {
    // 检查 client_ 是否已初始化
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "client_ 未初始化，无法发送应用模型名称数据");
        return;
    }

    // 获取应用模型名称
    int32_t app_model_name = app_model_name_;

    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
    // 创建JSON消息
    json j;
    j["timestamp"] = timestamp;
    j["type"] = "info";
    j["data"]["APPModelName"] = app_model_name;

    // 发送数据
    try {
        client_->write(j.dump());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "发送应用模型名称数据异常: %s", e.what());
    }
}

std::string RobotDataUploadTcpNode::getUniqueDeviceId() {
    std::string board_id;
    // Try to get board serial
    std::ifstream serial_file("/sys/class/dmi/id/board_serial");
    if (serial_file.is_open()) {
        std::getline(serial_file, board_id);
    } 
    
    if (board_id.empty() || board_id == "Default string") {
         // Fallback to product_uuid if board_serial is missing
         std::ifstream uuid_file("/sys/class/dmi/id/product_uuid");
         if (uuid_file.is_open()) {
             std::getline(uuid_file, board_id);
         }
    }
    
    // If still empty, use a default or machine-id
    // if (board_id.empty()) {
    //     std::ifstream machine_id_file("/etc/machine-id");
    //     if (machine_id_file.is_open()) {
    //         std::getline(machine_id_file, board_id);
    //     }
    // }

    std::vector<std::string> mac_addrs;
    struct ifaddrs *ifaddr, *ifa;
    if (getifaddrs(&ifaddr) != -1) {
        for (ifa = ifaddr; ifa != NULL; ifa = ifa->ifa_next) {
            if (ifa->ifa_addr == NULL) continue;
            // check if it is a packet interface
            if (ifa->ifa_addr->sa_family == AF_PACKET) {
                struct sockaddr_ll *s = (struct sockaddr_ll*)ifa->ifa_addr;
                
                // Exclude loopback by name or type
                std::string ifname(ifa->ifa_name);
                if (ifname == "lo" || s->sll_pkttype == PACKET_LOOPBACK) continue; 
                
                // convert MAC to string
                char mac[18];
                sprintf(mac, "%02x:%02x:%02x:%02x:%02x:%02x",
                    s->sll_addr[0], s->sll_addr[1], s->sll_addr[2],
                    s->sll_addr[3], s->sll_addr[4], s->sll_addr[5]);
                mac_addrs.push_back(std::string(mac));
            }
        }
        freeifaddrs(ifaddr);
    }

    std::sort(mac_addrs.begin(), mac_addrs.end());
    
    std::string combined_info = board_id;
    for (const auto& mac : mac_addrs) {
        combined_info += mac;
    }

    // MD5 using EVP API (OpenSSL 3.0 compatible)
    unsigned char digest[EVP_MAX_MD_SIZE];
    unsigned int md_len;

    EVP_MD_CTX* context = EVP_MD_CTX_new();
    if (context != nullptr) {
        if (EVP_DigestInit_ex(context, EVP_md5(), NULL)) {
            if (EVP_DigestUpdate(context, combined_info.c_str(), combined_info.length())) {
                EVP_DigestFinal_ex(context, digest, &md_len);
            }
        }
        EVP_MD_CTX_free(context);
    }

    std::stringstream ss;
    for(unsigned int i = 0; i < md_len; i++) {
        ss << std::hex << std::setw(2) << std::setfill('0') << (int)digest[i];
    }
    return ss.str();
}

void RobotDataUploadTcpNode::sendUuid() {
    if (!client_ || !client_->isConnected()) {
        return;
    }
    
    static std::string uuid_str = "";
    if (uuid_str.empty()) {
        uuid_str = getUniqueDeviceId();
    }

    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;
    j["timestamp"] = timestamp;
    j["type"] = "info";
    j["data"]["uuid"] = uuid_str;
    // RCLCPP_INFO(this->get_logger(), "Sending UUID: %s", uuid_str.c_str());
    client_->write(j.dump());
}

// 作业完成所需时间
void RobotDataUploadTcpNode::obstacleCountCallback(const std_msgs::msg::Int32::SharedPtr msg) {
    if(!shouldProcess("obstacle_count")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] obstacleCountCallback: TCP client is not initialized");
        return;
    }

    int obstacle_count = msg->data;
    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();

    json j;
    j["timestamp"] = timestamp;
    j["type"] = "drive";
    j["data"]["obstacle_count"] = obstacle_count;

    RCLCPP_INFO(this->get_logger(), "[INFO] obstacleCountCallback obstacle_count: %d ", obstacle_count);
    // 发送数据
    client_->write(j.dump());
}

// 清扫相关数据更新
void RobotDataUploadTcpNode::armCleanUpdateCallback(const obstacle_dect_msgs::msg::ArmCleanUpdate::SharedPtr msg) {
    if(!shouldProcess("arm_clean_update")) {
        return;
    }

    // 检查client_是否有效
    if (!client_ || !client_->isConnected()) {
        RCLCPP_WARN(this->get_logger(), "[WARNING] armCleanUpdateCallback: TCP client is not initialized");
        return;
    }

    int8_t pipe_type = msg->pipe_type;
    task_status_ = msg->task_status;
    std::vector<int8_t> cleaning_status = msg->cleaning_status.data;



    // 获取系统时间用于时间戳
    auto now = std::chrono::system_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count();
    // RCLCPP_INFO(this->get_logger(), "[INFO] 清扫相关数据更新: pipe_type=%d", 
    //              pipe_type);


    json j;
    j["timestamp"] = timestamp;
    j["type"] = "swing";
    j["data"]["pipe_type"] = pipe_type;
    client_->write(j.dump());
    // RCLCPP_INFO(this->get_logger(), "[INFO] IF 内清扫相关数据更新: pipe_type=%d", 
    //             pipe_type);


    json j2;
    j2["timestamp"] = timestamp;
    j2["type"] = "swing";
    j2["data"]["cleaningStatus"] = cleaning_status;
    client_->write(j2.dump());
    // RCLCPP_INFO(this->get_logger(), "[INFO] 任务状态更新: cleaningStatus=%d", 
            //   cleaning_status);


    json j3;
    j3["timestamp"] = timestamp;
    j3["type"] = "swing";
    j3["data"]["taskStatus"] = task_status_;
    client_->write(j3.dump());
    // RCLCPP_INFO(this->get_logger(), "[INFO] 清扫相关数据更新: taskStatus=%d", 
    //          task_status);

}


RobotDataUploadTcpNode::~RobotDataUploadTcpNode() {
    // RCLCPP_INFO(this->get_logger(), "[DEBUG] 开始析构 RobotDataUploadTcpNode");
    // 1. 关闭 TCP 连接
    if (client_) {
        client_->close();
    }

    // 2. 停止 io_context 事件循环
    if (!io_context_.stopped()) {
        io_context_.stop();
    }

    // 3. 等待网络线程结束
    if (network_thread_.joinable()) {
        network_thread_.join();
        RCLCPP_INFO(this->get_logger(), "Network thread joined.");
    }
    RCLCPP_INFO(this->get_logger(), "[DEBUG] RobotDataUploadTcpNode 析构完成");
}
