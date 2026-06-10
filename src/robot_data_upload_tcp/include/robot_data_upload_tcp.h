#ifndef ROBOT_DATA_UPLOAD_TCP_H
#define ROBOT_DATA_UPLOAD_TCP_H

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int16.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
// #include "TcpClient.h"
#include "obstacle_dect_msgs/msg/obstacle_info.hpp"
#include "obstacle_dect_msgs/msg/arm_clean_info.hpp"
#include "obstacle_dect_msgs/msg/arm_clean_update.hpp"
#include "geometry_msgs/msg/pose.hpp"

#include <chrono>
#include <unordered_map>
#include <memory>
#include <boost/asio.hpp>
#include <thread>

class TcpClient;


// 由于 rclcpp::Node 已经继承了 std::enable_shared_from_this<rclcpp::Node>，
// 我们不需要再次继承 std::enable_shared_from_this<RobotDataUploadTcpNode>
class RobotDataUploadTcpNode : public rclcpp::Node {
public:
    RobotDataUploadTcpNode();
    ~RobotDataUploadTcpNode();
    void initialize();

private:

    // topic name
    std::string vision_status_topic_;
    std::string lidar_status_topic_;
    std::string ptz_status_topic_;
    std::string light_status_topic_;
    std::string battery_topic_;
    std::string operation_mode_topic_;
    std::string gear_topic_;
    std::string speed_topic_;
    std::string distance_topic_;
    std::string zoom_topic_;
    std::string oas_topic_;
    std::string angle_topic_;
    std::string clear_mode_topic_;
    std::string fan_switch_topic_;
    std::string size_width_topic_;
    std::string size_height_topic_;
    std::string arm_end_pose_topic_;
    std::string arm_clean_info_topic_;
    std::string obstacle_counter_topic_;
    std::string arm_clean_update_topic_;
    std::string enable_second_joystick_topic_;

    // 
    bool vision_status = false; // 视觉状态
    bool lidar_status = false; // 雷达状态
    bool ptz_status = false; // 云台状态
    bool light_status; // 灯状态
    double battery_value = 0; // 电池电量
    int32_t operation_mode = 0; // 运行模式 0手动 1.左巡线 2. 居中巡线， 3. 右巡线 4. 定点导航
    int32_t gear_value = 1;
    double speed_value = 0.1;
    double distance_value = 0.0;
    float zoom_value = 1.0;
    std::unordered_map<std::string, float> oas;
    float front_dist;
    float left_dist;
    float right_dist;
    float size_width;
    float size_height;
    float arm_end_x;
    float arm_end_y;
    bool enable_second_joystick = false;

    double max_speed_limit_;
    std::string  device_name_;
    std::string model_name_;
    std::string version_number_;
    std::string serial_number_;
    std::string size_;
    std::string weight_;
    int32_t app_model_name_;

    // float front_obs_min_dist_;
    // int obstacle_counter_=0;
    int8_t task_status_=-1;


    
    



    // 默认处理间隔时间（毫秒）
    int default_process_interval_ms_ = 1000;
    
    // 各模块的处理间隔时间（毫秒）
    std::unordered_map<std::string, int> module_process_intervals_;
    
    // 各模块上次处理数据的时间戳
    std::unordered_map<std::string, std::chrono::time_point<std::chrono::steady_clock>> last_process_times_;
    
    // 节点启动时间
    std::chrono::time_point<std::chrono::steady_clock> start_time_;

    std::shared_ptr<TcpClient> client_;
    boost::asio::io_context io_context_;
    std::thread network_thread_;


    // 订阅者
    // top bar
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr vision_status_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ptz_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr light_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr battery_sub_;
    // drive data
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr operation_mode_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr gear_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr speed_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr distance_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr zoom_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::ObstacleInfo>::SharedPtr oas_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_second_joystick_sub_;






    // 定时器，用于定期发送运行时间数据
    rclcpp::TimerBase::SharedPtr running_time_timer_;
    rclcpp::TimerBase::SharedPtr max_speed_limit_timer_;
    rclcpp::TimerBase::SharedPtr device_name_timer_;
    rclcpp::TimerBase::SharedPtr model_name_timer_;
    rclcpp::TimerBase::SharedPtr version_number_timer_;
    rclcpp::TimerBase::SharedPtr serial_number_timer_;
    rclcpp::TimerBase::SharedPtr size_timer_;
    rclcpp::TimerBase::SharedPtr weight_timer_;
    rclcpp::TimerBase::SharedPtr app_model_name_timer_;
    rclcpp::TimerBase::SharedPtr uuid_timer_;


    // 清洁机器人相关
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr clear_mode_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr fan_switch_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr angle_sub_;

    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr size_width_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr size_height_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr arm_end_pose_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::ArmCleanInfo>::SharedPtr arm_clean_info_sub_;
    
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr obstacle_counter_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::ArmCleanUpdate>::SharedPtr arm_clean_update_sub_;



    // 回调函数
    void visionStatusCallback(const sensor_msgs::msg::Image::SharedPtr msg);
    void lidarStatusCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
    void ptzStatusCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void lightStatusCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void batteryDataCallback(const std_msgs::msg::Float32::SharedPtr msg);
    void operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg);
    void gearCallback(const std_msgs::msg::Int32::SharedPtr msg);
    void speedCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void distanceCallback(const std_msgs::msg::Float64::SharedPtr msg);
    void zoomCallback(const std_msgs::msg::Float64::SharedPtr msg);
    void oasCallback(const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg);
    void enableSecondJoystickCallback(const std_msgs::msg::Bool::SharedPtr msg);

    
    void sendRunningTimeData(); // 发送运行时间数据
    
    void sendMaxSpeedLimit(); // 发送最大速度限制
    void sendDeviceName(); // 发送设备名称
    void sendModelName(); // 发送设备型号
    void sendVersionNumber(); // 发送设备版本号
    void sendSerialNumber(); // 发送设备序列号
    void sendSize(); // 发送设备尺寸
    void sendWeight(); // 发送设备重量
    void sendAppModelName(); // 发送应用模型名称
    void sendUuid(); // 发送设备UUID
    

    // 清洁机器人回调函数
    void clearModeCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void fanSwitchCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void angleCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

    void sizeWidthCallback(const std_msgs::msg::Float32::SharedPtr msg);
    void sizeHeightCallback(const std_msgs::msg::Float32::SharedPtr msg);
    void armEndPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg);
    void armCleanInfoCallback(const obstacle_dect_msgs::msg::ArmCleanInfo::SharedPtr msg);

    void obstacleCountCallback(const std_msgs::msg::Int32::SharedPtr msg);
    void armCleanUpdateCallback(const obstacle_dect_msgs::msg::ArmCleanUpdate::SharedPtr msg);

    // 时间间隔检查函数
    /**
     * @brief 获取唯一设备ID
     * @return 设备ID字符串
     */
    std::string getUniqueDeviceId();

    /**
     * @brief 检查是否达到处理间隔时间
     * @param module_name 模块名称，用于区分不同的处理模块
     * @param interval_ms 处理间隔时间（毫秒），如果为0则使用模块配置的间隔时间
     * @return 如果达到处理间隔时间则返回true，否则返回false
     */
    bool shouldProcess(const std::string& module_name, int interval_ms = 100);
    
    /**
     * @brief 设置模块的处理间隔时间
     * @param module_name 模块名称
     * @param interval_ms 处理间隔时间（毫秒）
     */
    void setModuleProcessInterval(const std::string& module_name, int interval_ms);
    
    /**
     * @brief 获取模块的处理间隔时间
     * @param module_name 模块名称
     * @return 处理间隔时间（毫秒），如果模块不存在则返回默认间隔时间
     */
    int getModuleProcessInterval(const std::string& module_name);
    
    /**
     * @brief 获取小车从启动到当前的运行时间
     * @return 运行时间（分钟）
     */
    int getRunningTimeMinutes() const;
    
    // 初始化 TCP 客户端
    void initializeTcpClient(const std::string& host, const std::string& port);
};

#endif // ROBOT_DATA_UPLOAD_TCP_H


