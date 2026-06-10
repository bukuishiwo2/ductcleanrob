#pragma once

#include <memory>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "core/system_context.hpp"
#include "core/arm_state.hpp" // 包含你机械臂内部状态的黑板

// --- 标准 ROS 2 消息 ---
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "nav_msgs/msg/odometry.hpp"

// --- 自定义业务消息 ---
#include "obstacle_dect_msgs/msg/obstacle_info.hpp"
#include "obstacle_dect_msgs/msg/local_obstacles_info.hpp"
#include "obstacle_dect_msgs/msg/turn_info.hpp"
#include "obstacle_dect_msgs/msg/car_clean_info.hpp"
#include "obstacle_dect_msgs/msg/robot_control.hpp"
#include "obstacle_dect_msgs/msg/arm_clean_info.hpp"
#include "obstacle_dect_msgs/msg/arm_clean_update.hpp"

namespace ros2_comm {

    class RosCommunicator {
    private:
        rclcpp::Node* node_;
        std::shared_ptr<core::SystemContext> sys_ctx_;
        std::shared_ptr<core::ArmStateManager> arm_ctx_;

        // ==========================================
        // 🌟 核心防误触：首包接收标志位
        // ==========================================
        bool has_received_hollow_left_ = false;
        bool has_received_hollow_right_ = false;
        bool has_received_rotation_cmd_ = false;
        bool has_received_turn_info_ = false;

        // ==========================================
        // 边沿检测历史状态记录
        // ==========================================
        bool is_hollow_motor_left_cmd_last_ = false;
        bool is_hollow_motor_right_cmd_last_ = false;
        bool cmd_rotation_counts_last_ = false;
        bool is_turning_last_ = false;
        bool car_move_status_last_ = true;
        bool ui_re_measurement_last_ = false;
        bool flag_remeasurement_once_ = false;
        int32_t car_operation_mode_last_ = 0;
        float rtab_odom_x_obs_moment_ = 0.0f; 

        // 🌟 1. 新增：记忆上一次成功发送的滚刷指令 (初始设为-1，确保开机一定会发一次0)
        int8_t last_roller_brush_cmd_ = -1;
        // 🌟 1. 新增：记忆上一次成功发送的管道尺寸 (初始设为负数，保证开机第一次必发)
        float last_pipeline_width_ = -1.0f;
        float last_pipeline_height_ = -1.0f;

        // ==========================================
        // 订阅者声明
        // ==========================================
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr auto_mode_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hollow_motor_left_cmd_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hollow_motor_right_cmd_sub_;
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr arm_yaw_cmd_sub_;
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr arm_pitch_cmd_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr cmd_roller_brush_sub_;
        
        rclcpp::Subscription<obstacle_dect_msgs::msg::ObstacleInfo>::SharedPtr rader_ranging_sub_;
        rclcpp::Subscription<obstacle_dect_msgs::msg::LocalObstaclesInfo>::SharedPtr local_obstacle_avoidance_sub_;
        
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr car_operation_mode_sub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr arm_speed_gear_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rotation_counts_cmd_sub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr cmd_line_patrol_mode_sub_;
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr imu_data_current_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr imu_rpy_radian_sub_;
        rclcpp::Subscription<obstacle_dect_msgs::msg::TurnInfo>::SharedPtr turn_info_sub_;
        rclcpp::Subscription<obstacle_dect_msgs::msg::CarCleanInfo>::SharedPtr car_clean_info_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr rtab_odom_sub_;
        rclcpp::Subscription<obstacle_dect_msgs::msg::RobotControl>::SharedPtr robot_control_ui_sub_;

        // ==========================================
        // 🌟 发布者声明 (已剔除调试话题)
        // ==========================================
        // 100Hz 阵营
        rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
        
        // 50Hz 阵营
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr arm_pose_pub_;
        rclcpp::Publisher<obstacle_dect_msgs::msg::ArmCleanInfo>::SharedPtr arm_clean_info_pub_;
        rclcpp::Publisher<obstacle_dect_msgs::msg::ArmCleanUpdate>::SharedPtr arm_clean_update_pub_;

        // 事件触发阵营
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr size_width_pub_;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr size_height_pub_;
        rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr roller_brush_pub_;

        // 回调函数声明 (私有)
        void autoModeCallback(const std_msgs::msg::Bool::ConstSharedPtr msg);
        void hollow_motor_left_cmd_callback(const std_msgs::msg::Bool::ConstSharedPtr msg);
        void hollow_motor_right_cmd_callback(const std_msgs::msg::Bool::ConstSharedPtr msg);
        void arm_yaw_cmd_callback(const std_msgs::msg::Float32::ConstSharedPtr msg);
        void arm_pitch_cmd_callback(const std_msgs::msg::Float32::ConstSharedPtr msg);
        void rader_ranging_callback(const obstacle_dect_msgs::msg::ObstacleInfo::ConstSharedPtr msg);
        void local_obstacle_avoidance_callback(const obstacle_dect_msgs::msg::LocalObstaclesInfo::ConstSharedPtr msg);
        void car_operation_mode_callback(const std_msgs::msg::Int32::ConstSharedPtr msg);
        void arm_speed_gear_callback(const std_msgs::msg::Int32::ConstSharedPtr msg);
        void rotation_counts_cmd_callback(const std_msgs::msg::Bool::ConstSharedPtr msg);
        void cmd_roller_brush_callback(const std_msgs::msg::Bool::ConstSharedPtr msg);
        void line_patrol_mode_cmd_callback(const std_msgs::msg::Int32::ConstSharedPtr msg);
        void turn_info_callback(const obstacle_dect_msgs::msg::TurnInfo::ConstSharedPtr msg);
        void imu_data_current_callback(const std_msgs::msg::Float64::ConstSharedPtr msg);
        void imu_rpy_data_current_callback(const geometry_msgs::msg::Vector3::ConstSharedPtr msg);
        void car_clean_info_callback(const obstacle_dect_msgs::msg::CarCleanInfo::ConstSharedPtr msg);
        void rtabmap_odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
        void robot_control_ui_callback(const obstacle_dect_msgs::msg::RobotControl::ConstSharedPtr msg);

    public:
        RosCommunicator(rclcpp::Node* node, 
                        std::shared_ptr<core::SystemContext> sys_ctx,
                        std::shared_ptr<core::ArmStateManager> arm_ctx);

        // ==========================================
        // 🌟 精细化的发布接口
        // ==========================================
        void publish_100Hz_states(); // 供主循环 100Hz 调用
        void publish_50Hz_states();  // 供主循环降频调用
        
    };

} // namespace ros2_comm