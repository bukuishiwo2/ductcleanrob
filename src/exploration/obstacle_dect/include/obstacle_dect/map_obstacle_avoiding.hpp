#ifndef MAP_OBSTACLE_AVOIDING_HPP
#define MAP_OBSTACLE_AVOIDING_HPP

#include <cmath>
#include <memory>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64.hpp>
#include "obstacle_dect_msgs/msg/map_obstacle_point.hpp"
#include "obstacle_dect_msgs/msg/obstacle_info.hpp"
#include "obstacle_dect_msgs/msg/local_obstacles_info.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include "obstacle_dect_msgs/msg/arm_clean_info.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

// Structure to store point information for obstacle avoidance / 存储避障点信息的结构体
struct Points{
    float x=0.;                      // X coordinate of obstacle point / 障碍物点的X坐标
    float y=0.;                      // Y coordinate of obstacle point / 障碍物点的Y坐标
    float current_odom_x=0.;         // Current X position from odometry / 来自里程计的当前X位置
    float current_odom_y=0.;         // Current Y position from odometry / 来自里程计的当前Y位置
    float obstacle_width=0.;         // Width of the obstacle / 障碍物宽度
    float local_througth_width=0.;   // Local passage width / 本地通道宽度
    bool local_avoiding = false;     // Flag indicating if local avoiding is active / 表示本地避障是否激活的标志
};

/**
 * @brief Class for map-based obstacle avoidance
 * @details 基于地图的避障类
 */
class MapObstacleAvoiding : public rclcpp::Node
{
public:
    /**
     * @brief Constructor for MapObstacleAvoiding class
     * @details 构造函数，初始化地图避障节点
     * @param node_name Name of the ROS node / ROS节点的名称
     */
    MapObstacleAvoiding(std::string node_name);
    
    /**
     * @brief Destructor for MapObstacleAvoiding class
     * @details 析构函数，清理资源并重置避障信息
     */
    ~MapObstacleAvoiding();
private:

    // Enum for different avoidance phases / 不同避障阶段的枚举
    enum class Phase { NORMAL, AVOIDING, RESUME };

    // Topic names / 话题名称
    std::string map_obstacle_point_topic_;
    std::string map_obstacle_topic_;            // Topic for obstacle detection / 障碍物检测话题
    std::string odom_topic_;                   // Topic for odometry data / 里程计数据话题
    std::string local_sides_distance_topic_;
    std::string obstacle_count_topic_;
    

    // TF buffer and listener / TF缓冲区和监听器
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    // Parameters / 参数
    double robot_whole_length_=0.95;           // Full length of the robot / 机器人全长
    double robot_length_=0.45;                 // Normal length of the robot / 机器人正常长度
    double min_obstacle_distance_=0.8;         // Minimum obstacle distance / 最小障碍物距离

    // Avoidance status variables / 避障状态变量
    Phase avoidance_phase_ = Phase::NORMAL;    // Current avoidance phase / 当前避障阶段
    double odom_x_=0., odom_y_=0.;             // Current odometry position / 当前里程计位置
    float min_dist_=0.;                        // Minimum distance threshold / 最小距离阈值
    int operation_mode_=0;                     // Current operation mode / 当前操作模式
    uint8_t frequency_=0.;                     // Operation frequency / 操作频率
    float left_min_dist_=0., right_min_dist_=0.; // Left and right minimum distances / 左右最小距离
    float R_L_=0.;                             // Robot length for calculation / 用于计算的机器人长度
    int obstacle_count_ = 0;

    // Point storage / 点存储
    Points pts_;

    // ROS subscribers and publishers / ROS订阅者和发布者
    rclcpp::Subscription<obstacle_dect_msgs::msg::MapObstaclePoint>::SharedPtr map_obs_pt_sub_;  // Subscribe to obstacle points / 订阅障碍物点
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr operation_mode_sub_;                  // Subscribe to operation mode / 订阅操作模式
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;                         // Subscribe to odometry / 订阅里程计
    rclcpp::Publisher<obstacle_dect_msgs::msg::LocalObstaclesInfo>::SharedPtr local_obstacles_info_pub_;  // Publish local obstacle info / 发布本地障碍物信息
    rclcpp::Subscription<obstacle_dect_msgs::msg::ObstacleInfo>::SharedPtr obstacle_info_sub_;  // Subscribe to obstacle info / 订阅障碍物信息
    rclcpp::Subscription<obstacle_dect_msgs::msg::ArmCleanInfo>::SharedPtr arm_clean_info_sub_; // Subscribe to arm clean info / 订阅机械臂清洁信息
    rclcpp::TimerBase::SharedPtr local_obstacles_info_pub_timer_;                              // Timer for publishing local obstacles info / 发布本地障碍物信息的定时器
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr obstacle_count_pub_;

    // Callback functions / 回调函数
    
    /**
     * @brief Handle obstacle point messages
     * @details 处理障碍物点消息，根据障碍物信息决定避障行为
     * @param mop_msg Shared pointer to MapObstaclePoint message containing obstacle information / 包含障碍物信息的MapObstaclePoint消息的共享指针
     */
    void obstacle_point_callback(const obstacle_dect_msgs::msg::MapObstaclePoint::SharedPtr mop_msg);
    
    /**
     * @brief Handle odometry messages
     * @details 处理里程计消息，更新机器人的位置信息
     * @param _msg Shared pointer to Odometry message containing position and orientation data / 包含位置和方向数据的里程计消息的共享指针
     */
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr _msg);
    
    /**
     * @brief Handle operation mode messages
     * @details 处理操作模式消息，更新当前操作模式
     * @param operation_mode Shared pointer to Int32 message containing the current operation mode / 包含当前操作模式的Int32消息的共享指针
     */
    void operation_mode_callback(const std_msgs::msg::Int32::SharedPtr operation_mode);
    
    /**
     * @brief Timer callback for publishing local obstacle info on map
     * @details 定时发布本地障碍物信息的回调函数
     */
    void localObstaclesInfoPubCallback();
    
    /**
     * @brief Handle laser obstacle info
     * @details 处理激光传感器的障碍物信息，更新左右两侧最小距离
     * @param msg Shared pointer to ObstacleInfo message containing laser sensor data / 包含激光传感器数据的ObstacleInfo消息的共享指针
     */
    void obstacleInfoCallback(const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg);
    
    /**
     * @brief Set local avoidance info
     * @details 设置局部避障信息，包括障碍物位置、机器人位置、通道宽度等
     * @param x X coordinate of obstacle point / 障碍物点的X坐标
     * @param y Y coordinate of obstacle point / 障碍物点的Y坐标
     * @param odom_x Current X position from odometry / 来自里程计的当前X位置
     * @param odom_y Current Y position from odometry / 来自里程计的当前Y位置
     * @param obstacle_width Width of the obstacle / 障碍物宽度
     * @param local_througth_width Local passage width / 本地通道宽度
     * @param local_avoiding Flag indicating if local avoiding is active / 表示本地避障是否激活的标志
     * @param avoidance_phase Current avoidance phase / 当前避障阶段
     */
    void setLocalAvoidInfo(float x, float y, float odom_x, float odom_y, float obstacle_width,
        float local_througth_width, bool local_avoiding, Phase avoidance_phase);
        
    /**
     * @brief Handle arm clean info
     * @details 处理机械臂清洁信息，根据旋转次数确定机器人长度
     * @param msg Shared pointer to ArmCleanInfo message containing arm cleaning data / 包含机械臂清洁数据的ArmCleanInfo消息的共享指针
     */
    void armCleanInfoCallback(const obstacle_dect_msgs::msg::ArmCleanInfo::SharedPtr msg);

};
#endif