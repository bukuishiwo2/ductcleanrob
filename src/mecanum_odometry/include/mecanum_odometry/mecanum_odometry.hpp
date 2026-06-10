#ifndef MECANUM_DRIVE_CONTROLLER__MECANUM_DRIVE_CONTROLLER_HPP_
#define MECANUM_DRIVE_CONTROLLER__MECANUM_DRIVE_CONTROLLER_HPP_

#include <chrono>
#include <cmath>
#include <memory>
#include <queue>
#include <string>
#include <utility>
#include <vector>
#include "mecanum_odometry/odometry.hpp"
#include <sensor_msgs/msg/joint_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "std_msgs/msg/float64.hpp"
#include <fstream>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <sensor_msgs/msg/imu.hpp>

#define PLANAR_POINT_DIM 3
#define FRONT_LEFT 0  // id:1
#define FRONT_RIGHT 1 // id:2
#define REAR_RIGHT 3  // id:4
#define REAR_LEFT 2   // id:3

using namespace std;

namespace mecanum_drive_controller {

struct BaseOffset {
  double dx{0.0};     // base 相对 center 的平移 x [m]
  double dy{0.0};     // base 相对 center 的平移 y [m]
  double dtheta{0.0}; // base 相对 center 的偏航 [rad]
};

class MecanumDriveController : public rclcpp::Node {
public:
    MecanumDriveController(string node_name);
    Odometry odometry_;
    
private:
    // 私有函数
    void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg);
    void joint_state_and_imu_callback(const sensor_msgs::msg::JointState::ConstSharedPtr& joint_state_msg, 
                                     const sensor_msgs::msg::Imu::ConstSharedPtr& imu_msg);
    void update_imu(const std::shared_ptr<sensor_msgs::msg::Imu const> & imu);
    // 参数/状态
    double wheel_radius_{0.0}, lx_plus_ly_{0.0};
    double wheel_base_{0.0}, track_width_{0.0};
    double imu_angle_{0.0}, angular_velocity_z_{0.0};
    string odom_frame_id_, base_frame_id_;
    bool publish_tf_{false};
    bool debug_{false};
    bool use_imu_{false};
    rclcpp::Time last_stamp_{};
    std::array<double, PLANAR_POINT_DIM> base_frame_offset_ = {0.0, 0.0, 0.0};

    nav_msgs::msg::Odometry odom_msg_;
    std::ofstream wheel_velocity_csv_file_;

    // IMU同步相关成员变量
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::JointState>> msg_ftr_joint_state_sub_;
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Imu>> msg_ftr_imu_sub_;
    typedef message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::JointState,
      sensor_msgs::msg::Imu> SyncPolicyJointStateImu;
    typedef message_filters::Synchronizer<SyncPolicyJointStateImu> SynchronizerJointStateImu;
    std::shared_ptr<SynchronizerJointStateImu> joint_state_imu_sync_;

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr wheel_joint_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr absolute_position_x_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

}; 
} // namespace mecanum_drive_controller
#endif  // MECANUM_DRIVE_CONTROLLER__MECANUM_DRIVE_CONTROLLER_HPP_