#ifndef NODE__ODOMETRY_HPP_
#define NODE__ODOMETRY_HPP_

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <fstream>  // 需包含头文件
#include <iomanip>  // 控制输出精度

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include "std_msgs/msg/float64.hpp"

namespace robotis
{
namespace ductcleanrob
{
class Odometry
{
public:
  explicit Odometry(
    std::shared_ptr<rclcpp::Node> & nh,
    const double wheels_separation,
    const double wheels_radius);
  // virtual ~Odometry() {}
  virtual ~Odometry();

private:
  bool calculate_odometry(const rclcpp::Duration & duration);

  void update_imu(const std::shared_ptr<sensor_msgs::msg::Imu const> & imu);
  void update_joint_state(const std::shared_ptr<sensor_msgs::msg::JointState const> & joint_state);

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr joint_state_msg);

  void joint_state_and_imu_callback(
    const std::shared_ptr<sensor_msgs::msg::JointState const> & joint_state_msg,
    const std::shared_ptr<sensor_msgs::msg::Imu const> & imu_msg);

  void publish(const rclcpp::Time & now);

  std::shared_ptr<rclcpp::Node> nh_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wheel_absolute_odom_pub_;

  std::shared_ptr<
    message_filters::Subscriber<sensor_msgs::msg::JointState>> msg_ftr_joint_state_sub_;
  std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Imu>> msg_ftr_imu_sub_;

  typedef message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::JointState,
      sensor_msgs::msg::Imu> SyncPolicyJointStateImu;
  typedef message_filters::Synchronizer<SyncPolicyJointStateImu> SynchronizerJointStateImu;

  std::shared_ptr<SynchronizerJointStateImu> joint_state_imu_sync_;

  double wheels_separation_;
  double wheels_radius_;
  double robot_pose_w_offset_;
  double time_scale_;
  double wheel_absolute_odom_=0.;

  std::string frame_id_of_odometry_;
  std::string child_frame_id_of_odometry_;
  std::string imu_topic_;
  std::string odom_topic_;
  std::string wheel_joint_topic_;
  std::string wheel_absolute_odom_topic_;

  bool use_imu_;
  bool publish_tf_;
  bool last_theta_initialized_;
  bool debug_=false;

  std::array<double, 4> diff_joint_velocity_ = {0.0f, 0.0f, 0.0f, 0.0f};
  double imu_angle_;

  std::array<double, 3> robot_pose_ = {0.0f, 0.0f, 0.0f};
  std::array<double, 3> robot_vel_ = {0.0f, 0.0f, 0.0f};
  
  // std::ofstream csv_file;
  std::ofstream wheel_absoluate_odom_csv_file_;
  std::ofstream odom_csv_file_;
};
}  // namespace ductcleanrob
}  // namespace robotis
#endif  // NODE__ODOMETRY_HPP_
