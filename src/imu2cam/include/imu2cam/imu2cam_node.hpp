#ifndef IMU2CAM_NODE_HPP_
#define IMU2CAM_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include <Eigen/Dense>
#include <sstream>

class Imu2CamNode : public rclcpp::Node
{
public:
  Imu2CamNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;

  Eigen::Isometry3d T_cam_imu_;   // 外参：imu→camera
  Eigen::Matrix3d R_cam_imu_;
  Eigen::Vector3d t_cam_imu_;
  
  std::vector<double> T_ci_vec_;
  double timeshift_=0.;
  bool debug_=false;
};

#endif  // IMU2CAM_NODE_HPP_