#include "motor_driver/diff_drive_controller.hpp"

#include <memory>

using robotis::ductcleanrob::DiffDriveController;

DiffDriveController::DiffDriveController(const float wheels_separation, const float wheel_radius)
: Node("diff_drive_controller", rclcpp::NodeOptions().use_intra_process_comms(true)),
  wheels_separation_(wheels_separation),
  wheel_radius_(wheel_radius)
{
  RCLCPP_INFO(this->get_logger(), "Init DiffDriveController");

  nh_ = std::shared_ptr<::rclcpp::Node>(this, [](::rclcpp::Node *) {});
  nh_->declare_parameter<float>("wheels_separation", 0.292f);
  nh_->declare_parameter<float>("wheel_radius", 0.052f);

  nh_->get_parameter_or<float>("wheels_separation", wheels_separation_, 0.292f);
  nh_->get_parameter_or<float>("wheel_radius", wheel_radius_, 0.052f);

  odometry_ = std::make_unique<Odometry>(
    nh_,
    wheels_separation_,
    wheel_radius_);

  RCLCPP_INFO(this->get_logger(), "Run!");
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::executors::SingleThreadedExecutor executor;

  auto diff_drive_controller =
    std::make_shared<robotis::ductcleanrob::DiffDriveController>(
    0.292f, // 轮距
    0.052f// 轮半径
    ); 

  executor.add_node(diff_drive_controller);
  executor.spin();

  rclcpp::shutdown();

  return 0;
}

