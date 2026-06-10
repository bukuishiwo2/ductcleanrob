#ifndef NODE__DIFF_DRIVE_CONTROLLER_HPP_
#define NODE__DIFF_DRIVE_CONTROLLER_HPP_

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "motor_driver/odometry.hpp"

namespace robotis
{
namespace ductcleanrob
{
class DiffDriveController : public rclcpp::Node
{
public:
  explicit DiffDriveController(const float wheel_seperation, const float wheel_radius);
  virtual ~DiffDriveController() {}

private:
  float wheels_separation_ = 0.0f;
  float wheel_radius_ = 0.0f;
  std::shared_ptr<rclcpp::Node> nh_;
  std::unique_ptr<Odometry> odometry_;
};
}  // namespace ductcleanrob
}  // namespace robotis
#endif  // NODE__DIFF_DRIVE_CONTROLLER_HPP_
