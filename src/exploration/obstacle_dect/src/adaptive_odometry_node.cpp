#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("adaptive_odometry_node");
    RCLCPP_WARN(node->get_logger(),
        "adaptive_odometry_node is a placeholder; no odometry adaptation is applied.");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
