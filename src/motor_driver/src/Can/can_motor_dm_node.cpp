#include "motor_driver/can.h"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto canDriver = std::make_shared<robstrideCan::canDriver>("robstride", "joint_dm", "can_msgs");
    rclcpp::executors::SingleThreadedExecutor executor;
    
    executor.add_node(canDriver);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}

