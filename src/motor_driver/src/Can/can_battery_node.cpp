#include "motor_driver/can.h"


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto can_Driver = std::make_shared<robstrideCan::canDriver>("battery_node", "battery_level_can_msg", "can_msgs"); 

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(can_Driver);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}