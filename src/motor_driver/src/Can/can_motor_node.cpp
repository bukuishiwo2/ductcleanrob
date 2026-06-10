#include "motor_driver/can.h"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto canDriver = std::make_shared<robstrideCan::canDriver>("wheel", "wheel_joint", "can_msgs");
    rclcpp::executors::SingleThreadedExecutor executor;
    
    executor.add_node(canDriver);
    executor.spin();

    int ret = std::system("cansend can0 032#0000000000000000"); // can指令下发 id:1 wheel
    RCLCPP_INFO(canDriver->get_logger(), "send is %d", ret);
    rclcpp::shutdown();
    return 0;
}

