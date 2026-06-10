#include "motor_driver/can.h"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto canDriver = std::make_shared<robstrideCan::canDriver>("robstride", "robstride_cmd", "can_msgs");
    rclcpp::executors::SingleThreadedExecutor executor;
    
    executor.add_node(canDriver);
    executor.spin();

    int ret = std::system("cansend can0 1200fd7e#0570000007007fff"); // can指令下发 id:126
    ret = std::system("cansend can0 1200fd7f#0570000007007fff"); // can指令下发 id:127
    RCLCPP_INFO(canDriver->get_logger(), "send is %d", ret);
    rclcpp::shutdown();
    return 0;
}

