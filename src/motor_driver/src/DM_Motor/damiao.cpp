#include "motor_driver/damiao.h"
#include "motor_driver/Acmemach.hpp"

// damiao::Motor M1(damiao::DM10010L,ID_Joint1, 0x11);
// damiao::Motor M2(damiao::DM10010L,ID_Joint2, 0x12);

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    auto acmemach = std::make_shared<Acmemach_motor>(acme_motor_id);

    auto dm_node = std::make_shared<damiao::Motor_Control>("Damiao", ID_Joint1, ID_Joint2, acmemach);

    // dm_node->motor_init();

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(dm_node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
