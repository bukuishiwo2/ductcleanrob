#include "motor_driver/Acmemach.hpp"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    // auto Acmemach_node = std::make_shared<Acmemach_motor>("Acmemach_node", motor_id, "motor_Acmemach", "can_msgs");

    // Acmemach_node->motor_init(motor_id);

    // float position = 90;
    // float vel = 1.0;
    // float torque = 1.0;
    // uint16_t kp =100;
    // uint16_t kd =20;

    // Acmemach_node->motor_control(motor_id, position, vel, torque, kp, kd);
    // Acmemach_node->motor_enable(motor_id);

    // //sleep(10);
    // //Acmemach_node->motor_disable(motor_id);

    // rclcpp::executors::SingleThreadedExecutor executor;
    // executor.add_node(Acmemach_node);
    // executor.spin();

    // rclcpp::shutdown();

    return 0;
}