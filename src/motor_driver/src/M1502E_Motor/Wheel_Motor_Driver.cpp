#include "motor_driver/M1502E/wheelmotor.h"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    // 1、初始化构造函数
    auto wheel_motor_driver = std::make_shared<Wheel_Motor>(
        "wheel_motor", // node_name
        1, // wheel_joint1 can_id
        2, // wheel_joint2 can_id
        "wheel_joint", // pub topic name
        "can_msgs"     // sub topic name
    ); // CAN_Id:1\2（0x01\0x02）

    // 2. 使能电机
    wheel_motor_driver->Set_Control_Mode(enable_mode);

    // 3. 设置轮毂电机为查询方式
    // wheel_motor_driver->Motor_Set_FeedBack(0x01);

    // 4. 设置轮毂电机驱动模式
    wheel_motor_driver->Set_Control_Mode(speed_mode);

    // 5. 线程加载结点
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(wheel_motor_driver);
    // 启动事件循环
    executor.spin();
    // std::thread spin_thread([&executor]() {
    //     executor.spin();
    // });

    wheel_motor_driver->Set_Control_Mode(disenable_mode);

    rclcpp::shutdown();
    return 0;
}
