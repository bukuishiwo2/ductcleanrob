#include "motor_driver/M0601C/wheelmotor.h"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    // 1、初始化构造函数
    auto wheel_motor_driver = std::make_shared<Wheel_Motor>(
        "wheel_motor", // node_name
        WHEEL_JOINT1_ID, // wheel_joint1_Id
        WHEEL_JOINT2_ID, // wheel_joint2_Id
        WHEEL_JOINT3_ID, // wheel_joint3_Id
        WHEEL_JOINT4_ID  // wheel_joint4_Id
    );

    // while(rclcpp::ok()){
    //     Speed = 30;
    //     wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT1_ID, Acce, Brake_P, &wheel_motor_driver->getReceiv()); // front
    //     rclcpp::sleep_for(std::chrono::milliseconds(100));
    //     wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT2_ID, Acce, Brake_P, &wheel_motor_driver->getReceiv()); // front
    //     rclcpp::sleep_for(std::chrono::milliseconds(100));

    //     Speed = 0;
    //     wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT1_ID, Acce, Brake_P, &wheel_motor_driver->getReceiv()); // stop
    //     rclcpp::sleep_for(std::chrono::milliseconds(100));
    //     wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT2_ID, Acce, Brake_P, &wheel_motor_driver->getReceiv()); // front
    //     rclcpp::sleep_for(std::chrono::milliseconds(100));
        
    //     Speed = -30;
    //     wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT1_ID, Acce, Brake_P, &wheel_motor_driver->getReceiv()); // rear
    //     rclcpp::sleep_for(std::chrono::milliseconds(100));
    //     wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT2_ID, Acce, Brake_P, &wheel_motor_driver->getReceiv()); // front
    //     rclcpp::sleep_for(std::chrono::milliseconds(100));
    // }
    // 3. 控制轮毂电机驱动
    // wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT1_ID, Acce, Brake_P, &wheel_motor_driver->getReceiv());
    
    // 模拟一段时间的运行 
    // rclcpp::sleep_for(std::chrono::seconds(5));

    // 3. 线程加载结点
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(wheel_motor_driver);
    // 启动事件循环
    executor.spin();

    // 4. 停止轮毂电机驱动
    int Speed=0,Acce=0,Brake_P=0;
    wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT1_ID, Acce, Brake_P);
    wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT2_ID, Acce, Brake_P);
    wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT3_ID, Acce, Brake_P);
    wheel_motor_driver->Control_Motor(Speed, WHEEL_JOINT4_ID, Acce, Brake_P);

    // std::thread spin_thread([&executor]() {
    //     executor.spin();
    // });

    rclcpp::shutdown();
    return 0;
}
