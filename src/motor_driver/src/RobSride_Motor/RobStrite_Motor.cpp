#include "motor_driver/robstride.h"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    //rclcpp::Rate rate(5.0);  // 1Hz = 1秒运行1次

    // 1、初始化构造函数
    auto rob_motor = std::make_shared<RobStrite_Motor>(
        "RobStrite_Motor", // node_name
        JOINT1_CAN_ID, // CAN_Id:126（0x7e） 
        JOINT2_CAN_ID, // CAN_Id:127（0x7f） 
        "robstride_cmd", // pub topic
        "can_msgs");  // sub topic
    
    // 2、使能电机
    rob_motor->Enable_Motor();

    //rob_motor->trajectory_tracking();

    //设置波特率
    //rob_motor->RobStrite_Motor_Set_Bitrate(Bitrate_List[1], JOINT1_CAN_ID);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(rob_motor);
    // 3、启动事件循环
    executor.spin();
    // std::thread spin_thread([&executor]() {
    //     executor.spin();
    // });
    
    // 设置零位置
    // rob_motor->RobStrite_Motor_Set_Zero_control(JOINT1_CAN_ID);
    // rob_motor->RobStrite_Motor_Set_Zero_control(JOINT2_CAN_ID);

    // 4. 停止使能电机
    //rob_motor->Disenable_Motor(1);
    
    // 设置电机 CAN_Id:126（0x7e）
    // rob_motor->Set_CAN_ID(JOINT1_CAN_ID);
    rclcpp::shutdown();

    return 0;
}