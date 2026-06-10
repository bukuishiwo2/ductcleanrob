#pragma once

#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <chrono>

// --- 核心数据中心与通信 ---
#include "core/system_context.hpp"
#include "core/arm_state.hpp"
#include "ros2/ros_communicator.hpp"

// --- 底层硬件 (严格使用你定义的头文件) ---
#include "hardware/canbus_manager.hpp" 
#include "hardware/motor_damiao.hpp"
#include "hardware/motor_acmemach.hpp"

// --- 业务大脑 (部门经理) ---
#include "logic/manual_controller.hpp"
#include "logic/auto_controller.hpp"

#define M1_ZERO_POS 0.00f
#define M2_ZERO_POS (25.0f/180.0f*M_PI)

class DuctArmNode : public rclcpp::Node {
private:
    // 1. 数据与通信层
    std::shared_ptr<core::SystemContext> sys_ctx_;
    std::shared_ptr<core::ArmStateManager> arm_ctx_;
    std::shared_ptr<ros2_comm::RosCommunicator> communicator_;

    // 2. 硬件控制层
    std::shared_ptr<CanBusManager> can_manager_;
    std::shared_ptr<damiao::Motor_Control> dm_ctrl_;
    
    std::shared_ptr<damiao::Motor> m1_;
    std::shared_ptr<damiao::Motor> m2_;
    std::shared_ptr<acmemach::Motor> acme_m_;

    // 3. 业务逻辑层
    std::shared_ptr<logic::ManualController> manual_ctrl_;
    std::shared_ptr<logic::AutoController> auto_ctrl_;

    // 4. ROS 调度
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::Time last_update_time_;
    int loop_counter_50hz_ = 0; 

    // 系统状态枚举
    enum class SystemMode {
        UNINITIALIZED,
        MANUAL,
        AUTO,
        U_TURN_OVERRIDE 
    };
    SystemMode current_mode_ = SystemMode::UNINITIALIZED;

    void control_loop();

public:
    DuctArmNode();
    ~DuctArmNode();
};