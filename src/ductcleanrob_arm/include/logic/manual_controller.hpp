#pragma once

#include <cmath>

// 核心数据中心
#include "core/system_context.hpp"
#include "core/arm_state.hpp"

// 引入真实的底层硬件头文件
#include "hardware/motor_damiao.hpp"
#include "hardware/motor_acmemach.hpp"

namespace logic {

class ManualController {
private:
    // =======================================================
    // 手动模式专属历史变量
    // =======================================================
    float p_v_position1_ = 0.0f;
    float p_v_position2_ = 0.0f;
    float p_v_velocity1_last_ = 0.0f;
    float p_v_velocity2_last_ = 0.0f;
    
    // 边沿检测变量 (用于中空电机触发)
    bool last_hollow_left_ = false;
    bool last_hollow_right_ = false;

    // 参数配置
    float m1_max_pos_ = M_PI, m1_min_pos_ = -M_PI;
    float m2_max_pos_ = 1.0f, m2_min_pos_ = -0.2f;

    float manual_gear1_speed_ = 0.3f;
    float manual_gear2_speed_ = 0.6f;
    float manual_gear3_speed_ = 1.0f;

    float m1_max_vel_ = 50.0f, m1_max_torque_ = 400.0f;
    float m2_max_vel_ = 50.0f, m2_max_torque_ = 700.0f;

    float error_limit_base_ = 0.05f;
    float error_limit_dynamic_ = 2.0f;

public:
    ManualController() = default;

    // 初始化：安全回零
    void init(core::SystemContext& sys_ctx, 
              core::ArmStateManager& arm_ctx, 
              damiao::Motor_Control& dm_ctrl, 
              damiao::Motor& m1, 
              damiao::Motor& m2);

    // 核心处理函数：计算增量并下发指令
    void process(float dt, 
                 core::SystemContext& sys_ctx, 
                 core::ArmStateManager& arm_ctx, 
                 damiao::Motor_Control& dm_ctrl, 
                 damiao::Motor& m1, 
                 damiao::Motor& m2, 
                 acmemach::Motor& acme_m);
};

} // namespace logic