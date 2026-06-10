#include "logic/manual_controller.hpp"
#include <iostream>

namespace logic {

void ManualController::init(core::SystemContext& sys_ctx, 
                            core::ArmStateManager& arm_ctx, 
                            damiao::Motor_Control& dm_ctrl, 
                            damiao::Motor& m1, 
                            damiao::Motor& m2) 
{
    std::cout << "[ManualController] 切入手动模式，执行安全回零..." << std::endl;
    auto task = sys_ctx.getTask();
    
    // 1. 获取真实位置，判断回零方向
    float current_m1 = arm_ctx.getActualJoint(0).pos; 
    float target_M1 = 0.0f;
    
    if (task.flag_arm_postive) {
        if (current_m1 > M_PI_2) target_M1 = M_PI;
        else if (current_m1 < -M_PI_2) target_M1 = -M_PI;
    } else {
        target_M1 = 0.0f;
    }
    
    // 2. 使用真实的达妙控制类发送指令
    dm_ctrl.control_pos_force(m1, target_M1,         0.3f*100.0f, 0.04f*10000.0f);
    dm_ctrl.control_pos_force(m2, 25.0f/180.0f*M_PI, 0.3f*100.0f, 0.06f*10000.0f);
    
    p_v_position1_ = target_M1;
    p_v_position2_ = 25.0f/180.0f*M_PI;
    
    // 3. 清空宏观业务状态
    task.arm_clean_area_set = 0; 
    task.flag_arm_clean_status = false;
    task.arm_clean_single_side = 0; 
    task.arm_init_finish = false;
    task.task_status = -1;
    task.pipe_type = -1;
    task.roller_brush_cmd = 0; 
    sys_ctx.updateTask(task);
}

void ManualController::process(float dt, 
                               core::SystemContext& sys_ctx, 
                               core::ArmStateManager& arm_ctx, 
                               damiao::Motor_Control& dm_ctrl, 
                               damiao::Motor& m1, 
                               damiao::Motor& m2, 
                               acmemach::Motor& acme_m) 
{
    auto cmd = sys_ctx.getCommand();

    // 1. 根据档位设定速度和中空电机的目标位置
    float p_v_velocity1 = manual_gear2_speed_;
    float p_v_velocity2 = manual_gear2_speed_;
    float hollow_pos = 90.0f;

    if (cmd.arm_speed_gear == 1) {
        p_v_velocity1 = manual_gear1_speed_; p_v_velocity2 = manual_gear1_speed_;
    } else if (cmd.arm_speed_gear == 2) {
        p_v_velocity1 = manual_gear2_speed_; p_v_velocity2 = manual_gear2_speed_;
    } else if (cmd.arm_speed_gear == 3) {
        p_v_velocity1 = manual_gear3_speed_; p_v_velocity2 = manual_gear3_speed_;
        hollow_pos = 180.0f;
    }

    // 2. 计算速度与增量
    float p_v_velocity1_calc = cmd.arm_yaw_cmd_kp * p_v_velocity1;
    float p_v_velocity2_calc = cmd.arm_pitch_cmd_kp * p_v_velocity2;

    if (p_v_velocity1_calc * p_v_velocity1_last_ < 0.0f) p_v_velocity1_calc = 0.0f;
    if (p_v_velocity2_calc * p_v_velocity2_last_ < 0.0f) p_v_velocity2_calc = 0.0f;

    float delta_pos1 = p_v_velocity1_calc * dt;
    float delta_pos2 = p_v_velocity2_calc * dt;
    p_v_position1_ += delta_pos1;
    p_v_position2_ += delta_pos2;

    // 3. Error Limiter (防突变保护)
    float current_actual_pos1 = arm_ctx.getActualJoint(0).pos;
    float current_actual_pos2 = arm_ctx.getActualJoint(1).pos;

    float max_allowed_error1 = error_limit_base_ + (error_limit_dynamic_ * std::abs(delta_pos1));
    float max_allowed_error2 = error_limit_base_ + (error_limit_dynamic_ * std::abs(delta_pos2));
    
    float error1 = p_v_position1_ - current_actual_pos1;
    float error2 = p_v_position2_ - current_actual_pos2;

    if (error1 > max_allowed_error1 && cmd.arm_yaw_cmd_kp != 0.0f) p_v_position1_ = current_actual_pos1 + max_allowed_error1;
    else if (error1 < -max_allowed_error1 && cmd.arm_yaw_cmd_kp != 0.0f) p_v_position1_ = current_actual_pos1 - max_allowed_error1;
    
    if (error2 > max_allowed_error2 && cmd.arm_pitch_cmd_kp != 0.0f) p_v_position2_ = current_actual_pos2 + max_allowed_error2;
    else if (error2 < -max_allowed_error2 && cmd.arm_pitch_cmd_kp != 0.0f) p_v_position2_ = current_actual_pos2 - max_allowed_error2;

    p_v_velocity1_last_ = p_v_velocity1_calc;
    p_v_velocity2_last_ = p_v_velocity2_calc;

    // 4. 物理限位
    if(p_v_position1_ > m1_max_pos_) p_v_position1_ = m1_max_pos_;
    if(p_v_position1_ < m1_min_pos_) p_v_position1_ = m1_min_pos_;
    if(p_v_position2_ < m2_min_pos_) p_v_position2_ = m2_min_pos_;
    if(p_v_position2_ > m2_max_pos_) p_v_position2_ = m2_max_pos_;

    // 5. 下发关节指令
    dm_ctrl.control_pos_force(m1, p_v_position1_, m1_max_vel_, m1_max_torque_);
    dm_ctrl.control_pos_force(m2, p_v_position2_, m2_max_vel_, m2_max_torque_);

    // 6. 中空电机控制 (利用真正的 acmemach API，加入边沿检测)
    if (cmd.is_hollow_motor_left_cmd !=last_hollow_left_) {
        // 参数依次为: pos, vel, tor, kp, kd
        acme_m.motor_control(hollow_pos, 3.0f, 4.0f, 10, 1);
        acme_m.enable();
    }
    if (cmd.is_hollow_motor_right_cmd != last_hollow_right_) {
        acme_m.motor_control(-hollow_pos, 3.0f, 4.0f, 10, 1);
        acme_m.enable();
    }
    
    last_hollow_left_ = cmd.is_hollow_motor_left_cmd;
    last_hollow_right_ = cmd.is_hollow_motor_right_cmd;
}

} // namespace logic