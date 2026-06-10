#include "logic/auto_controller.hpp"
#include <iostream>

namespace logic {

    // =========================================================
    // 🌟 通用算法：计算自适应力矩 (彻底解耦，不区分 M1 还是 M2)
    // =========================================================
    float AdaptiveTorqueLimiter::update(float current_vel, float target_vel) {
        float ideal_torque_limit = min_torque_;

        float abs_target_vel = std::abs(target_vel);
        // ⚠️ 极其关键：通用函数内部不处理 *100 的量纲问题，由外部传入时保证统一！
        float active_real_vel = std::abs(current_vel); 

        // 1. 计算理想力矩
        if (abs_target_vel < vel_deadband_) {
            ideal_torque_limit = min_torque_; 
        } else {
            float performance_ratio = active_real_vel / std::max(abs_target_vel, 0.001f);
            if (performance_ratio > 1.0f) performance_ratio = 1.0f;

            if (performance_ratio < stuck_ratio_threshold_) {
                ideal_torque_limit = min_torque_; // 卡死了，瞬间卸力
            } else {
                float normalized_factor = (performance_ratio - stuck_ratio_threshold_) / (1.0f - stuck_ratio_threshold_);
                ideal_torque_limit = min_torque_ + normalized_factor * (max_torque_ - min_torque_);
            }
        }

        // 2. 平滑限幅输出 (Slew Rate Limiter)
        float final_torque_limit = last_cmd_torque_;

        if (ideal_torque_limit < final_torque_limit) {
            final_torque_limit = ideal_torque_limit; // 瞬间卸力护体
        } else {
            final_torque_limit += recovery_step_;    // 缓慢恢复发力
            if (final_torque_limit > ideal_torque_limit) {
                final_torque_limit = ideal_torque_limit;
            }
        }

        last_cmd_torque_ = final_torque_limit; // 更新记忆
        return final_torque_limit;
    }


    AutoController::AutoController() {
        state_start_time_ = std::chrono::steady_clock::now();
    }

    void AutoController::init(core::SystemContext& sys_ctx) {
        std::cout << "\n=======================================" << std::endl;
        std::cout << "[AutoController] 自动模式已激活, 进入初始化标定..." << std::endl;
        std::cout << "=======================================\n" << std::endl;

        auto task = sys_ctx.getTask();

        // 重置标定参数
        calibration_hit_ = false;
        angle2_up_set_auto_ = 60.0f * M_PI / 180.0f; // 默认最大上抬 60 度

        is_state_first_run_ = true; // 🌟 重点：刚开机切入 IDLE 时，重置为 true
        rotation_counts_ = 0; // 圈数重置
        clean_tasks_.clear(); // 任务列表清空

        task.arm_restore_init = false; // 切入自动模式时默认不等复位完成，直接走
        sys_ctx.updateTask(task);

        // 强制进入待机状态，死等 UI 指令
        current_state_ = MacroState::IDLE;
        last_state_ = MacroState::IDLE;
        state_start_time_ = std::chrono::steady_clock::now();
    }

    float AutoController::get_state_elapsed_seconds() {
        auto now = std::chrono::steady_clock::now();
        return std::chrono::duration_cast<std::chrono::milliseconds>(now - state_start_time_).count() / 1000.0f;
    }

    void AutoController::switch_state_to(MacroState new_state) {
        if (current_state_ != new_state) {
            last_state_ = current_state_;
            current_state_ = new_state;
            state_start_time_ = std::chrono::steady_clock::now();

            is_state_first_run_ = true; // 🌟 重点：每次成功切入新状态，重置为 true

            std::cout << "[状态机跃迁] " 
                    << state_to_string(last_state_) << "  ===>  " 
                    << state_to_string(current_state_) << std::endl;
        }
    }

    std::string AutoController::state_to_string(MacroState state) {
        switch (state) {
            // --- 基础空闲/调度状态 ---
            case MacroState::IDLE:               return "IDLE(纯待机)";
            case MacroState::INIT_CALIBRATING:   return "INIT_CALIBRATING(上下标定)";
            case MacroState::TASK_DISPATCHING:   return "TASK_DISPATCHING(任务调度)";
            
            // --- 核心清扫/转移状态 ---
            case MacroState::ADJUSTING_BRUSH:    return "ADJUSTING_BRUSH(展开调姿态)";
            case MacroState::TRANSITIONING:      return "TRANSITIONING(跨面转移)";
            case MacroState::WALL_TRACKING:      return "WALL_TRACKING(贴壁清扫)";
            case MacroState::RETURNING_HOME:     return "RETURNING_HOME(返航收纳)";
            case MacroState::RESTORING:          return "RESTORING(退刀复位)";
            
            // --- 特殊协同/安全状态 (我们最近新加的) ---
            case MacroState::STUCK_RECOVERING:   return "STUCK_RECOVERING(卡死脱困)";
            case MacroState::PREPARING_U_TURN:   return "PREPARING_U_TURN(收起大臂准备掉头)";
            case MacroState::U_TURNING:          return "U_TURNING(底盘掉头IMU补偿)";
            case MacroState::PAUSED:             return "PAUSED(底盘急停/防扯断冻结)";
            
            // --- 兜底 ---
            default:                             return "UNKNOWN(未知状态)";
        }
    }

    std::vector<AutoController::CleanTask> AutoController::getSortedTasks(const std::vector<int8_t>& data) {
        std::vector<CleanTask> tasks;
        if (data.size() < 4) return tasks; // 防呆保护

        tasks.reserve(2);

        // 第一步：先处理高优先级的面 (下=1, 左=2, 右=3)
        // 原生逻辑：只要不是 9，就加入任务列表
        for (int i = 1; i <= 3; ++i) {
            if (data[i] != 9) {
                tasks.push_back({i, (int)data[i]});
            }
        }

        // 第二步：最后处理最低优先级的面 (上=0)
        if (data[0] != 9) {
            tasks.push_back({0, (int)data[0]});
        }

        return tasks;
    }

    std::vector<int8_t> AutoController::generate_ui_status(TargetFace face, UiArmAction action) {
        // 默认数组模板：[上, 下, 左, 右, 动作]，默认全部熄灭(9)
        std::vector<int8_t> status = {9, 9, 9, 9, static_cast<int8_t>(action)};
        
        // 根据传入的目标面，点亮(置为1)对应的 UI 位置
        switch (face) {
            case TargetFace::FACE_TOP:    status[0] = 1; break;
            case TargetFace::FACE_BOTTOM: status[1] = 1; break;
            case TargetFace::FACE_LEFT:   status[2] = 1; break;
            case TargetFace::FACE_RIGHT:  status[3] = 1; break;
            default: break; // NONE 的情况全为 9
        }
        
        return status;
    }

    void AutoController::process(float dt, core::SystemContext& sys_ctx, core::ArmStateManager& arm_ctx, 
                                damiao::Motor_Control& dm_ctrl, damiao::Motor& m1, damiao::Motor& m2, 
                                acmemach::Motor& acme_m) {
        // (消除 dt 未使用的警告，如果以后要用 dt 计时可以保留)
        (void)dt; 
        auto now = std::chrono::steady_clock::now();

        // 🌟 1. 每帧必须做的事：把电机的真实数据喂给 SafetyMonitor 的时间窗口！
        algorithm::Sample s_m1 = { arm_ctx.getActualJoint(0).pos, arm_ctx.getActualJoint(0).vel, arm_ctx.getActualJoint(0).tau, now };
        algorithm::Sample s_m2 = { arm_ctx.getActualJoint(1).pos, arm_ctx.getActualJoint(1).vel, arm_ctx.getActualJoint(1).tau, now };
        safety_monitor_.push_samples(s_m1, s_m2);

        // 2. 评估状态
        evaluate_next_state(sys_ctx, arm_ctx);

        // 3. 执行动作
        execute_current_state(sys_ctx, arm_ctx, dm_ctrl, m1, m2, acme_m);
    }

    void AutoController::evaluate_next_state(core::SystemContext& sys_ctx, core::ArmStateManager& arm_ctx) {
        auto cmd = sys_ctx.getCommand();
        auto chassis = sys_ctx.getChassis();
        auto task = sys_ctx.getTask();

        // =========================================================
        // 🌟 顶级中断1：掉头信号拦截
        // =========================================================
        if (chassis.car_operation_mode == 5) {
            
            // 1. 如果刚收到信号，强制切入“准备状态”
            if (current_state_ != MacroState::PREPARING_U_TURN && current_state_ != MacroState::U_TURNING) {
                std::cout << "\n>>> [导航指令] 收到掉头指令！正在收起机械臂并对齐车头..." << std::endl;
                switch_state_to(MacroState::PREPARING_U_TURN);
                update_blackboard_states(sys_ctx);
                return; 
            }

            // 2. 在“准备状态”中，检查机械臂是否已经归位
            // 在 evaluate_next_state 中的 PREPARING_U_TURN 检查逻辑：
            if (current_state_ == MacroState::PREPARING_U_TURN) {
                
                float current_m1_yaw = arm_ctx.getActualJoint(0).pos; // M1
                float current_m2_pitch = arm_ctx.getActualJoint(1).pos; // M2

                // std::cout << "the rad of M1 is" << current_m1_yaw << "the rad of M2 is " << current_m2_pitch << std::endl;
                
                // 1. 计算 M1 的目标值
                // 🌟 1. 纯物理位置的就近归位判断
                float target_m1_yaw = 0.0f;
                if (current_m1_yaw >= -M_PI_2 && current_m1_yaw <= M_PI_2) {
                    // 在 [-90°, 90°] 区间，归到 0°
                    target_m1_yaw = 0.0f;
                } else if (current_m1_yaw > M_PI_2) {
                    // 在 (90°, 180°] 区间，归到 +180°
                    target_m1_yaw = M_PI;
                } else {
                    // 在 [-180°, -90°) 区间，归到 -180°
                    target_m1_yaw = -M_PI;
                }
                
                // 2. 检查 M1 是否对齐 (容差设为 0.05 弧度，约 3 度)
                bool m1_ready = std::abs(normalizeAngleDifference(current_m1_yaw - target_m1_yaw)) < 0.05f;
                
                // 3. 检查 M2 是否收到了安全高度 (容差 0.05 弧度)
                float m2_safe_pos = 25.0/180.0*M_PI;
                bool m2_ready = std::abs(current_m2_pitch - m2_safe_pos) < 0.05f;

                // bool car_ready = chassis.is_turning;

                // 🌟 只有大臂收好了，且偏航转正了，才允许底盘掉头！
                // if (m1_ready && m2_ready && car_ready) {
                if (m1_ready && m2_ready) {
                    std::cout << ">>> M1 偏航对齐完毕！M2 大臂已收起！车子已准备好掉头，解锁底盘，开始原地掉头..." << std::endl;
                    task.arm_restore_init = true; // 🌟 重要：告诉 UI 和底盘，机械臂已经复位完成了，可以走了
                    sys_ctx.updateTask(task);
                    switch_state_to(MacroState::U_TURNING); 
                }
                update_blackboard_states(sys_ctx);
                return;
            }
        }

        // =========================================================
        // 🌟 顶级中断 2：底盘避障短暂停拦截 (防扯断保护)
        // =========================================================
        // 触发条件：臂允许车走 (true)，但车却停了 (false)
        // bool car_stopped_abnormally = (!chassis.car_move_status && task.flag_arm_should_move);
        bool car_stopped_abnormally = (!chassis.car_move_status);

        if (car_stopped_abnormally) {
            // 🌟 核心修复：精准缩小冻结范围！
            // 只有当机械臂正在“贴壁清扫”或“换面转移”这种依赖底盘移动的高危状态时，
            // 底盘的突然停车才被视为异常，需要紧急冻结。
            // (像 TASK_DISPATCHING 这种调度状态，车子停着是正常的，绝不应该被冻结)
            if (current_state_ == MacroState::WALL_TRACKING) {
                
                std::cout << "\n>>> [安全] 底盘在清扫/转移过程中意外停车(避障)！机械臂紧急冻结..." << std::endl;
                switch_state_to(MacroState::PAUSED); 
                update_blackboard_states(sys_ctx);
                return;
            }
        } 
        // 解除暂停：车子恢复移动
        else if (current_state_ == MacroState::PAUSED && chassis.car_move_status) {
            std::cout << "\n>>> [安全] 底盘恢复移动，机械臂恢复原工作..." << std::endl;
            switch_state_to(last_state_); // 完美切回刚才在做的事情
            update_blackboard_states(sys_ctx);
            return;
        }

        // 常规业务流转
        switch (current_state_) {
            case MacroState::IDLE:
                // 🌟 一直挂起等待，直到“有指令”且“底盘就绪”同时满足
                if (task.flag_calculate_size && chassis.car_init_state) {
                    std::cout << "\n>>> [UI 指令] 收到 UI 标定(测量)指令，且底盘已就绪！开始执行上抬探测..." << std::endl;
                    
                    // 🌟 重点：真正开始执行了，才消费掉这个信号
                    task.flag_calculate_size = false;
                    task.flag_arm_clean_status = false;
                    sys_ctx.updateTask(task);

                    rotation_counts_ = 0;
                    size_calculated_ = false;
                    switch_state_to(MacroState::INIT_CALIBRATING);
                }
                break;

            case MacroState::INIT_CALIBRATING:
                if (!calibration_hit_) {
                    auto now = std::chrono::steady_clock::now();

                    // 🌟 1. 物理碰壁检测 (未知高度，靠“憋停”判断)
                    // M2(id=2), 力矩阈值 6.0f, 持续卡死 150ms 算碰顶
                    bool is_hit_ceiling = safety_monitor_.check_torque_overload(2, 6.0f, std::chrono::milliseconds(150), now);

                    // 🌟 2. 软件防呆限位 (已知极限，靠位置判断)
                    // M2(id=2), 极限位置 59度, 正向移动, 持续停滞 150ms 算到达极限
                    float max_angle_limit = 59.0f * M_PI / 180.0f;
                    bool is_reach_limit = safety_monitor_.check_position_limit(2, max_angle_limit, true, std::chrono::milliseconds(150), now);

                    // 只要满足任意一个，标定就结束！
                    if (is_hit_ceiling || is_reach_limit) {
                        // 记录此时的真实高度
                        angle2_up_set_auto_ = arm_ctx.getActualJoint(1).pos; 
                        calibration_hit_ = true;              
                        
                        std::cout << "\n🌟 [标定完成] 记录角度: " 
                                << (angle2_up_set_auto_ * 180.0f / M_PI) << " 度" 
                                << " (触发原因: " << (is_hit_ceiling ? "撞击管顶" : "到达极限高度") << ")" << std::endl;
                        
                        state_start_time_ = std::chrono::steady_clock::now(); 
                    }
                }
                else {
                    // 已经碰顶了，先必须等待 1.5 秒的物理退让动作完成
                    if (get_state_elapsed_seconds() < 1.5f) {
                        return; // 还没退完，继续等
                    }

                    // --- 1.5秒退让完成后 ---

                    // 动作 A：只执行一次尺寸计算并更新管径数据
                    if (!size_calculated_) {
                        std::cout << ">>> 标定下压退让完成，开始计算管道尺寸..." << std::endl;

                        auto perception = sys_ctx.getPerception();
                        float L = 0.65536f;
                        float height_offset = 0.12524f + 0.14f;
                        float rad_init = 25.0f * M_PI / 180.0f;
                        float rader_left_zero = perception.rader_dis_left_zero;
                        float rader_right_zero = perception.rader_dis_right_zero;

                        // 计算高度和宽度
                        task.pipeline_height = std::round((L * sin(angle2_up_set_auto_ - rad_init) + height_offset) * 10.0f) / 10.0f;
                        if (rader_left_zero != 0 && rader_right_zero != 0) {
                            float rader_L_rounded = std::round(rader_left_zero * 100.0f) / 100.0f;
                            float rader_R_rounded = std::round(rader_right_zero * 100.0f) / 100.0f;
                            task.pipeline_width = std::round((rader_L_rounded + rader_R_rounded) * 10.0f) / 10.0f;
                            
                            float width_real = rader_left_zero + rader_right_zero;
                            if (width_real <= 0.56f) task.pipe_type = 9;    // 0.56米以下的管道，直接判定为异常，给个特殊类型 9
                            else {
                                if (task.pipeline_width > 0.0f && task.pipeline_width <= 0.70f)      task.pipe_type = 1; 
                                else if (task.pipeline_width > 0.70f && task.pipeline_width <= 1.40f) task.pipe_type = 2; 
                                else if (task.pipeline_width > 1.40f && task.pipeline_width <= 2.10f) task.pipe_type = 3; 
                                else task.pipe_type = 9;    // error
                            }
                        }

                        // 🌟 注意：这里不再设置 arm_init_finish = true
                        sys_ctx.updateTask(task);
                        size_calculated_ = true; // 锁死计算分支，不再重复算

                        std::cout << ">>> 尺寸计算完成: 高度=" << task.pipeline_height 
                                << "m, 宽度=" << task.pipeline_width 
                                << "m. 正在等待 UI 端操作员确认..." << std::endl;
                    }

                    // 动作 B：在计算完成后，死死盯着操作员的两个按键指令
                    if (cmd.ui_confirm_remeasurement) {
                        std::cout << ">>> [UI 指令] 操作员已确认检测结果！初始化正式完成，进入任务调度..." << std::endl;
                        
                        // 🌟 重点修改：只有按下确认后，才将初始化完成标志位置为 true！
                        task.arm_init_finish = true;
                        
                        // 顺手清理掉 UI 指令，防止重复触发
                        cmd.ui_confirm_remeasurement = false;

                        sys_ctx.updateCommand(cmd);
                        sys_ctx.updateTask(task);
                        
                        switch_state_to(MacroState::TASK_DISPATCHING);
                    }
                    else if (task.flag_calculate_size) {
                        std::cout << ">>> [UI 指令] 操作员要求重新测量！正在复位重新上抬..." << std::endl;
                        
                        // 消费掉重新测量信号，并确保完成标志位依然是 false
                        task.flag_calculate_size = false;
                        task.arm_init_finish = false; 
                        sys_ctx.updateTask(task);

                        // 重置标定变量，回到找管顶状态
                        calibration_hit_ = false;
                        size_calculated_ = false;
                        state_start_time_ = std::chrono::steady_clock::now(); 
                    }
                }
                break;

            case MacroState::WALL_TRACKING: {
                // 1. 常规退出：车辆已停止巡线
                if (chassis.car_operation_mode == 0) {
                    std::cout << ">>> [清扫结束] 车辆已停止巡线，准备执行退刀复位..." << std::endl;
                    switch_state_to(MacroState::RESTORING);
                    break;
                }

                auto now = std::chrono::steady_clock::now();
                auto window = std::chrono::milliseconds(150); 
                auto window_stuck = std::chrono::milliseconds(500); 
                bool is_stroke_finished = false;

                float current_m1 = arm_ctx.getActualJoint(0).pos;
                float current_m2 = arm_ctx.getActualJoint(1).pos;

                // =========================================================
                // 🌟 核心融合层：提取 target_pos(终点) 和 threshold_pos(分界线)
                // =========================================================
                int active_joint_id = 1; 
                float expected_target = 0.0f; 
                float expected_threshold = 0.0f;
                bool is_positive_dir = (sweep_dir_ == 1); // 向右扫为正向

                if (target_face_ == TargetFace::FACE_TOP || target_face_ == TargetFace::FACE_BOTTOM) {
                    SweepParams params = get_current_sweep_params(sys_ctx);
                    active_joint_id = 1;
                    expected_target = params.target_pos;         // 往远了撞的终点
                    expected_threshold = params.threshold_pos;   // 真假卡死的分界线
                } else {
                    active_joint_id = 2;
                    float m2_tol = 10.0f * M_PI / 180.0f; // 侧面容差
                    if (sweep_dir_ == 1) { 
                        expected_target = angle2_up_set_auto_ - (10.0f * M_PI / 180.0f);
                        expected_threshold = expected_target - m2_tol; 
                    } else {               
                        expected_target = M2_SWEEP_MIN;
                        expected_threshold = expected_target + m2_tol;
                    }
                }

                // =========================================================
                // 🌟 卡死/越障逻辑：完全贯彻你的“分界线”思想！
                // =========================================================
                bool is_physically_stuck = false;
                
                // 1. 检测是否发生了力矩过载 (卡死)
                float overload_threshold = (active_joint_id == 1) ? (3.0f) : (8.0f);
                float inverse_threshold = (active_joint_id == 1) ? (1.0f * M_PI / 180.0f) : (1.0f * M_PI / 180.0f);

                bool has_torque_overload = safety_monitor_.check_torque_overload(active_joint_id, overload_threshold, window_stuck, now);
                bool has_inverse_motion = safety_monitor_.check_inverse_motion(active_joint_id, is_positive_dir, inverse_threshold, window, now);

                if (has_torque_overload || has_inverse_motion) {
                    float current_pos = (active_joint_id == 1) ? current_m1 : current_m2;
                    bool is_in_wall_zone = false; // 是否已经越过了分界线？

                    // 判断当前位置是否越过了 threshold_pos
                    if (is_positive_dir) {
                        is_in_wall_zone = (current_pos >= expected_threshold);
                    } else {
                        is_in_wall_zone = (current_pos <= expected_threshold);
                    }

                    if (is_in_wall_zone) {
                        // 💡 超过了分界线卡死 -> 这是到顶了！切换方向！
                        std::cout << "   -> [到达管壁] 机械臂已进入边界区域并压实管壁，判定为清扫到头！" << std::endl;
                        is_stroke_finished = true; 
                    } else {
                        // 💡 没到分界线就卡死了 -> 这是半路遇到障碍物了！准备脱困！
                        // 精准的故障诊断 Log！
                        if (has_inverse_motion) {
                            std::cout << "   -> [异常] 发生【反向被动位移】！未到管壁区，机械臂被底盘或异物强推！" << std::endl;
                        } else {
                            std::cout << "   -> [异常] 发生【硬性阻挡卡死】！未到管壁区，力矩持续超载！" << std::endl;
                        }
                        is_physically_stuck = true; 
                    }
                }

                // 执行脱困
                if (is_physically_stuck) {
                    std::cout << "\n>>> [警报] 机械臂在清扫区半路被卡死！启动脱困..." << std::endl;
                    switch_state_to(MacroState::STUCK_RECOVERING);
                    task.flag_arm_clean_status = false;
                    sys_ctx.updateTask(task);
                    break; 
                }

                // =========================================================
                // 🌟 常规软件边界检测 (没卡死，顺利走到了目标点)
                // =========================================================
                if (!is_stroke_finished) { 
                    is_stroke_finished = safety_monitor_.check_position_limit(active_joint_id, expected_threshold, is_positive_dir, window, now);
                }

                // =========================================================
                // 🌟 碰壁后的动作分流
                // =========================================================
                if (is_stroke_finished) {
                    
                    if (enable_circular_mode_) {
                        // -----------------------------------------------------
                        // 🌀 模式 A：【新模式】顺时针换面接力
                        // -----------------------------------------------------
                        std::cout << "\n>>> [循环清扫] 到达墙角边界！自动顺时针切入下一个面..." << std::endl;
                        switch (target_face_) {
                            case TargetFace::FACE_BOTTOM:
                                target_face_ = TargetFace::FACE_LEFT;
                                sweep_dir_ = 1; // 左壁向上扫
                                break;
                            case TargetFace::FACE_LEFT:
                                target_face_ = TargetFace::FACE_TOP;
                                sweep_dir_ = 1; // 顶壁向右扫
                                break;
                            case TargetFace::FACE_TOP:
                                target_face_ = TargetFace::FACE_RIGHT;
                                sweep_dir_ = -1; // 右壁向下扫
                                break;
                            case TargetFace::FACE_RIGHT:
                                rotation_counts_++; // 一整圈扫完了！
                                std::cout << ">>> [循环清扫] 完美绕完一整圈！当前已完成大圈数: " << rotation_counts_ << std::endl;
                                
                                if (rotation_counts_ >= 2) {
                                    switch_state_to(MacroState::TASK_DISPATCHING); // 收工结算
                                } else {
                                    target_face_ = TargetFace::FACE_BOTTOM; // 重置起步
                                    sweep_dir_ = -1; 
                                }
                                break;
                            default: break;
                        }
                        
                        // 只要没切去调度中心，就去转刷头
                        if (current_state_ == MacroState::WALL_TRACKING) {
                            switch_state_to(MacroState::ADJUSTING_BRUSH);
                        }
                    } 
                    else {
                        // -----------------------------------------------------
                        // 🛠️ 模式 B：【旧模式】雨刮器原面反转
                        // -----------------------------------------------------
                        sweep_dir_ *= -1; 
                        std::cout << ">>> [巡线清扫] 刷头到达边界，反转方向！" << std::endl;
                    }
                }
                break;
            }

            // ==========================================================
            // 阶段 4.5：退刀复位 (原代码的 RESTORE_INIT)
            // ==========================================================
            case MacroState::RESTORING: {
                // 🌟 这里完美替换你那一大堆 if-else！
                // 这一行代码会自动根据 target_face_ 生成 {9,1,9,9,6} 或 {1,9,9,9,6}
                task.cleaning_status = generate_ui_status(target_face_, UiArmAction::RESTORING);
                sys_ctx.updateTask(task);

                // 给机械臂 1.5 秒的物理收缩时间（让它有足够的时间离开管壁居中）
                if (get_state_elapsed_seconds() > 1.5f) {
                    std::cout << ">>> [复位完成] 机械臂已居中脱离管壁，回到调度中心(Checking)！" << std::endl;
                    // 🌟 完美对齐：复位完之后，回到 Checking (TASK_DISPATCHING) 判断下一步
                    switch_state_to(MacroState::TASK_DISPATCHING);
                }
                break;
            }

            case MacroState::U_TURNING: {
                // 原代码逻辑：只要不再是 5 (掉头中)
                if (chassis.car_operation_mode != 5) {
                    rotation_counts_++; // 掉头结束，圈数 +1
                    
                    // 如果正好跑完了 2 圈，原代码里更新了 task_status_ = 4，咱们同步更新
                    if (rotation_counts_ == 2) {
                        task.task_status = 4;
                    }

                    task.arm_restore_init = false; // 🌟 重要：掉头结束了，重置这个标志位，准备迎接下一次可能的掉头指令
                    sys_ctx.updateTask(task);
                    
                    std::cout << ">>> [掉头结束] 圈数累加，当前圈数: " << rotation_counts_ << ", 准备回调度中心！" << std::endl;
                    switch_state_to(MacroState::TASK_DISPATCHING);
                }
                break;
            }

            case MacroState::TASK_DISPATCHING: {
                if (get_state_elapsed_seconds() < 0.5f) return;

                // 1. 获取 UI 下发的任务数组
                auto sorted_tasks = getSortedTasks(cmd.ui_clean_area);
                
                // 等待操作员派发任务
                if (sorted_tasks.empty()) {
                    static int wait_log_cnt = 0;
                    if (++wait_log_cnt % 100 == 0) {
                        std::cout << ">>> [调度] 测距完毕，正在等待操作员在 UI 下发清扫指令..." << std::endl;
                    }
                    return; // 跳过本帧，绝不切回 IDLE
                }

                // =========================================================
                // 🌟 模式分流：判断是开启【四周循环】还是【按需清扫】
                // =========================================================
                if (enable_circular_mode_) {
                    // -----------------------------------------------------
                    // 🌀 模式 A：【新模式】强制顺时针扫四周
                    // -----------------------------------------------------
                    if (rotation_counts_ >= 2) {
                        std::cout << ">>> [调度] 管道四周循环已全部完成！收工回待机。" << std::endl;
                        switch_state_to(MacroState::IDLE);
                        break;
                    }

                    if (is_state_first_run_) {
                        std::cout << ">>> [调度] (循环模式激活) 收到 UI 指令！正在开启第 " << rotation_counts_ + 1 << " 圈大循环，从底面起步..." << std::endl;
                        target_face_ = TargetFace::FACE_BOTTOM; 
                        sweep_dir_ = -1; // 🌟 必须设为 -1！底面向左扫，去左下角
                        switch_state_to(MacroState::ADJUSTING_BRUSH);
                    }
                } 
                else {
                    // -----------------------------------------------------
                    // 🛠️ 模式 B：【旧模式】UI 点什么扫什么
                    // -----------------------------------------------------
                    if (rotation_counts_ >= 2) {
                        std::cout << ">>> [调度] 管道往返(双程)已全部完成！收工回待机。" << std::endl;
                        switch_state_to(MacroState::IDLE);
                        break;
                    }

                    if (rotation_counts_ < static_cast<int>(sorted_tasks.size())) {
                        int face_id = sorted_tasks[rotation_counts_].face_id;
                        const TargetFace face_map[] = {TargetFace::FACE_TOP, TargetFace::FACE_BOTTOM, TargetFace::FACE_LEFT, TargetFace::FACE_RIGHT};
                        const char* face_names[] = {"顶面 (TOP)", "底面 (BOTTOM)", "左面 (LEFT)", "右面 (RIGHT)"};

                        if (face_id >= 0 && face_id <= 3) {
                            target_face_ = face_map[face_id];
                            std::cout << ">>> [调度] (按需模式) 获取到任务！正在开启第 " << rotation_counts_ 
                                      << " 圈任务，目标面: " << face_names[face_id] << std::endl;
                            switch_state_to(MacroState::ADJUSTING_BRUSH);
                        } else {
                            switch_state_to(MacroState::IDLE); 
                        }
                    } else {
                        // 任务数组越界 (例如只有1个任务，但现在是第2圈)
                        std::cout << ">>> [调度] 没有分配返程任务，机械臂保持收纳状态，底盘空跑返航！" << std::endl;
                        switch_state_to(MacroState::RETURNING_HOME); 
                    }
                }
                break;
            }

            // ==========================================================
            // 阶段 2.5：调整刷头姿态 (等待中空电机转到位)
            // ==========================================================
            case MacroState::ADJUSTING_BRUSH: {
                // 假设中空电机转动到任何角度最多需要 1.5 秒
                // 大脑在这里安静等待 1.5 秒，让子弹飞一会儿
                if (get_state_elapsed_seconds() > 1.5f) {
                    std::cout << ">>> [姿态预调] 刷头朝向已锁定，主臂开始转移！" << std::endl;
                    switch_state_to(MacroState::TRANSITIONING);
                }
                break;
            }

            // ==========================================================
            // 阶段 3：姿态转移 (手臂向目标面移动并贴靠)
            // ==========================================================
            case MacroState::TRANSITIONING: {
                auto now = std::chrono::steady_clock::now();
                bool is_arrived = false;
                auto window = std::chrono::milliseconds(150); 

                // 🌟 核心封装：一行代码生成给 UI 的直观状态！
                // 告诉 UI：我们正在去 target_face_ 的路上，状态是 WORKING(5)
                task.cleaning_status = generate_ui_status(target_face_, UiArmAction::WORKING);

                switch (target_face_) {
                    case TargetFace::FACE_BOTTOM: 
                        is_arrived = safety_monitor_.check_position_limit(2, 5.0f * M_PI / 180.0f, false, window, now);
                        break;

                    case TargetFace::FACE_LEFT:   
                        is_arrived = safety_monitor_.check_position_limit(1, -0.10f, false, window, now);
                        break;

                    case TargetFace::FACE_RIGHT:  
                        is_arrived = safety_monitor_.check_position_limit(1, 0.10f, true, window, now);
                        break;

                    case TargetFace::FACE_TOP:    
                        // 🌟 修复点：直接在参数里计算，不声明局部变量了！
                        is_arrived = safety_monitor_.check_position_limit(2, angle2_up_set_auto_ - (10.0f * M_PI / 180.0f), true, window, now);
                        break;

                    default:
                        is_arrived = true; 
                        break;
                }

                task.task_status = 2; // 更新主任务状态
                sys_ctx.updateTask(task);

                if (is_arrived) {
                    std::cout << ">>> [姿态转移] 已到达并贴靠目标面，准备开始巡线清扫！" << std::endl;
                    task.flag_arm_clean_status = true;
                    sys_ctx.updateTask(task);

                    switch_state_to(MacroState::WALL_TRACKING);
                }
                break;
            }

            // ==========================================================
            // 🧠 大脑：判断脱困是否结束
            // ==========================================================
            case MacroState::STUCK_RECOVERING:
                // 肌肉层需要 4 秒钟来做完四步动作
                // 只要超过 4 秒，大脑就认为脱困成功，下令反转方向并回去扫地！
                if (get_state_elapsed_seconds() > 4.5f) {
                    std::cout << ">>> [大脑决策] 四步退让已完成！将障碍物视为虚拟墙壁，反转清扫方向并恢复作业！" << std::endl;
                    
                    // // 强行把方向反过来
                    // sweep_dir_ *= -1; 
                    task.flag_arm_clean_status = true;
                    
                    // 恢复 UI 正常工作状态
                    task.cleaning_status = generate_ui_status(target_face_, UiArmAction::WORKING);
                    sys_ctx.updateTask(task);

                    // ===================================================
                    // 🌟 终极杀招：彻底清空过去的停滞脏数据！
                    // ===================================================
                    safety_monitor_.clear_all_buffers();

                    // 切换回贴壁清扫
                    switch_state_to(MacroState::WALL_TRACKING);
                }
                break;

            default:
                break;
        }
        // 🌟 核心引擎点火：大脑思考完毕后，强制呼叫翻译官对齐底层标志位！
        update_blackboard_states(sys_ctx);
    }

    void AutoController::execute_current_state(const core::SystemContext& sys_ctx, // 🌟 新增入参
                                               core::ArmStateManager& arm_ctx, 
                                               damiao::Motor_Control& dm_ctrl, damiao::Motor& m1, damiao::Motor& m2, 
                                               acmemach::Motor& acme_m) {
        // 🌟 补上这一行：从黑板获取最新任务状态
        auto cmd = sys_ctx.getCommand();
        auto task = sys_ctx.getTask();

        // 用于降频打印日志 (每 100 帧即 1 秒打印一次)
        static int log_counter = 0;
        bool print_log = (++log_counter % 100 == 0); 
        
        // 获取当前 M1、M2 的真实位置，用于待机时的安全抱死
        float current_m1 = arm_ctx.getActualJoint(0).pos;
        float current_m2 = arm_ctx.getActualJoint(1).pos;

        // std::cout << "cmd.ui_arm_yaw_speed_set: " << cmd.ui_arm_yaw_speed_set << "cmd.ui_arm_pitch_speed_set " << cmd.ui_arm_pitch_speed_set << std::endl;
        // std::cout << "cmd.ui_arm_tao_m1_set: " << cmd.ui_arm_tao_m1_set << std::endl;
        // std::cout << "cmd.ui_arm_tao_m2_min: " << cmd.ui_arm_tao_m2_min << std::endl;
        // std::cout << "cmd.ui_arm_tao_m2_max: " << cmd.ui_arm_tao_m2_max << std::endl;

        switch (current_state_) {
            case MacroState::IDLE:
                if (print_log) std::cout << "   >>> [执行] 待命抱死中，等待 UI 标定指令..." << std::endl;
                // 待命状态：以极小力矩抱死当前位置，防止掉落
                dm_ctrl.control_pos_force(m1, 0.0,              0.20f*100.0f, 0.030f*10000.0f);
                dm_ctrl.control_pos_force(m2, 25.0/180.0*M_PI,  0.20f*100.0f, 0.050f*10000.0f);
                // 🌟 单次触发指令：只在进 IDLE 的第 1 帧给中空电机发一次指令
                if (is_state_first_run_) {
                    std::cout << "   >>> [单次执行] 刷头复位朝上指令已下发！" << std::endl;
                    acme_m.move_up(); 
                }
                break;

            case MacroState::INIT_CALIBRATING:
                // 🌟 核心标定动作
                if (!calibration_hit_) {
                    if (print_log) std::cout << "   >>> [执行] M2正在缓慢上抬寻找管顶..." << std::endl;
                    
                    // 阶段1动作：M1锁定在正前方0度，M2以 0.3 速度、0.07 力矩向 60 度上抬
                    dm_ctrl.control_pos_force(m1, 0.00f, 0.00f*100.0f, 0.040f*10000.0f);
                    dm_ctrl.control_pos_force(m2, 60.0f/180.0f*M_PI, 0.30f*100.0f, 0.060f*10000.0f);
                } 
                else {
                    if (print_log) std::cout << "   >>> [执行] 已碰顶，向下压回退让中..." << std::endl;
                    
                    // // 阶段2动作：M2 退回到【刚记录的最高点下方 10 度】的地方，留出安全距离
                    // float safe_down_angle = angle2_up_set_auto_ - (15.0f * M_PI / 180.0f);
                    // 经过实际考虑，还是把机械臂俯仰的自由度归位至零位
                    // 阶段2动作：M2 退回到零位
                    float safe_down_angle = 25.0f * M_PI / 180.0f;
                    
                    dm_ctrl.control_pos_force(m1, 0.00f, 0.00f*100.0f, 0.040f*10000.0f);
                    dm_ctrl.control_pos_force(m2, safe_down_angle, 0.30f*100.0f, 0.060f*10000.0f);
                }
                break;

            // ==========================================
            // 其他尚未实现的状态，统一安全处理
            // ==========================================
            case MacroState::TASK_DISPATCHING:
                if (print_log) std::cout << "   >>> [执行] 测距完毕待命抱死中，正在等待操作员在 UI 下发清扫面指令......" << std::endl;
                // 待命状态：以极小力矩抱死当前位置，防止掉落
                dm_ctrl.control_pos_force(m1, current_m1, 0.20f*100.0f, 0.030f*10000.0f);
                dm_ctrl.control_pos_force(m2, current_m2, 0.20f*100.0f, 0.050f*10000.0f);
                break;

            // ==========================================================
            // 阶段 3：姿态转移 (发力让机械臂贴靠墙壁)
            // ==========================================================
            case MacroState::TRANSITIONING: {
                if (is_state_first_run_) {
                    std::cout << "   >>> [执行] 肌肉层接管：机械臂开始向目标面发力转移..." << std::endl;
                }

                // 1. 初始化期望位置为当前位置（不该动的轴就让它死死抱住当前位置）
                float target_m1_pos = current_m1;
                float target_m2_pos = current_m2;

                // 2. 统一发送底层控制指令 (完美复用你原代码里的速度与力矩缩放系数)
                float vel = 0.20f * 100.0f;
                float tau_m1 = 0.025f * 10000.0f;
                float tau_m2 = 0.040f * 10000.0f;

                // 3. 根据大脑下发的目标面，覆盖需要移动的轴的目标位置
                switch (target_face_) {
                    case TargetFace::FACE_BOTTOM:
                        // 原 GO_LEFT_DOWN 逻辑：M2 压到底部 5 度
                        target_m2_pos = 0.0 - 5.0f * M_PI / 180.0f;
                        break;
                    case TargetFace::FACE_LEFT:
                        // 原 GO_RIGHT_DOWN 逻辑：M1 往左侧贴靠 
                        target_m1_pos = -M_PI_2;
                        break;
                    case TargetFace::FACE_RIGHT:
                        // 原 GO_LEFT_DOWN_LEFT 逻辑：M1 往右侧贴靠
                        target_m1_pos = M_PI_2;
                        break;
                    case TargetFace::FACE_TOP:
                        // 原 GO_FLOOR 逻辑：M2 抬到标定高度减去 10 度
                        target_m2_pos = angle2_up_set_auto_ + (10.0f * M_PI / 180.0f);
                        tau_m2 = 0.060f * 10000.0f; // 朝上可能更重，适当加大力矩
                        break;
                    default:
                        break;
                }
                // std::cout << "       目标位置: M1 = " << (target_m1_pos * 180.0f / M_PI) << " 度, M2 = " << (target_m2_pos * 180.0f / M_PI) << " 度" << std::endl;

                dm_ctrl.control_pos_force(m1, target_m1_pos, vel, tau_m1);
                dm_ctrl.control_pos_force(m2, target_m2_pos, vel, tau_m2);
                break;
            }

            // ==========================================================
            // 阶段 4：贴壁清扫 (巡线“雨刮器”模式)
            // ==========================================================
            case MacroState::WALL_TRACKING: {
                if (is_state_first_run_) {
                    std::cout << "   >>> [执行] 贴壁完成，开始【雨刮器】来回清扫动作！" << std::endl;
                    // sweep_dir_ = 1; 
                }

                float target_m1_pos = current_m1;
                float target_m2_pos = current_m2;

                M1_SPEED_SET = cmd.ui_arm_yaw_speed_set;
                M2_SPEED_SET = cmd.ui_arm_pitch_speed_set;

                TAU_M1_SET = cmd.ui_arm_tao_m1_set;
                TAU_M2_MIN = cmd.ui_arm_tao_m2_min;
                TAU_M2_MAX = cmd.ui_arm_tao_m2_max;

                std::cout << "       当前速度设置: M1 = " << M1_SPEED_SET << ", M2 = " << M2_SPEED_SET << std::endl;
                std::cout << "       当前力矩设置: M1 = " << TAU_M1_SET << ", M2 = " << TAU_M2_MIN << " ~ " << TAU_M2_MAX << std::endl;

                float m1_target_vel = M1_SPEED_SET * 100.0f;
                float m2_target_vel = M2_SPEED_SET * 100.0f;

                // 🌟 新增：动态力矩变量，赋予默认基础值
                float tau_m1 = 0.020f * 10000.0f; 
                float tau_m2 = 0.020f * 10000.0f;

                // 根据目标面和扫掠方向，分配精确的位置和独立的力矩！
                switch (target_face_) {
                    case TargetFace::FACE_TOP: {
                        SweepParams params = get_current_sweep_params(sys_ctx);
                        target_m1_pos = params.target_pos; 
                        target_m2_pos = angle2_up_set_auto_ + 15.0f * M_PI / 180.0f;
                        
                        // 🌟 顶面力矩：M2 需要大力矩克服重力向上托举，M1 正常左右扫
                        tau_m1 = 0.030f * 10000.0f; // M1 扫掠驱动力
                        tau_m2 = 0.060f * 10000.0f; // M2 强力抗重力保持
                        break;
                    }
                    case TargetFace::FACE_BOTTOM: {
                        SweepParams params = get_current_sweep_params(sys_ctx);
                        target_m1_pos = params.target_pos;
                        target_m2_pos = 0.0f - 5.0f * M_PI / 180.0f;

                        // 1. 获取底层反馈速度
                        float actual_m1_vel = arm_ctx.getActualJoint(0).vel;

                        m2_adaptive_limiter_.setTorqueLimits(TAU_M2_MIN * 10000.0f, TAU_M2_MAX * 10000.0f);
                        // m2_adaptive_limiter_.setTorqueLimits(0.002 * 10000.0f, 0.010 * 10000.0f);

                        // 🌟 2. 调用 M2 的专属保护器！
                        // (注意：因为你原代码里实际速度乘了 100，所以这里传入时乘 100，保证和 m1_target_vel 量纲一致)
                        float adaptive_tau_m2 = m2_adaptive_limiter_.update(actual_m1_vel * 100.0f, m1_target_vel);
                        
                        // 🌟 底面力矩：M2 顺应重力，只需要极小的力矩压住即可，M1 正常扫
                        // tau_m1 = 0.040f * 10000.0f; // M1 扫掠驱动力
                        tau_m1 = TAU_M1_SET * 10000.0f; // M1 扫掠驱动力
                        tau_m2 = adaptive_tau_m2; // M2 极小力矩柔性压底
                        break;
                    }
                    case TargetFace::FACE_LEFT:
                        target_m1_pos = -M_PI_2;                        
                        target_m2_pos = (sweep_dir_ == 1) ? (angle2_up_set_auto_ + 5.0f * M_PI / 180.0f) : (M2_SWEEP_MIN - 5.0f * M_PI / 180.0f);
                        
                        // 🌟 侧面力矩：M1 保持贴墙，M2 动态上下扫
                        tau_m1 = 0.025f * 10000.0f; // M1 贴墙保持力
                        // M2 往上扫(克服重力)给大力，往下扫(顺应重力)给小力
                        tau_m2 = (sweep_dir_ == 1) ? (0.070f * 10000.0f) : (0.040f * 10000.0f);
                        break;
                        
                    case TargetFace::FACE_RIGHT:
                        target_m1_pos = M_PI_2;                         
                        target_m2_pos = (sweep_dir_ == 1) ? (angle2_up_set_auto_ + 5.0f * M_PI / 180.0f) : (M2_SWEEP_MIN - 5.0f * M_PI / 180.0f);
                        
                        // 🌟 侧面力矩同上
                        tau_m1 = 0.025f * 10000.0f; 
                        tau_m2 = (sweep_dir_ == 1) ? (0.070f * 10000.0f) : (0.040f * 10000.0f);
                        break;
                        
                    default: break;
                }

                // 🌟 将刚才针对性分配好的 tau_m1 和 tau_m2 传给底层的 DM_Motor
                dm_ctrl.control_pos_force(m1, target_m1_pos, m1_target_vel, tau_m1);
                dm_ctrl.control_pos_force(m2, target_m2_pos, m2_target_vel, tau_m2);
                break; 
            }

            // ==========================================================
            // 阶段 2.5：执行刷头姿态调整
            // ==========================================================
            case MacroState::ADJUSTING_BRUSH: {
                // 1. M1 和 M2 必须死死锁在原地，绝对不能乱动！防止碰撞！
                dm_ctrl.control_pos_force(m1, current_m1, 0.20f*100.0f, 0.030f*10000.0f);
                dm_ctrl.control_pos_force(m2, current_m2, 0.20f*100.0f, 0.050f*10000.0f);

                // 2. 🌟 单次触发：根据目标面，打出对应的刷头角度
                if (is_state_first_run_) {
                    std::cout << "   >>> [执行] 开始旋转刷头至目标面对应角度..." << std::endl;
                    
                    switch (target_face_) {
                        case TargetFace::FACE_TOP:
                            acme_m.move_up(); 
                            break;
                        case TargetFace::FACE_BOTTOM:
                            acme_m.move_down(); // 假设有对应的朝下、左、右函数
                            break;
                        case TargetFace::FACE_LEFT:
                            acme_m.move_left(); 
                            break;
                        case TargetFace::FACE_RIGHT:
                            acme_m.move_right(); 
                            break;
                        default:
                            break;
                    }
                }
                break;
            }

            case MacroState::RETURNING_HOME: {
                if (is_state_first_run_) {
                    std::cout << "   >>> [执行] 返航收纳中..." << std::endl;
                    acme_m.move_left();
                }
                // 🌟 保持大臂安全收起 (M2)，保持偏航就近归正 (M1)
                
                // 1. M1 就近归正 (跟准备掉头时的逻辑一模一样)
                float current_m1_yaw = arm_ctx.getActualJoint(0).pos;
                float target_m1_yaw = 0.0f;
                if (current_m1_yaw >= -M_PI_2 && current_m1_yaw <= M_PI_2) {
                    target_m1_yaw = 0.0f;
                } else if (current_m1_yaw > M_PI_2) {
                    target_m1_yaw = M_PI;
                } else {
                    target_m1_yaw = -M_PI;
                }

                // 2. M2 保持安全高度
                // float m2_safe_pos = angle2_up_set_auto_ - (10.0f * M_PI / 180.0f); // 确保大臂不会刮到管壁
                float m2_safe_pos = 25.0f * M_PI / 180.0f; // 确保大臂不会刮到管壁

                // 3. 下发恒定大力矩锁死姿态
                dm_ctrl.control_pos_force(m1, target_m1_yaw, 0.40f*100.0f, 0.030f*10000.0f);
                dm_ctrl.control_pos_force(m2, m2_safe_pos, 0.40f*100.0f, 0.060f*10000.0f);

                break;
            }

            case MacroState::PAUSED: {
                // 🌟 动作：获取当前瞬间的真实位置，然后以 0 速度、一定的保持力矩进行锁死
                float current_m1 = arm_ctx.getActualJoint(0).pos;
                float current_m2 = arm_ctx.getActualJoint(1).pos;

                // 给目标下发当前位置，速度为0，这会让达妙电机产生极强的阻尼感，冻结在原地
                dm_ctrl.control_pos_force(m1, current_m1, 0.0f, 0.03f*10000);
                dm_ctrl.control_pos_force(m2, current_m2, 0.0f, 0.06f*10000);
                break;
            }

            // ==========================================================
            // 阶段 4.5：执行退刀复位动作 (安全脱离管壁)
            // ==========================================================
            case MacroState::RESTORING: {
                if (is_state_first_run_) {
                    std::cout << "   >>> [执行] 停止清扫，机械臂脱离管壁并【就近】居中..." << std::endl;
                    // acme_m.stop_brush(); // 停止刷头旋转
                }

                // =========================================================
                // 🌟 核心修复：物理脱离必须使用“就近象限归位”！
                // =========================================================
                float current_m1_yaw = arm_ctx.getActualJoint(0).pos;
                float safe_m1_pos = 0.0f;

                // 动态判断最近的安全中轴线 (0, M_PI, -M_PI)
                if (current_m1_yaw >= -M_PI_2 && current_m1_yaw <= M_PI_2) {
                    safe_m1_pos = 0.0f;
                } else if (current_m1_yaw > M_PI_2) {
                    safe_m1_pos = M_PI;
                } else {
                    safe_m1_pos = -M_PI;
                }

                // M2 回到标定高度下方一点点 (完全悬空)
                // float safe_m2_pos = angle2_up_set_auto_ - (10.0f * M_PI / 180.0f); 
                float safe_m2_pos = 25.0f * M_PI / 180.0f; 

                // 撤回力矩可以稍微给大一点，保证能迅速抽回
                float retract_vel = 0.30f * 100.0f;
                float retract_tau = 0.040f * 10000.0f;

                dm_ctrl.control_pos_force(m1, safe_m1_pos, retract_vel, retract_tau);
                dm_ctrl.control_pos_force(m2, safe_m2_pos, retract_vel, retract_tau);
                break;
            }

            // ==========================================================
            // 🦾 肌肉：无脑执行四步主动越障脱困
            // ==========================================================
            case MacroState::STUCK_RECOVERING: {
                if (is_state_first_run_) {
                    std::cout << "\n>>> [执行] 启动四步主动脱困越障程序！" << std::endl;
                    stuck_m1_pos_ = current_m1; 
                    stuck_m2_pos_ = current_m2; 
                }

                float elapsed = get_state_elapsed_seconds();
                float target_m1 = stuck_m1_pos_;
                float target_m2 = stuck_m2_pos_;

                // 自动推导 M1/M2 的退让正负号
                float m1_step = (sweep_dir_ == 1) ? -8.0/180.0*M_PI : 8.0/180.0*M_PI; 
                float m2_step = (target_face_ == TargetFace::FACE_BOTTOM) ? 8.0/180.0*M_PI : -8.0/180.0*M_PI;

                // ⏱️ 非阻塞时间轴
                if (elapsed < 1.0f) {
                    // 阶段 1：先退 M1
                    if (is_state_first_run_) std::cout << "   -> 阶段1：M1 反向退让 0.1 弧度" << std::endl;
                    target_m1 = stuck_m1_pos_ + m1_step;
                    target_m2 = stuck_m2_pos_;
                } 
                else if (elapsed < 2.0f) {
                    // 阶段 2：再退 M2
                    if (elapsed >= 1.0f && elapsed < 1.01f) std::cout << "   -> 阶段2：M2 退离管壁 0.1 弧度" << std::endl;
                    target_m1 = stuck_m1_pos_ + m1_step;
                    target_m2 = stuck_m2_pos_ + m2_step;
                } 
                else if (elapsed < 3.0f) {
                    // 阶段 3：M1 越过障碍
                    if (elapsed >= 2.0f && elapsed < 2.01f) std::cout << "   -> 阶段3：M1 悬空越过障碍物！" << std::endl;
                    target_m1 = stuck_m1_pos_ - m1_step; 
                    target_m2 = stuck_m2_pos_ + m2_step;
                } 
                else if (elapsed < 4.0f) {
                    // 阶段 4：M2 复位管壁
                    if (elapsed >= 3.0f && elapsed < 3.01f) std::cout << "   -> 阶段4：M2 重新压靠管壁" << std::endl;
                    target_m1 = stuck_m1_pos_ - m1_step;
                    target_m2 = stuck_m2_pos_; 
                } 
                else {
                    // 🌟 等待大脑切状态的真空期，肌肉死死抱住阶段 4 的终点位置即可！
                    target_m1 = stuck_m1_pos_ - m1_step;
                    target_m2 = stuck_m2_pos_; 
                }

                dm_ctrl.control_pos_force(m1, target_m1, 0.30f*100.0f, 0.020f*10000.0f);
                dm_ctrl.control_pos_force(m2, target_m2, 0.30f*100.0f, 0.040f*10000.0f);
                break;
            }

            case MacroState::PREPARING_U_TURN: {
                if (is_state_first_run_){
                    acme_m.move_left(); 
                }
                // =========================================================
                // 动作 1：收起大臂 (M2 俯仰电机) 到安全高度，避免刮墙
                // =========================================================
                float m2_safe_pos = 25.0/180.0*M_PI; // 你的 rad_init
                dm_ctrl.control_pos_force(m2, m2_safe_pos, 0.5f*100, 0.05f*10000);

                // =========================================================
                // 动作 3：偏航电机 (M1) 旋转对齐车头/车尾
                // =========================================================
                // 🌟 3. M1 动态就近归位
                float current_m1_yaw = arm_ctx.getActualJoint(0).pos; 
                float target_m1_yaw = 0.0f;

                if (current_m1_yaw >= -M_PI_2 && current_m1_yaw <= M_PI_2) {
                    target_m1_yaw = 0.0f;
                } else if (current_m1_yaw > M_PI_2) {
                    target_m1_yaw = M_PI;
                } else {
                    target_m1_yaw = -M_PI;
                }

                // std::cout << "   >>> [执行] 准备掉头：M1 当前角度 = " << (current_m1_yaw * 180.0f / M_PI) 
                //           << " 度, 目标角度 = " << (target_m1_yaw * 180.0f / M_PI) << " 度" << std::endl;
                
                dm_ctrl.control_pos_force(m1, target_m1_yaw, 0.5f*100, 0.03f*10000);
                
                break;
            }
                
            // ==========================================================
            // 阶段 5：U型掉头紧急避险 (陀螺仪增稳抗偏航模式)
            // ==========================================================
            case MacroState::U_TURNING: {
                if (is_state_first_run_) {
                    std::cout << "   >>> [安全中断] 车辆开始掉头，启动【防偏航机械臂姿态锁定】..." << std::endl;
                    // acme_m.stop_brush(); // 防止甩泥
                    // acme_m.move_up();    // 确保刷头朝上不占空间
                }

                auto chassis = sys_ctx.getChassis();
                auto task = sys_ctx.getTask();

                bool car_ready = chassis.is_turning;
                if(car_ready) {
                    static int wait_log_cnt = 0;
                    if (++wait_log_cnt % 2000 == 0) {
                        std::cout << "   >>> [安全中断] 车辆已进入掉头状态，机械臂开始姿态锁定..." << std::endl;
                    }
                } else {
                    static int wait_log_cnt = 0;
                    if (++wait_log_cnt % 20000 == 0) {
                        std::cout << "   >>> [安全中断] 车辆尚未掉头，机械臂保持待命..." << std::endl;
                    }
                    // 还没掉头呢，先别急着锁定，保持待命状态
                    dm_ctrl.control_pos_force(m1, current_m1, 0.20f*100.0f, 0.030f*10000.0f);
                    dm_ctrl.control_pos_force(m2, current_m2, 0.20f*100.0f, 0.050f*10000.0f);
                    break;
                }
            
                // 2. 获取 IMU 数据进行防跳变计算 (这部分保留你严谨的原代码)
                float imu_data_current_ = chassis.imu_data_current; 
                float start_yaw_real = chassis.start_yaw; 

                float start_yaw_calc_ = start_yaw_real * 180.0f / M_PI;
                if(start_yaw_calc_ < 0.0f) start_yaw_calc_ += 360.0f;

                double diff = imu_data_current_  - start_yaw_calc_;
                double rad_2_calc = normalizeAngleDifference(diff);
                const double SAFE_LIMIT = 180.0;
                
                if (std::abs(task.last_safe_val) > 90.0) { 
                    if ((rad_2_calc * task.last_safe_val) < 0) {
                        if (rad_2_calc > 0) rad_2_calc -= 360.0;
                        else rad_2_calc += 360.0;
                    }
                }

                if (std::abs(rad_2_calc) <= SAFE_LIMIT) {
                    task.last_safe_val = rad_2_calc;
                } else {
                    rad_2_calc = (task.last_safe_val >= 0.0) ? SAFE_LIMIT : -SAFE_LIMIT;
                }

                // =========================================================
                // 🌟 3. 使用“快照基准”计算最终目标位置
                // 此时：如果刚切入，rad_2_calc 接近 0，final_m1_target 完美等于物理当前位置，实现0震动过渡！
                // =========================================================
                float final_m1_target = task.init_rad_arm - (rad_2_calc * M_PI / 180.0);
                
                // 强制防呆限位：绝对不允许 M1 越过前后 180 度，防止绞断线缆
                if(final_m1_target >= M_PI) final_m1_target = M_PI;
                else if(final_m1_target <= -M_PI) final_m1_target = -M_PI;

                // 4. 计算 M2 的安全高度并下发
                // float M2_zero_pos = angle2_up_set_auto_ - 10.0/180.0*M_PI;
                float M2_zero_pos = 25.0/180.0*M_PI;

                float desired_velocity1_ = 0.60f * 100.0f;   
                float desired_torque1_ = 0.030f * 10000.0f;
                float desired_velocity2_ = 0.60f * 100.0f;   
                float desired_torque2_ = 0.060f * 10000.0f;

                // std::cout << "   >>>  [掉头中] IMU偏航角 = " << rad_2_calc << " 度, M1目标位置 = " << (final_m1_target * 180.0f / M_PI) << " 度" << std::endl;
            
                dm_ctrl.control_pos_force(m1, final_m1_target, desired_velocity1_, desired_torque1_);
                dm_ctrl.control_pos_force(m2, M2_zero_pos,     desired_velocity2_, desired_torque2_);
                break;
            }

            default:
                if (print_log) std::cout << "   >>> [执行] 未实现的状态，安全原地锁定中..." << std::endl;
                // 只要切到还没写的状态，就让它安全待在原地
                dm_ctrl.control_pos_force(m1, current_m1, 0.20f*100.0f, 0.030f*10000.0f);
                dm_ctrl.control_pos_force(m2, current_m2, 0.20f*100.0f, 0.050f*10000.0f);
                break;
        }
        // ==========================================
        // 🌟 极其重要：在函数的绝对最末尾，消费掉这个标志位！
        // 这样下一帧进来时，is_state_first_run_ 就是 false 了，绝不会重复触发。
        // ==========================================
        if (is_state_first_run_) {
            is_state_first_run_ = false;
        }
    }

    void AutoController::update_blackboard_states(core::SystemContext& sys_ctx) {
        auto task = sys_ctx.getTask();
        auto chassis = sys_ctx.getChassis();
        auto cmd = sys_ctx.getCommand();

        // 1. 同步机械臂的工作大区与底盘一致
        if (current_state_ != MacroState::IDLE) {
            task.arm_clean_area_set = chassis.car_move_area;
        } else {
            task.arm_clean_area_set = 0;
        }

        // // =========================================================
        // // 🌟 2. 宏观状态映射 (底盘通行证与启停控制)
        // // =========================================================
        // switch (current_state_) {
            
        //     // ---------------------------------------------------------
        //     // 🟢 阵营 A：允许底盘行驶 (放行指令)
        //     // ---------------------------------------------------------
        //     // 1. 边走边扫组：正常作业中，机械臂在挥舞或调姿态，车必须一直往前开！
        //     case MacroState::WALL_TRACKING:
        //         // task.flag_arm_should_move = true;
        //         // ⚠️ 极其关键：为了兼容你旧版底盘“看到 false 就刹车”的逻辑，这里必须发 true！
        //         // task.flag_arm_clean_status = true; 
        //         task.flag_arm_clean_status = false; 
        //         break;

        //     // // 2. 空跑狂奔组：扫完了要回家，或者遇到障碍底盘在自己后退调整。
        //     // case MacroState::RETURNING_HOME:
        //     // case MacroState::PAUSED:
        //     //     task.flag_arm_should_move = true;
        //     //     task.flag_arm_clean_status = true; // 同样发 true 骗底盘继续走
        //     //     break;


        //     // // ---------------------------------------------------------
        //     // // 🔴 阵营 B：要求底盘绝对刹车 (禁行指令)
        //     // // ---------------------------------------------------------
        //     // // 3. 原地待命组：大脑正在思考或等操作员点按钮，车子绝对不能瞎跑！
        //     // case MacroState::IDLE:
        //     // case MacroState::TASK_DISPATCHING:
        //     // case MacroState::TRANSITIONING:
        //     // case MacroState::ADJUSTING_BRUSH:
        //     //     task.flag_arm_should_move = false;
        //     //     task.flag_arm_clean_status = false;
        //     //     break;

        //     // // 4. 高危动作组：机械臂正在做极易折断的物理动作，底盘敢动一下就断臂！
        //     // case MacroState::INIT_CALIBRATING:   // 正在顶管顶测高度
        //     // case MacroState::RESTORING:          // 正在退刀抽离管壁
        //     // case MacroState::PREPARING_U_TURN:   // 正在紧急收缩大臂回中线
        //     case MacroState::STUCK_RECOVERING:   // 🌟 正在做四步脱困越障！绝不能走！
        //         task.flag_arm_should_move = false;
        //         task.flag_arm_clean_status = false;
        //         break;

        //     // // 5. 底盘自主接管组：车子在原地转圈掉头，停止常规巡线
        //     // case MacroState::U_TURNING:
        //     //     task.flag_arm_should_move = false; 
        //     //     task.flag_arm_clean_status = false;
        //     //     break;

        //     default:
        //         // 兜底：未知状态，安全第一，立刻刹车！
        //         task.flag_arm_should_move = false;
        //         task.flag_arm_clean_status = false;
        //         break;
        // }

        // =========================================================
        // 3. 微观清扫面映射 
        // =========================================================
        if (current_state_ == MacroState::WALL_TRACKING || current_state_ == MacroState::ADJUSTING_BRUSH) {
            // 🌟 核心：直接使用你之前定义的 target_face_
            switch (target_face_) { 
                case TargetFace::FACE_TOP:
                    task.arm_clean_single_side = 4; 
                    if (task.cleaning_status[0] != 1) task.cleaning_status[0] = 2; 
                    break;
                case TargetFace::FACE_BOTTOM:
                    task.arm_clean_single_side = 2; 
                    if (task.cleaning_status[1] != 1) task.cleaning_status[1] = 2;
                    break;
                case TargetFace::FACE_LEFT:
                    task.arm_clean_single_side = 1; 
                    if (task.cleaning_status[2] != 1) task.cleaning_status[2] = 2;
                    break;
                case TargetFace::FACE_RIGHT:
                    task.arm_clean_single_side = 3; 
                    if (task.cleaning_status[3] != 1) task.cleaning_status[3] = 2;
                    break;
                case TargetFace::NONE:
                    task.arm_clean_single_side = 0; 
                    break;
            }
        } else {
            task.arm_clean_single_side = 0; 
        }

        // =========================================================
        // 5. 滚刷电机启停与方向映射 (直接读取大脑的清扫方向)
        // =========================================================
        if (current_state_ == MacroState::WALL_TRACKING) {
            // std::cout << "   >>> [映射] 贴壁清扫中，根据 sweep_dir_ = " << sweep_dir_ << " 来控制滚刷！" << std::endl;
            // std::cout << "cmd.cmd_fan_roller_brush_motor_control = " << cmd.cmd_fan_roller_brush_motor_control << std::endl;
            if(cmd.cmd_fan_roller_brush_motor_control){
                // 🌟 sweep_dir_ 为 1 (正向) 时滚刷发 1，为 -1 (反向) 时滚刷发 2
                task.roller_brush_cmd = (sweep_dir_ > 0) ? 2 : 1; 
            }
            else{
                // 只要不是在贴壁清扫，滚刷必须立刻断电！
                task.roller_brush_cmd = 0;
            }
        } else {
            // 只要不是在贴壁清扫，滚刷必须立刻断电！
            task.roller_brush_cmd = 0; 
        }

        // // =========================================================
        // // 5. 滚刷电机启停与方向映射 (直接读取大脑的清扫方向)
        // // =========================================================
        // if (current_state_ == MacroState::WALL_TRACKING) {
        //     // 🌟 sweep_dir_ 为 1 (正向) 时滚刷发 1，为 -1 (反向) 时滚刷发 2
        //     task.roller_brush_cmd = (sweep_dir_ > 0) ? 2 : 1; 
        // } else {
        //     // 只要不是在贴壁清扫，滚刷必须立刻断电！
        //     task.roller_brush_cmd = 0; 
        // }

        sys_ctx.updateTask(task);
    }

    AutoController::SweepParams AutoController::get_current_sweep_params(const core::SystemContext& sys_ctx) const {
        auto task = sys_ctx.getTask();
        auto perception = sys_ctx.getPerception();
        auto chassis = sys_ctx.getChassis(); // 🌟 引入底盘数据，获取真实的所处区域！
        SweepParams params = {0.0f, 0.0f};

        bool is_sweeping_left = (sweep_dir_ == -1); // -1 为左(负角度)，1 为右(正角度)

        float M1_SWEEP_LIMIT = 90.0f * M_PI / 180.0f; // 硬件最大物理极限
        float arm_L = 0.70f; // 真实臂长

        // =========================================================
        // 🌟 1. 容差定义
        // =========================================================
        float virtual_wall_tol = 3.0f * M_PI / 180.0f;  
        float physical_wall_tol = 5.0f * M_PI / 180.0f; 
        float overdrive_angle = 5.0f * M_PI / 180.0f;   
        float exceeds_threshold = 5.0f * M_PI / 180.0f;

        // =========================================================
        // 🌟 2. 提前计算当前两侧【真实的物理管壁角度】
        // =========================================================
        float dist_left = std::clamp(perception.rader_dis_left, 0.0f, arm_L);
        float dist_right = std::clamp(perception.rader_dis_right, 0.0f, arm_L);
        
        float actual_left_wall_angle = -std::asin(dist_left / arm_L); 
        float actual_right_wall_angle = std::asin(dist_right / arm_L); 

        // =========================================================
        // 🌟 3. 根据管道类型和面分配 target 和 threshold
        // =========================================================

        // 【小管道】或【中型管道但小车在正中间行驶】(两边都是物理真墙)
        // 假设 chassis.car_move_area 中，0 代表中间，1 代表左边，2 代表右边 (以你的实际枚举为准)
        if (task.pipe_type == 1 || task.pipe_type == 9 || chassis.car_move_area == 0) {
            if (is_sweeping_left) {
                params.threshold_pos = actual_left_wall_angle + physical_wall_tol;
                params.target_pos = -M1_SWEEP_LIMIT;
            } else {
                params.threshold_pos = actual_right_wall_angle - physical_wall_tol;
                params.target_pos = M1_SWEEP_LIMIT;
            }
            return params;
        }

        // 【中/大管道】(非对称偏心清扫)
        float W_half = task.pipeline_width / 2.0f;

        // 🌟 完美融入避障逻辑：动态缩窄通行宽度
        float effective_W_half = W_half;
        float dis_moveover_arm = 0.35f;
        if (perception.flag_local_obstacle_avoidance && perception.dis_odom_x_obstacle >= dis_moveover_arm) {
            effective_W_half = perception.local_througth_width; 
        }

        // =========================================================
        // 🌟 核心修复：直接判断小车的“物理位置”，抛弃“去回程”判断！
        // =========================================================
        if (chassis.car_move_area == 1) { 
            // ================== 【小车在管道左侧】 ==================
            // 左边是物理管壁，右边是虚拟中线
            float dist_to_center = std::clamp(effective_W_half - perception.rader_dis_left, 0.0f, arm_L);
            float actual_center_angle = std::asin(dist_to_center / arm_L); // 中线在车右侧，正角

            actual_center_angle = actual_center_angle + exceeds_threshold; // 🌟 预先加个超出阈值，确保一上来就能触发过渡到扫中线的逻辑，避免死在贴壁模式里出不来！

            if (is_sweeping_left) {
                // 💥 扫向左侧 (物理管壁)
                params.threshold_pos = actual_left_wall_angle + physical_wall_tol; 
                params.target_pos = actual_left_wall_angle - overdrive_angle;      
                if (params.target_pos < -M1_SWEEP_LIMIT) params.target_pos = -M1_SWEEP_LIMIT;
            } else {
                // 💨 扫向右侧 (虚拟中线)
                params.threshold_pos = actual_center_angle - virtual_wall_tol; 
                params.target_pos = actual_center_angle; 
            }
        } 
        else if (chassis.car_move_area == 3) { 
            // ================== 【小车在管道右侧】 ==================
            // 左边是虚拟中线，右边是物理管壁
            float dist_to_center = std::clamp(effective_W_half - perception.rader_dis_right, 0.0f, arm_L);
            float actual_center_angle = -std::asin(dist_to_center / arm_L); // 中线在车左侧，负角

            actual_center_angle = actual_center_angle - exceeds_threshold;

            if (is_sweeping_left) {
                // 💨 扫向左侧 (虚拟中线)
                params.threshold_pos = actual_center_angle + virtual_wall_tol; 
                params.target_pos = actual_center_angle; 
            } else {
                // 💥 扫向右侧 (物理管壁)
                params.threshold_pos = actual_right_wall_angle - physical_wall_tol; 
                params.target_pos = actual_right_wall_angle + overdrive_angle; 
                if (params.target_pos > M1_SWEEP_LIMIT) params.target_pos = M1_SWEEP_LIMIT;
            }
        }
        
        return params;
    }

} // namespace logic