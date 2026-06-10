#include "driving_control/driving_action_module.hpp"
#include <algorithm>
#include <cmath>
#include <chrono>
#include <rclcpp/rclcpp.hpp>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace driving_control {

DrivingInitResult DrivingActionModule::DrivingInit(const ObstacleInfo& obstacle_info) {
    DrivingInitResult r;
    r.result = false;

    // 检查是否有有效的障碍物数据
    if (obstacle_info.left_obs_min_dist < 0.1f && obstacle_info.right_obs_min_dist < 0.1f) {
        return r;  // 数据无效，继续等待
    }

    // 计算左右两侧的平均角度
    float middle_angle = (obstacle_info.left_angle_k + obstacle_info.right_angle_k) / 2;

    // 调整角度，使车身方向与管道平行
    if (std::fabs(middle_angle) > params_.angle_threshold) {
        double remaining = middle_angle - (middle_angle > 0 ? params_.angle_threshold : -params_.angle_threshold);
        double speed = std::clamp(std::fabs(remaining), 0.06, params_.angular_gain * params_.angle_vel_scale);
        r.cmd.angular.z = (remaining > 0) ? -speed : speed;
    } else {
        // 角度调整完成，车身已与管道方向一致
        r.result = true;
    }
    
    return r;
}

/*
Driving() 巡线的核心逻辑
    描述：车辆在管道中自动巡线行驶，包括横向调整、障碍物检测和前进控制
    
    入参：
        obstacle_info: 障碍物信息（左右前方距离、角度等）
        arm_clean_info: 机械臂清洁信息（清洁状态、旋转次数等）
        pause: 暂停标志
        auto_mode: 自动模式标志
        operation_mode: 运行模式（1=靠左行驶, 2=居中行驶, 3=靠右行驶）
        
    返回：
        DrivingResult {
            car_move_status: true=纯前进, false=有横移或角度调整
            cmd: 速度指令（linear.x前后, linear.y左右, angular.z旋转）
            reciver_turn: true=需要调头, false=继续巡线
        }
    
    逻辑流程：
        DrivingResult r;
        r.car_move_status = false;
        r.reciver_turn = false;
        r.cmd 初始化为 0
        
        // 1. 自动模式下，暂停条件检查
        if (auto_mode && pause):
            // 接收到暂停指令，车辆停止
            return r;
        
        // 2. 自动模式下，机械臂运行状态检查
        if (auto_mode && !arm_clean_info.arm_running_state):
            // 机械臂未就位，车辆停止等待
            return r;
        
        // 3. 车身角度对齐（与管道保持平行）
        if (!align_flag_):
            AlignWithPipelineResult ar = AlignWithPipeline(obstacle_info);
            if (!ar.result):
                // 角度偏差超过阈值，需要调整
                r.cmd.angular.z = ar.cmd.angular.z;
                r.car_move_status = false;
                return r;
            else:
                align_flag_ = true;
        
        // 4. 前进前横移预定位（根据运行模式调整到目标位置）
        if (!lateral_flag_):
            LateralMoveResult lr = LateralMove(obstacle_info, operation_mode);
            if (!lr.result):
                r.cmd.linear.y = lr.cmd.linear.y;
                r.car_move_status = false;
                return r;
            else:
                lateral_flag_ = true;
        
        // 5. 局部避障处理
        if (obstacle_info.local_avoiding):
            // 检测到局部障碍物，正在避障
            if (obstacle_info.local_througth_width < params_.local_througth_stop_width):
                // 可通过宽度不足，无法避障，需要调头
                r.reciver_turn = true;
                align_flag_ = false;
                lateral_flag_ = false;
                return r;
            // 巡线侧出现障碍（来自 MapObstacleAvoiding 的 base 坐标系 y）：
            //   左巡线(mode==1) + local_obstacle_y > 0（障碍在左侧）→ 调头
            //   右巡线(mode==3) + local_obstacle_y < 0（障碍在右侧）→ 调头
            if (operation_mode == 1 && obstacle_info.local_obstacle_y > 0) or
               (operation_mode == 3 && obstacle_info.local_obstacle_y < 0):
                r.reciver_turn = true;
                align_flag_ = false;
                lateral_flag_ = false;
                return r;
            // 可通过宽度足够，使用避障方向横移
            // 障碍物在左侧（local_obstacle_y > 0），向右移动(3)；障碍物在右侧（local_obstacle_y < 0），向左移动(1)
            int avoid_direction = (obstacle_info.local_obstacle_y > 0) ? 3 : 1;
            RCLCPP_INFO(rclcpp::get_logger("DrivingActionModule"), 
                "[避障方向判断] local_obstacle_y: %.6f, avoid_direction: %d, left_dist: %.3f, right_dist: %.3f",
                obstacle_info.local_obstacle_y, avoid_direction, 
                obstacle_info.left_obs_min_dist, obstacle_info.right_obs_min_dist);
            LateralMoveResult lr = LateralMove(obstacle_info, avoid_direction);
            if (!lr.result):
                r.cmd.linear.y = lr.cmd.linear.y;
                r.car_move_status = false;
                return r;
        
        // 6. 前方障碍物检查
        if (obstacle_info.front_stop_min_dist < params_.front_stop_distance):
            // 前方距离不足，需要调头
            r.reciver_turn = true;
            align_flag_ = false;
            lateral_flag_ = false;
            return r;
        
        // 7. 正常前进（根据运行模式保持恒定距离）
        r.cmd.linear.x = params_.forward_speed;  // 正常速度前进
        
        // 调用横向移动方法计算linear.y，保持与管壁的恒定距离
        LateralMoveResult lr_forward = LateralMove(obstacle_info, operation_mode);
        r.cmd.linear.y = lr_forward.cmd.linear.y;  // 使用计算出的横向速度
        
        // 角度检查与微调
        float middle_angle = (obstacle_info.left_angle_k + obstacle_info.right_angle_k) / 2.0;
        
        // 检查角度偏差是否过大，如果超过阈值则需要重新对齐
        if (abs(middle_angle) > params_.angle_threshold):
            // 角度偏差过大，重置对齐标志，下次循环会重新对齐
            align_flag_ = false;
            lateral_flag_ = false;
        
        // 角度微调（小幅修正）
        float middle_angle_rad = middle_angle * M_PI / 180.0;
        r.cmd.angular.z = -middle_angle_rad * 0.2;  // 0.2 是修正系数
        
        r.car_move_status = true;  // 纯前进状态
        return r;
*/
// 行驶方法实现
DrivingResult DrivingActionModule::Driving(const ObstacleInfo& obstacle_info,
                                           const ArmCleanInfo& arm_clean_info,
                                           const bool pause,
                                           const bool auto_mode,
                                           const int operation_mode,
                                           const bool go_back) {
    DrivingResult r;
    r.car_move_status = false;
    r.reciver_turn = false;
    r.cmd.linear.x = 0.0;
    r.cmd.linear.y = 0.0;
    r.cmd.angular.z = 0.0;
    
    // 1. 自动模式下，暂停条件检查
    if (auto_mode && pause) {
        // 接收到暂停指令，车辆停止
        return r;
    }
    
    // 2. 自动模式下，机械臂运行状态检查
    if (auto_mode && !arm_clean_info.arm_running_state && !go_back) {
        // 机械臂未就位，车辆停止等待
        return r;
    }
    
    // 3. 车身角度对齐（与管道保持平行）
    if (!align_flag_) {
        
        AlignWithPipelineResult ar = AlignWithPipeline(obstacle_info, operation_mode);
        if (!ar.result) {
            // 角度偏差超过阈值，需要调整
            RCLCPP_INFO(rclcpp::get_logger("DrivingActionModule"), "[车身角度对齐] 角度偏差超过阈值，需要调整: %f", ar.cmd.angular.z);
            r.cmd.angular.z = ar.cmd.angular.z;
            r.car_move_status = false;
            return r;
        } else {
            align_flag_ = true;
        }
    }
    
    // 4. 前进前横移预定位（根据运行模式调整到目标位置）
    if (!lateral_flag_) {
        LateralMoveResult lr = LateralMove(obstacle_info, operation_mode);
        if (!lr.result) {
            r.cmd.linear.y = lr.cmd.linear.y;
            r.car_move_status = false;
            return r;
        } else {
            lateral_flag_ = true;
        }
    }
    
    // 5. 局部避障处理
    if (obstacle_info.local_avoiding) {
        // 5.1 可通过宽度不足，无法通过，需要调头
        if (obstacle_info.local_througth_width < params_.local_througth_stop_width) {
            r.reciver_turn = true;
            align_flag_ = false;
            lateral_flag_ = false;
            local_avoid_direction_ = 0;
            return r;
        }

        // 5.2 巡线侧出现 MapObstacleAvoiding 来源的障碍物：
        //   左巡线(operation_mode==1) + local_obstacle_y > 0（障碍位于车体左侧）→ 调头
        //   右巡线(operation_mode==3) + local_obstacle_y < 0（障碍位于车体右侧）→ 调头
        // 当贴墙侧本身就被挡，绕行需要离开巡线侧，与巡线策略冲突，故直接调头。
        if ((operation_mode == 1 && obstacle_info.local_obstacle_y > 0.0f) ||
            (operation_mode == 3 && obstacle_info.local_obstacle_y < 0.0f)) {
            RCLCPP_WARN(rclcpp::get_logger("DrivingActionModule"),
                "[调头触发] 巡线侧出现障碍物 → 调头: mode=%d, local_obstacle_y=%.3f, "
                "obstacle_width=%.3f, local_througth_width=%.3f",
                operation_mode, obstacle_info.local_obstacle_y,
                obstacle_info.obstacle_width, obstacle_info.local_througth_width);
            r.reciver_turn = true;
            align_flag_ = false;
            lateral_flag_ = false;
            local_avoid_direction_ = 0;
            return r;
        }

        // 进入避障时根据巡线模式锁定靠墙方向（只锁定一次，防止抖动）
        //   mode 1（靠左）→ 向左靠墙（+1），检测 left_obs_min_dist
        //   mode 3（靠右）→ 向右靠墙（-1），检测 right_obs_min_dist
        //   mode 2（居中）→ 根据障碍物偏向决定靠哪侧
        if (local_avoid_direction_ == 0) {
            if (operation_mode == 1) {
                local_avoid_direction_ = 1;
            } else if (operation_mode == 3) {
                local_avoid_direction_ = -1;
            } else {
                local_avoid_direction_ = (obstacle_info.local_obstacle_y > 0) ? -1 : 1;
            }
            RCLCPP_INFO(rclcpp::get_logger("DrivingActionModule"),
                "[局部避障] 锁定靠墙方向: %s (operation_mode: %d, local_obstacle_y: %.3f), "
                "left: %.3f, right: %.3f, through_width: %.3f, target_wall_dist: %.3f",
                (local_avoid_direction_ == 1) ? "左墙" : "右墙",
                operation_mode, obstacle_info.local_obstacle_y,
                obstacle_info.left_obs_min_dist, obstacle_info.right_obs_min_dist,
                obstacle_info.local_througth_width,
                params_.local_avoid_wall_dist);
        }

        // 当前靠墙侧距离
        float cur_wall_dist = (local_avoid_direction_ == 1)
                              ? obstacle_info.left_obs_min_dist
                              : obstacle_info.right_obs_min_dist;
        float target = static_cast<float>(params_.local_avoid_wall_dist);
        float tol    = static_cast<float>(params_.lateral_tolerance);

        // 阶段一：横移靠墙，直到距管壁达到目标距离
        if (cur_wall_dist > target + tol) {
            RCLCPP_INFO(rclcpp::get_logger("DrivingActionModule"),
                "[局部避障-靠墙] cur_wall: %.3f > target: %.3f, 横移中...", cur_wall_dist, target);
            r.cmd.linear.y = local_avoid_direction_ * static_cast<float>(params_.lateral_speed);
            r.car_move_status = false;
            return r;
        }

        // 阶段二：已靠墙，向前通过障碍物，同时微调保持靠墙距离
        r.cmd.linear.x = static_cast<float>(params_.forward_speed);
        float wall_diff = cur_wall_dist - target;
        if (wall_diff > tol) {
            r.cmd.linear.y = local_avoid_direction_ * static_cast<float>(params_.lateral_speed);
        } else if (wall_diff < -tol) {
            r.cmd.linear.y = -local_avoid_direction_ * static_cast<float>(params_.lateral_speed);
        }
        r.car_move_status = (r.cmd.linear.y == 0.0);

        RCLCPP_INFO(rclcpp::get_logger("DrivingActionModule"),
            "[局部避障-前进] cur_wall: %.3f, linear.x: %.3f, linear.y: %.3f",
            cur_wall_dist, r.cmd.linear.x, r.cmd.linear.y);
        return r;
    }
    // 避障结束，解锁方向，下次重新判断
    local_avoid_direction_ = 0;
    
    // 6. 前方障碍物检查
    if (obstacle_info.front_stop_min_dist < params_.front_stop_distance) {
        // 前方距离不足，需要调头
        r.reciver_turn = true;
        align_flag_ = false;
        lateral_flag_ = false;
        return r;
    }
    
    // 7. 正常前进（根据运行模式保持恒定距离）
    r.cmd.linear.x = params_.forward_speed;
    // 调用横向移动方法计算linear.y，保持与管壁的恒定距离
    LateralMoveResult lr_forward = LateralMove(obstacle_info, operation_mode);
    r.cmd.linear.y = lr_forward.cmd.linear.y;  // 使用计算出的横向速度
    
    // 角度微调：与 AlignWithPipeline 保持一致的角度源选择
    float middle_angle;
    if (operation_mode == 1) {
        middle_angle = obstacle_info.left_angle_k;
    } else if (operation_mode == 3) {
        middle_angle = obstacle_info.right_angle_k;
    } else {
        middle_angle = (obstacle_info.left_angle_k + obstacle_info.right_angle_k) / 2.0f;
    }

    if (std::fabs(middle_angle) > params_.angle_threshold) {
        RCLCPP_INFO(rclcpp::get_logger("DrivingActionModule"),
            "[角度微调] 角度偏差过大，需要重新对齐: %.2f (mode:%d, left:%.2f, right:%.2f)",
            middle_angle, operation_mode, obstacle_info.left_angle_k, obstacle_info.right_angle_k);
        align_flag_ = false;
        lateral_flag_ = false;
    }

    float middle_angle_rad = middle_angle * M_PI / 180.0f;
    r.cmd.angular.z = -middle_angle_rad * 0.2f;
    
    r.car_move_status = true;  // 纯前进状态
    return r;
}


// 刹车方法实现
std_msgs::msg::Bool DrivingActionModule::Brake(const bool is_brake) {
    std_msgs::msg::Bool msg;
    msg.data = is_brake;
    return msg;
}

// 横向移动方法实现
LateralMoveResult DrivingActionModule::LateralMove(const ObstacleInfo& obstacle_info, int direction) {
    LateralMoveResult result;
    result.result = false;
    result.cmd.linear.x = 0.0;
    result.cmd.linear.y = 0.0;
    result.cmd.angular.z = 0.0;
    
    // 确定使用的横向容差：优先使用外部设置的 sides_distance，否则使用参数配置
    float lateral_sides_distances;
    if (obstacle_info.sides_distances > 0.1f) {
        lateral_sides_distances = obstacle_info.sides_distances;
    } else {
        //使用固定的贴边距离
        lateral_sides_distances = params_.sides_distances;
    }


    if (direction == 1) {
        // 靠左：调整到左边保持 sides_distances 距离
        float diff = obstacle_info.left_obs_min_dist - lateral_sides_distances;
        RCLCPP_INFO(rclcpp::get_logger("LateralMove"), "[LateralMove] direction: %d diff: %f, obstacle_info.left_obs_min_dist: %f",
                                        direction, diff, obstacle_info.left_obs_min_dist);


        if (diff > params_.lateral_tolerance) {
            // 左边距离太大，向左移动
            result.cmd.linear.y = params_.lateral_speed;
        } else if (diff < -params_.lateral_tolerance) {
            // 左边距离太小，向右移动
            result.cmd.linear.y = -params_.lateral_speed;
        } else {
            // 位置合适
            result.result = true;
        }
    } else if (direction == 3) {
        // 靠右：调整到右边保持 sides_distances 距离
        float diff = obstacle_info.right_obs_min_dist - lateral_sides_distances;
        RCLCPP_INFO(rclcpp::get_logger("LateralMove"), "[LateralMove] direction: %d diff: %f,  obstacle_info.right_obs_min_dist: %f",
                                        direction, diff, obstacle_info.right_obs_min_dist);
        
        if (diff > params_.lateral_tolerance) {
            // 右边距离太大，向右移动
            result.cmd.linear.y = -params_.lateral_speed;
        } else if (diff < -params_.lateral_tolerance) {
            // 右边距离太小，向左移动
            result.cmd.linear.y = params_.lateral_speed;
        } else {
            // 位置合适
            result.result = true;
        }
    } else if (direction == 2) {
        // 居中：调整到左右距离相等的位置
        float left_right_diff = obstacle_info.left_obs_min_dist - obstacle_info.right_obs_min_dist;
        RCLCPP_INFO(rclcpp::get_logger("LateralMove"), "[LateralMove] direction: %d obstacle_info.left_obs_min_dist: %f, obstacle_info.right_obs_min_dist: %f",
                                        direction, obstacle_info.left_obs_min_dist,  obstacle_info.right_obs_min_dist);
        if (std::fabs(left_right_diff) > params_.lateral_tolerance * 2) {
            // 左右距离差超过容差，需要调整
            if (left_right_diff > 0) {
                // 左边距离大，向左移动
                result.cmd.linear.y = params_.lateral_speed;
            } else {
                // 右边距离大，向右移动
                result.cmd.linear.y = -params_.lateral_speed;
            }
        } else {
            // 已经居中，位置合适
            result.result = true;
        }
    }
    
    return result;
}

// 与管道平行对齐方法实现
// operation_mode: 1 使用左侧角度数据，3 使用右侧角度数据，2 使用左右平均值
AlignWithPipelineResult DrivingActionModule::AlignWithPipeline(const ObstacleInfo& obstacle_info, int operation_mode) {
    AlignWithPipelineResult r;
    r.result = false;
    r.cmd.linear.x = 0.0;
    r.cmd.linear.y = 0.0;
    r.cmd.angular.z = 0.0;

    // 检查是否有有效的障碍物数据
    if (obstacle_info.left_obs_min_dist < 0.1f && obstacle_info.right_obs_min_dist < 0.1f) {
        return r;  // 数据无效，继续等待
    }

    // 左巡线以左壁为基准，右巡线以右壁为基准，居中取平均
    float middle_angle;
    if (operation_mode == 1) {
        middle_angle = obstacle_info.left_angle_k;
    } else if (operation_mode == 3) {
        middle_angle = obstacle_info.right_angle_k;
    } else {
        middle_angle = (obstacle_info.left_angle_k + obstacle_info.right_angle_k) / 2.0f;
    }

    // 调整角度，使车身方向与管道平行
    if (std::fabs(middle_angle) > params_.angle_threshold) {
        double remaining = middle_angle - (middle_angle > 0 ? params_.angle_threshold : -params_.angle_threshold);
        double speed = std::clamp(std::fabs(remaining), 0.06, params_.angular_gain * params_.angle_vel_scale);
        r.cmd.angular.z = (remaining > 0) ? -speed : speed;
    } else {
        // 角度调整完成，车身已与管道方向一致
        r.result = true;
    }

    return r;
}

// 后退方法实现
MoveBackwardResult DrivingActionModule::MoveBackward(const ObstacleInfo& obstacle_info) {
    MoveBackwardResult result;
    result.result = false;
    result.cmd.linear.x = 0.0;
    result.cmd.linear.y = 0.0;
    result.cmd.angular.z = 0.0;
    
    // 检查前方距离是否足够调头
    if (obstacle_info.front_obs_min_dist < params_.min_backward_distance) {
        // 距离不够，需要后退
        result.cmd.linear.x = -params_.backward_speed;  // 负值表示后退
        // RCLCPP_INFO(rclcpp::get_logger("MoveBackward"), "[MoveBackward]  result.cmd.linear.x: %f", result.cmd.linear.x);
        

    } else {
        // 距离足够，可以调头
        result.result = true;
    }
    
    return result;
}

/*
Turn() 调头方法
    描述：车辆在管道中执行180度原地调头动作
    
    入参：
        obstacle_info: 障碍物信息（左右前方距离、角度等）
        imu_info: IMU信息（当前偏航角、健康状态等）
        last_operation_mode: 上一次的运行模式（1=靠左行驶/右转, 2=居中行驶/交替转向, 3=靠右行驶/左转）
        
    返回：
        TurnResult {
            result: true=调头成功, false=不成功或者未调头
            start_yaw: 开始调头时记录的偏航角（弧度）
            cmd: 速度指令（linear.x前后, linear.y左右, angular.z旋转）

            is_turing: 是否正在调头，默认true
            
        }
    
    成员变量：
        start_yaw_: 记录开始调头时的偏航角（首次调用时初始化）
        start_time_: 记录开始调头的时间（首次调用时初始化）
        is_pre_move_complete_: 预动作完成标志（成员变量，用于状态保持）
    
    逻辑流程：
        TurnResult r;
        r.result = false;
        r.cmd 初始化为 0
        
        r.start_yaw = start_yaw_;  // 返回记录的起始角度（可能还未初始化）

        
        
        // 1. 预动作阶段：根据运行模式调整位置
        if (!is_pre_move_complete_):
            
            // 1.1 先确保车身与管道平行
            AlignWithPipelineResult align_result = AlignWithPipeline(obstacle_info);
            if (!align_result.result):
                r.cmd = align_result.cmd;
                return r;  // 角度未对齐，继续调整
            
            // 1.2 根据运行模式进行横向定位（1=靠左, 2=居中, 3=靠右）
            LateralMoveResult lateral_result = LateralMove(obstacle_info, last_operation_mode);
            if (!lateral_result.result):
                r.cmd = lateral_result.cmd;
                return r;  // 横向位置未到位，继续调整
            
            // 1.3 检查前方距离是否足够调头，不够则后退
            MoveBackwardResult backward_result = MoveBackward(obstacle_info);
            if (!backward_result.result):
                r.cmd = backward_result.cmd;
                return r;  // 前方距离不够，需要后退
            
            // 1.4 预动作全部完成，记录起始状态
            is_pre_move_complete_ = true;
            start_yaw_ = imu_info.current_yaw;  // 记录开始调头时的角度
            start_time_ = 当前时间;              // 记录开始调头的时间
            r.start_yaw = start_yaw_;           // 更新返回值
        
        // 正式调头阶段
        
          // 调头超时
          if 当前时间 - start_time_ > max_time:
            r.is_turing = false;
            return r;



        // 2. 计算目标角度（180度转向）
        double target_angle = start_yaw_ + PI;
        if (target_angle > PI):
            target_angle -= 2 * PI;
        
        // 3. 计算已旋转角度
        double angle_rotated = abs(imu_info.current_yaw - start_yaw_);
        if (angle_rotated > PI):
            angle_rotated = 2 * PI - angle_rotated;
        
        // 4. 判断是否完成（允许5度误差）
        double angle_tolerance = 5.0 * PI / 180.0;
        if (angle_rotated >= (PI - angle_tolerance)):
            r.result = true;
            start_yaw_ = 未初始化状态;  // 重置，为下次调头做准备
            start_time_ = 未初始化状态;  // 重置开始时间
            is_pre_move_complete_ = false;  // 重置预动作标志
            return r;
        
        // 5. 执行旋转（根据模式决定方向）
        double remaining_angle = abs(imu_info.current_yaw - target_angle);
        double speed = clamp(remaining_angle, 0.1, angular_speed);
        
        if (last_operation_mode == 2):
            r.cmd.angular.z = speed;  // 默认正向，调用者可根据需要取反
        else if (last_operation_mode == 1):
            // 靠左模式：右转（负值）
            r.cmd.angular.z = -speed;
        else if (last_operation_mode == 3):
            // 靠右模式：左转（正值）
            r.cmd.angular.z = speed;
        
        return r;
*/
// 调头方法实现（未在 driving_control_node.cpp 中调用）
TurnResult DrivingActionModule::Turn(const ObstacleInfo& obstacle_info,
                                     const ImuInfo& imu_info,
                                     const ArmCleanInfo& arm_clean_info,
                                     int last_operation_mode,
                                    const bool auto_mode,
                                    int8_t turn_counter) {
    TurnResult r;
    r.result = false;
    r.start_yaw = start_yaw_;
    r.status = 1;  // 默认预动作阶段
    r.cmd.linear.x = 0.0;
    r.cmd.linear.y = 0.0;
    r.cmd.angular.z = 0.0;
    
    // 获取当前时间
    auto now_start = std::chrono::steady_clock::now();
    double now_time = std::chrono::duration<double>(now_start.time_since_epoch()).count();
    
    // 如果是第一次进入调头模式（start_yaw_ 未初始化），先记录当前角度用于显示
    if (start_yaw_ < -900.0) {  // -999.0 表示未初始化
        r.start_yaw = imu_info.current_yaw;  // 使用当前角度作为临时显示值
    }
    
    // 1. 预动作阶段：根据运行模式调整位置
    if (auto_mode) {
        if (!is_pre_move_complete_) {
            r.status = 1;  // 预动作阶段
            
            // 1.0 等待机械臂归位
            if (!arm_clean_info.arm_restore_init) {
                return r;
            }

            // 1.1 先确保车身与管道平行
            AlignWithPipelineResult align_result = AlignWithPipeline(obstacle_info, last_operation_mode);
            if (!align_result.result) {
                r.cmd = align_result.cmd;
                return r;  // 角度未对齐，继续调整
            }
            
            // 1.2 根据运行模式进行横向定位（1=靠左, 2=居中, 3=靠右）
  
            LateralMoveResult lateral_result = LateralMove(obstacle_info, last_operation_mode);
            if (!lateral_result.result) {
                r.cmd = lateral_result.cmd;
                return r;  // 横向位置未到位，继续调整
            }
            
            // 1.3 检查前方距离是否足够调头，不够则后退
            MoveBackwardResult backward_result = MoveBackward(obstacle_info);
            if (!backward_result.result) {
                r.cmd = backward_result.cmd;
                return r;  // 前方距离不够，需要后退
            }

            // 1.4 预动作全部完成，记录起始状态
            is_pre_move_complete_ = true;
            start_yaw_ = imu_info.current_yaw;  // 记录开始调头时的角度
            start_time_ = now_time;              // 使用函数开始时获取的时间
            last_yaw_ = imu_info.current_yaw;   // 初始化上一次检测的偏航角
            stuck_check_time_ = start_time_;        // 初始化卡住检测时间
            stuck_count_ = 0;                    // 初始化卡住计数器
            r.start_yaw = start_yaw_;            // 更新返回值
            
            // 计算目标角度（180度转向）
            target_angle_ = start_yaw_ + M_PI;
            if (target_angle_ > M_PI) {
                target_angle_ -= 2 * M_PI;
            }
        }
    }
    else {
        // 手动模式：跳过预动作，直接开始调头
        if (!is_pre_move_complete_) {
            is_pre_move_complete_ = true;
            start_yaw_ = imu_info.current_yaw;
            start_time_ = now_time;
            last_yaw_ = imu_info.current_yaw;
            stuck_check_time_ = start_time_;
            stuck_count_ = 0;
            r.start_yaw = start_yaw_;
            
            target_angle_ = start_yaw_ + M_PI;
            if (target_angle_ > M_PI) {
                target_angle_ -= 2 * M_PI;
            }
        }
    }
    
    
    // 2. 正式调头阶段
    r.status = 4;  // 调头中
    
    // 2.1 超时检查
    double elapsed_time = now_time - start_time_;
    if (elapsed_time > params_.max_turn_time) {
        r.status = 2;  // 超时
        r.result = false;
        // 重置状态，为下次调头做准备
        RCLCPP_INFO(rclcpp::get_logger("Trun"), "[Trun]  2.1 超时检查");
        ResetTurnFlags();
        return r;
    }
    
    // 2.2 卡住检测：检查小车是否在一段时间内没有移动
    // 每1秒检测一次，避免因运行频率太高导致误判
    if (now_time - stuck_check_time_ >= 1.0) {  // 每1秒检测一次
        double yaw_change = std::fabs(imu_info.current_yaw - last_yaw_);
        if (yaw_change > M_PI) {
            yaw_change = 2 * M_PI - yaw_change;
        }
        
        // 如果1秒内角度变化小于阈值（例如1度），认为可能卡住
        double stuck_threshold = 1.0 * M_PI / 180.0;  // 1度
        if (yaw_change < stuck_threshold) {
            stuck_count_++;  // 卡住计数器加1
            if (stuck_count_ >= 3) {  // 连续3次（3秒）没动
                r.status = 3;  // 卡住无法动弹
                r.result = false;
                // 重置状态，为下次调头做准备
                RCLCPP_INFO(rclcpp::get_logger("Trun"), "[Trun]  2.2 卡住检测");
                ResetTurnFlags();
                return r;
            }
        } else {
            // 有移动，重置卡住计数器
            stuck_count_ = 0;
        }
        
        // 更新检测时间和上次角度
        stuck_check_time_ = now_time;
        last_yaw_ = imu_info.current_yaw;
    }
    
    // 3. 计算已旋转角度
    double angle_rotated = std::fabs(imu_info.current_yaw - start_yaw_);
    if (angle_rotated > M_PI) {
        angle_rotated = 2 * M_PI - angle_rotated;
    }
    
    // 4. 判断是否完成（允许5度误差）
    double angle_tolerance = 5.0 * M_PI / 180.0;
    if (angle_rotated >= (M_PI - angle_tolerance)) {
        // 初步判定调头完成，但需要用角度传感器验证
        // 检查左右障碍物距离，如果距离太远说明可能不在管道内，跳过角度验证
        bool in_pipeline = (obstacle_info.left_obs_min_dist < params_.pipeline_distance_threshold && 
                           obstacle_info.right_obs_min_dist < params_.pipeline_distance_threshold && auto_mode);
        
        if (in_pipeline) {
            // 在管道内，使用角度传感器进行二次确认，防止IMU数据飘移
            AlignWithPipelineResult align_result = AlignWithPipeline(obstacle_info, last_operation_mode);
            if (!align_result.result) {
                // 角度传感器显示未对齐，需要纠正
                r.status = 4;  // 继续调头（纠正阶段）
                r.cmd = align_result.cmd;  // 使用AlignWithPipeline返回的纠正指令
                return r;
            }
        }
        
        // IMU和角度传感器都确认调头完成（或不在管道内无需验证）
        r.result = true;
        r.status = 5;  // 调头成功
        RCLCPP_INFO(rclcpp::get_logger("Trun"), "[Trun]  调头成功");
        ResetTurnFlags();
        return r;
    }
    
    // 5. 执行旋转（根据模式和 turn_counter 决定方向）
    double remaining_angle = std::fabs(imu_info.current_yaw - target_angle_);
    double speed = std::clamp(remaining_angle, 0.1, params_.angular_gain * params_.angle_vel_scale);
    
    // 如果 last_operation_mode 为 0（手动模式或未初始化），默认使用居中模式
    int effective_mode = (last_operation_mode == 0) ? 2 : last_operation_mode;
    
    // turn_counter 为奇数时反向（第二次调头与第一次方向相反）
    bool reverse = (turn_counter % 2 == 1);
    
    if (effective_mode == 2) {
        // 居中模式：第一次正转，第二次反转
        r.cmd.angular.z = reverse ? -speed : speed;
    } else if (effective_mode == 1) {
        // 靠左模式：第一次右转（负值），第二次左转（正值）
        r.cmd.angular.z = reverse ? -speed : speed;
    } else if (effective_mode == 3) {
        // 靠右模式：第一次左转（正值），第二次右转（负值）
        r.cmd.angular.z = reverse ? -speed : speed;
    }
    
    return r;
}


}  // namespace driving_control
