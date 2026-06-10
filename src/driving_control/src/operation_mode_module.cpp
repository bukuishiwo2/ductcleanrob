#include "driving_control/operation_mode_module.hpp"
#include <algorithm>
#include <cmath>
#include <rclcpp/rclcpp.hpp>

namespace driving_control {

namespace {

constexpr float kSmallPipeWidthMax = 0.70f;
constexpr float kMediumPipeWidthMax = 1.40f;
constexpr float kLargePipeWidthMax = 2.10f;
constexpr float kLargePipeNearWallDist = 0.40f;
constexpr float kMinValidObsDist = 0.10f;

float roundPipelineWidth(float width_m) {
    return std::round(width_m * 10.0f) / 10.0f;
}

}  // namespace

/*
operation_mode 计算逻辑（完整版）

═══════════════════════════════════════════════════════════════════════════════
一、前置检查
═══════════════════════════════════════════════════════════════════════════════
1. 如果 robot_control_init == false，返回当前 operation_mode（等待 robot_control 消息）
2. 同步 line_patrol_mode：如果 operation_mode 在 [1,2,3]，则 line_patrol_mode = operation_mode

═══════════════════════════════════════════════════════════════════════════════
二、主逻辑
═══════════════════════════════════════════════════════════════════════════════

【1. auto_mode == true（自动模式）】

  情况1：等待初始化阶段
  ─────────────────────────────────────────────────────────────────────────
  条件：clean_area == {9,9,9,9} && !arm_init_finish && !received_turn && turn_counter == 0
  说明：清洗区域为空，机械臂未初始化，未收到调头指令，调头次数为0
  结果：operation_mode = 0
       mode_switched_after_first_turn_ = false
       mode_before_first_turn_ = 0
  
  情况2：正常清扫阶段
  ─────────────────────────────────────────────────────────────────────────
  条件：clean_area != {9,9,9,9} && arm_init_finish && !received_turn && turn_counter == 0
  说明：清洗区域不为空，机械臂已初始化，未收到调头指令，调头次数为0
  结果：operation_mode = processCleaningLogic(state)  // 根据 clean_area 和 pipeline_type 计算
       mode_switched_after_first_turn_ = false
       mode_before_first_turn_ = operation_mode  // 保存当前清扫模式，用于调头后切换
  备注：processCleaningLogic() 会根据清洗区域和管道类型计算出 1（左侧）、2（中间）或 3（右侧）
  
  情况3：调头
  ─────────────────────────────────────────────────────────────────────────
  条件：clean_area != {9,9,9,9} && arm_init_finish && received_turn && turn_counter < 2
  说明：清洗区域不为空，机械臂已初始化，收到调头指令，调头次数小于2
  结果：operation_mode = 5
  备注：received_turn 由障碍物检测模块在遇到无法通行的障碍物时触发
  
  情况4：第一次调头完成，切换清扫模式
  ─────────────────────────────────────────────────────────────────────────
  条件：clean_area != {9,9,9,9} && arm_init_finish && !received_turn && 
       turn_counter == 1 && !mode_switched_after_first_turn_
  说明：清洗区域不为空，机械臂已初始化，未收到调头指令，调头次数为1，且未切换过模式
  结果：根据 mode_before_first_turn_ 切换模式：
       - 如果 mode_before_first_turn_ == 1 → operation_mode = 3（左侧切换到右侧）
       - 如果 mode_before_first_turn_ == 3 → operation_mode = 1（右侧切换到左侧）
       - 否则 → operation_mode = 2（中间保持中间）
       mode_switched_after_first_turn_ = true  // 标记已切换，避免重复切换
  备注：使用 mode_before_first_turn_ 而不是 line_patrol_mode，确保切换基于调头前的实际清扫模式
  
  情况5：本轮清洗结束
  ─────────────────────────────────────────────────────────────────────────
  条件：clean_area != {9,9,9,9} && arm_init_finish && !received_turn && turn_counter == 2
  说明：清洗区域不为空，机械臂已初始化，未收到调头指令，调头次数为2
  结果：operation_mode = 0
       mode_switched_after_first_turn_ = false
       mode_before_first_turn_ = 0
  备注：调头两次后停止，表示已完成一个完整的清扫循环
  
  情况6：其他场景（兜底逻辑）
  ─────────────────────────────────────────────────────────────────────────
  条件：不满足以上任何条件
  结果：operation_mode = 0
       mode_switched_after_first_turn_ = false
       mode_before_first_turn_ = 0

【2. auto_mode == false（非自动模式）】

  情况2.1：debug == true
  ─────────────────────────────────────────────────────────────────────────
  说明：调试模式，接收遥控器发送的所有 operation_mode 值（0-5）
  结果：operation_mode = external_operation_mode
  
  情况2.2：debug == false
  ─────────────────────────────────────────────────────────────────────────
  说明：手动模式，只能通过遥控器手动控制
  结果：operation_mode = 0

═══════════════════════════════════════════════════════════════════════════════
三、关键变量说明
═══════════════════════════════════════════════════════════════════════════════
- mode_switched_after_first_turn_: 标志位，防止第一次调头完成后重复切换模式
- mode_before_first_turn_: 保存第一次调头前的清扫模式（1/2/3），用于调头后正确切换
- turn_counter: 调头计数器，0=未调头，1=调头一次，2=调头两次
- received_turn: 是否收到调头指令（由障碍物检测模块触发）
- clean_area: 清洗区域数组 [4]，值为9表示该区域无需清洗
- arm_init_finish: 机械臂是否完成初始化

═══════════════════════════════════════════════════════════════════════════════
四、operation_mode 值含义
═══════════════════════════════════════════════════════════════════════════════
0: 手动模式 / 等待初始化 / 清洗结束
1: 左侧清扫模式
2: 中间清扫模式
3: 右侧清扫模式
5: 调头模式
*/

OperationModeResult OperationModeModule::update(RobotControlInfo robot_control_info, 
                                                int32_t current_mode, 
                                                ArmCleanInfo arm_clean_info, 
                                                bool received_turn, 
                                                int32_t turn_counter,
                                                OdomInfo odom_info_,
                                                const ObstacleInfo &obstacle_info) {
    OperationModeResult r;
    r.operation_mode = 0;
    r.line_patrol_mode = last_line_patrol_mode_;  // 默认使用上次保存的值
    
    // RCLCPP_INFO(rclcpp::get_logger("operation_mode_module"), "[operation_mode_module] operation mode input params clean_area_empty: %s arm_init_finish: %s received_turn: %s  turn_counter: %d ",
    //         robot_control_info.clean_area_empty ? "true" : "false",
    //         arm_clean_info.arm_init_finish ? "true" : "false",
    //         received_turn ? "true" : "false",
    //         turn_counter
    //     );

    // 一键返航：优先按 last_line_patrol_mode_ 映射(1→3,3→1,2→2)，否则雷达兜底；算出后锁定
    if (!robot_control_info.go_back) {
        go_back_mode_locked_ = false;
        latched_go_back_operation_mode_ = 0;
    } else {
        
        
        if (go_back_mode_locked_) {
            r.operation_mode = latched_go_back_operation_mode_;
            r.line_patrol_mode = latched_go_back_operation_mode_;
            return r;
        }

        const int32_t go_back_mode =
            calcGoBackOperationMode(obstacle_info, last_line_patrol_mode_);

        if (go_back_mode >= 1 && go_back_mode <= 3) {
            go_back_mode_locked_ = true;
            latched_go_back_operation_mode_ = go_back_mode;
            r.operation_mode = go_back_mode;
            r.line_patrol_mode = go_back_mode;
            return r;
        }

        // 雷达数据尚未有效，保持当前 mode，等待下一帧再算（不锁定）
        r.operation_mode = current_mode;
        r.line_patrol_mode = (current_mode >= 1 && current_mode <= 3)
            ? current_mode : last_line_patrol_mode_;
        return r;
    }




    // 前置检查：如果没有收到 robot_control 消息，返回当前 mode
    if (!robot_control_info.robot_control_init) {
        r.operation_mode = current_mode;
        return r;
    }


    // 同步 line_patrol_mode：如果当前模式是 1-3，更新并保存
    if (current_mode >= 1 && current_mode <= 3) {
        last_line_patrol_mode_ = current_mode;
        r.line_patrol_mode = current_mode;
    }


    // ========== auto_mode == true 的完整逻辑 ==========
    if (robot_control_info.auto_mode) {
        
        

        // 记录单次里程
        if (!flag_record_once_odom_) {
            if (turn_counter == 1) {
                once_odom_ = odom_info_.current_distance - odom_info_.start_distance;
                flag_record_once_odom_ = true;
            }
        }

        // RCLCPP_INFO(rclcpp::get_logger("operation_mode_module"), "[operation_mode_module] operation mode input params clean_area_empty: %s arm_init_finish: %s received_turn: %s  turn_counter: %d ",
        //         robot_control_info.clean_area_empty ? "true" : "false",
        //         arm_clean_info.arm_init_finish ? "true" : "false",
        //         received_turn ? "true" : "false",
        //         turn_counter
        //     );
        // 情况1：清洗区域为空 且 机械臂未初始化 且 未收到调头指令 且 调头次数为0
        // → 等待初始化阶段
        if (robot_control_info.clean_area_empty && !arm_clean_info.arm_init_finish && 
            !received_turn && turn_counter == 0) {
            
            mode_switched_after_first_turn_ = false;
            mode_before_first_turn_ = 0;
            
            return r;
        }
        
        // 情况2：清洗区域不为空 且 机械臂已初始化 且 未收到调头指令 且 调头次数为0
        // → 正常清扫阶段，根据清洗区域计算 operation_mode，并保存当前模式用于调头后切换
        if (!robot_control_info.clean_area_empty && arm_clean_info.arm_init_finish && 
            !received_turn && turn_counter == 0) {
            current_mode = processCleaningLogic(robot_control_info, arm_clean_info);
            // RCLCPP_INFO(rclcpp::get_logger("operation_mode_module"), "[operation_mode_module] pipeline_type: %d",arm_clean_info.pipeline_type);
            // RCLCPP_INFO(rclcpp::get_logger("operation_mode_module"), "[operation_mode_module] operation mode %d", current_mode);
           
            mode_switched_after_first_turn_ = false;
            mode_before_first_turn_ = current_mode;  // 保存调头前的清扫模式
            r.operation_mode = current_mode;
            return r;
        }
        
        // 情况3：清洗区域不为空 且 机械臂已初始化 且 收到调头指令 且 调头次数<2
        // → 调头中
        if (!robot_control_info.clean_area_empty && arm_clean_info.arm_init_finish && 
            received_turn && turn_counter < 2) {
            r.operation_mode = 5;
            
            return r;
        }
        
        // 情况4：清洗区域不为空 且 机械臂已初始化 且 未收到调头指令 且 调头次数==1 且 未切换过模式
        // → 第一次调头完成，根据保存的调头前模式切换清扫模式（1→3, 3→1, 2→2）
        if (!robot_control_info.clean_area_empty && arm_clean_info.arm_init_finish && 
            !received_turn && turn_counter == 1 && 
            !mode_switched_after_first_turn_) {
            
            // 根据保存的调头前模式进行切换
            if (mode_before_first_turn_ == 1) {
                r.operation_mode = 3;
            } else if (mode_before_first_turn_ == 3) {
                r.operation_mode = 1;
            } else {
                r.operation_mode = 2;
            }
            // 标记已完成切换，避免重复切换
            mode_switched_after_first_turn_ = true;
            return r;
        }
        
        // 情况4.5：第一次调头后返回，当里程接近起点时触发第二次调头
        // → 检查是否需要自动触发第二次调头
        if (!robot_control_info.clean_area_empty && arm_clean_info.arm_init_finish && 
            !received_turn && turn_counter == 1) {
            
            // 计算当前返回的里程（相对于第一次调头完成时的位置）
            double current_return_distance = odom_info_.current_distance - odom_info_.start_distance - once_odom_;
            RCLCPP_INFO(rclcpp::get_logger("operation_mode_module"), "[operation_mode_module] current_return_distance: %f odom_info_.current_distance: %f odom_info_.start_distance: %f once_odom_: %f",
                    current_return_distance,
                    odom_info_.current_distance,
                    odom_info_.start_distance,once_odom_
                );
            // 如果返回里程接近 once_odom_ - 0.2，触发第二次调头
            if (current_return_distance >= (once_odom_ - 0.05)) {
                
                r.operation_mode = 5;
                return r;
            }
            
            // 否则继续当前清扫模式
            r.operation_mode = current_mode;
            return r;
        }
        
        // 情况5：清洗区域不为空 且 机械臂已初始化 且 未收到调头指令 且 调头次数==2
        // → 本轮清洗结束
        if (!robot_control_info.clean_area_empty && arm_clean_info.arm_init_finish && 
            !received_turn && turn_counter == 2) {
            RCLCPP_INFO(rclcpp::get_logger("operation_mode_module"), "[operation_mode_module] turn_counter == 2");
            mode_switched_after_first_turn_ = false;
            mode_before_first_turn_ = 0;
            r.operation_mode = 0;
            return r;
        }
        
        // 情况6：其他场景，默认返回 0
        mode_switched_after_first_turn_ = false;
        mode_before_first_turn_ = 0;
        r.operation_mode = current_mode;
        return r;
    }
    
    flag_record_once_odom_ = false;
    // 2.1 debug == true: 接收所有外部 operation_mode 值
    
    current_mode = robot_control_info.external_operation_mode;
    
    // RCLCPP_INFO(rclcpp::get_logger("operation_mode"), "[Operation Mode] debug: %s, operation_mode: %d, external_operation_mode: %d", 
    //     robot_control_info.debug ? "true" : "false",
        // current_mode, robot_control_info.external_operation_mode);
    
    r.operation_mode = current_mode;
    

    return r;
}




int32_t OperationModeModule::processCleaningLogic(const RobotControlInfo robot_control_info, const ArmCleanInfo arm_clean_info) {
    clean_tasks_.clear();
    for (size_t i = 0; i < 4; i++) {
        if (robot_control_info.clean_area[i] != 9) {
            CleaningTask t;
            t.idx = static_cast<int>(i);
            t.value = robot_control_info.clean_area[i];
            clean_tasks_.push_back(t);
        }
    }

    // 如果没有清洁任务或任务过多，返回 0
    if (clean_tasks_.empty() || clean_tasks_.size() > 2) {
        return 0;
    }
    
    std::sort(clean_tasks_.begin(), clean_tasks_.end(),
              [](const CleaningTask& a, const CleaningTask& b) { return a.idx > b.idx; });
    
    const int pt = arm_clean_info.pipeline_type;
    int32_t mode = 0;
    


    switch (clean_tasks_[0].idx) {
        case 3: 
            mode = 3; 
            break;
        case 2: 
            mode = 1; 
            break;
        case 1:
            if (pt == 3) {
                if (clean_tasks_[0].value == 1) mode = 1;
                else if (clean_tasks_[0].value == 2) mode = 2;
                else if (clean_tasks_[0].value == 3) mode = 3;
                else mode = 0;
            } else if (pt == 2) {
                if (clean_tasks_[0].value == 1) mode = 1;
                else if (clean_tasks_[0].value == 2) mode = 3;
                else mode = 0;
            } else if (pt == 1) {
                mode = 2;
            } else mode=0;
            break;
        case 0:
            if (pt == 3) {
                if (clean_tasks_[0].value == 1) mode = 1;
                else if (clean_tasks_[0].value == 2) mode = 2;
                else if (clean_tasks_[0].value == 3) mode = 3;
                else mode = 0;
            } else if (pt == 2) {
                if (clean_tasks_[0].value == 1) mode = 1;
                else if (clean_tasks_[0].value == 2) mode = 3;
                else mode = 0;
            } else if (pt == 1) {
                mode = 2;
            } else mode=0;
            break;
        default: 
            break;
    }
    
    return mode;
}

int32_t OperationModeModule::calcGoBackOperationMode(const ObstacleInfo &obstacle_info,
                                                     int32_t last_line_patrol_mode) const {
    if (last_line_patrol_mode >= 1 && last_line_patrol_mode <= 3) {
        if (last_line_patrol_mode == 1) {
            return 3;
        }
        if (last_line_patrol_mode == 3) {
            return 1;
        }
        return 2;
    }

    const float left = obstacle_info.left_obs_min_dist;
    const float right = obstacle_info.right_obs_min_dist;
    if (left < kMinValidObsDist || right < kMinValidObsDist) {
        return -1;
    }

    const float pipeline_width = roundPipelineWidth(left + right);

    // 小管：居中返航
    if (pipeline_width <= kSmallPipeWidthMax) {
        return 2;
    }

    // 中管：仅左右，left < right → 1，否则 3
    if (pipeline_width <= kMediumPipeWidthMax) {
        return (left < right) ? 1 : 3;
    }
    // 大管：贴墙阈值 0.4m，其余居中
    if (pipeline_width <= kLargePipeWidthMax) {
        if (left < kLargePipeNearWallDist) {
            return 1;
        }
        if (right < kLargePipeNearWallDist) {
            return 3;
        }
        return 2;
    }

    return 2;
}

}  // namespace driving_control
