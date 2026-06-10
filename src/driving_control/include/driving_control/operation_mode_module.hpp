#ifndef DRIVING_CONTROL__OPERATION_MODE_MODULE_HPP
#define DRIVING_CONTROL__OPERATION_MODE_MODULE_HPP

#include "driving_control/driving_control_common.hpp"

namespace driving_control {


struct OperationModeResult {
    int32_t operation_mode;
    int32_t line_patrol_mode;
};

/** 纯逻辑：根据 SharedState 计算当前 operation_mode，无 ROS 依赖 */
class OperationModeModule {
public:
    OperationModeModule() = default;

    /** 根据 state 计算并返回 operation_mode (0/1/2/3/5)，并更新 state.operation_mode */
    OperationModeResult update(RobotControlInfo robot_control_info,
        int32_t current_mode,
        ArmCleanInfo arm_clean_info,
        bool received_turn,
        int32_t turn_counter,
        OdomInfo odom_info_,
        const ObstacleInfo &obstacle_info);

private:
    int32_t processCleaningLogic(const RobotControlInfo robot_control_info, const ArmCleanInfo arm_clean_info);
    int32_t calcGoBackOperationMode(const ObstacleInfo &obstacle_info,
                                    int32_t last_line_patrol_mode) const;

    bool send_operation_mode_ = true;
    bool go_back_mode_locked_ = false;
    int32_t latched_go_back_operation_mode_ = 0;
    bool mode_switched_after_first_turn_ = false;  // 第一次调头完成后是否已切换模式的标志位
    int32_t mode_before_first_turn_ = 0;           // 保存第一次调头前的清扫模式
    int32_t last_line_patrol_mode_ = 0;            // 保存上一次的巡线模式（用于调头时保持）
    std::vector<CleaningTask> clean_tasks_;

    bool flag_record_once_odom_ = false; // 是否记录第一次里程
    double once_odom_;
};

}  // namespace driving_control

#endif  // DRIVING_CONTROL__OPERATION_MODE_MODULE_HPP
