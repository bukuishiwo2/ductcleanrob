#pragma once

#include <mutex>
#include <vector>
#include <cstdint>

namespace core {

    // =========================================================
    // 1. 环境感知与里程计 (Perception)
    // =========================================================
    struct PerceptionData {
        float rader_dis_left = 0.0f;
        float rader_dis_right = 0.0f;
        float rader_angle_left = 0.0f;
        float rader_angle_right = 0.0f;
        float rader_dis_left_zero = 0.0f;
        float rader_dis_right_zero = 0.0f;

        bool flag_local_obstacle_avoidance = false;
        float local_througth_width = 0.0f;
        float dis_odom_x_obstacle = 0.0f; 
    };

    // =========================================================
    // 2. 底盘与姿态状态 (Chassis)
    // =========================================================
    struct ChassisData {
        bool car_move_status = true; 
        int8_t car_move_area = 0;
        bool car_move_turn = false;
        bool car_init_state = false;
        int32_t car_operation_mode = 0;

        float start_yaw = 0.0f;
        bool is_turning = false;
        bool flag_end_turning = false;

        float imu_data_current = 0.0f;
        float imu_rpy_rad_roll = 0.0f;
        float imu_rpy_rad_pitch = 0.0f;
        float imu_rpy_rad_yaw = 0.0f;
    };

    // =========================================================
    // 3. UI 交互与遥控指令 (Command)
    // =========================================================
    struct CommandData {
        bool ui_debug = false;
        bool ui_auto_mode = false;
        bool is_auto_mode = false; 
        bool ui_pause = false;
        bool ui_re_measurement = false;
        bool ui_confirm_remeasurement = false;
        std::vector<int8_t> ui_clean_area;
        
        float ui_arm_pitch_speed_set = 0.40f;
        float ui_arm_yaw_speed_set = 0.25f;

        float ui_arm_tao_m1_set = 0.04f;
        float ui_arm_tao_m2_min = 0.002f;
        float ui_arm_tao_m2_max = 0.01f;

        float arm_yaw_cmd_kp = 0.0f;
        float arm_pitch_cmd_kp = 0.0f;
        bool is_hollow_motor_left_cmd = false;
        bool is_hollow_motor_right_cmd = false;
        int32_t arm_speed_gear = 1;
        int32_t cmd_line_patrol_mode = 1;

        bool cmd_fan_roller_brush_motor_control = false;
    };

    // =========================================================
    // 4. 系统级宏观任务进度 (Task Process)
    // =========================================================
    struct TaskProcessData {
        bool flag_car_move_finish = false;
        bool flag_calculate_size = false;

        // 🌟 完美对齐 ArmCleanInfo 消息的 5 个宏观清扫状态
        // --- 1. 底盘协同状态 (对应 ArmCleanInfo.msg) ---
        int8_t arm_clean_area_set = 0;      // 0:无 1:左区 2:中区 3:右区
        bool flag_arm_clean_status = false; // true: 正在干活 false: 停机/待机
        int8_t arm_clean_single_side = 0;   // 0:无 1:左 2:底(floor) 3:右 4:顶(ground)
        bool flag_arm_postive = true;       // true: 臂朝前 false: 臂朝后
        int8_t rotation_counts = 0;         // 圈数
        bool flag_arm_should_move = true;   // 🌟 极其关键：true=小车动，false=小车停
        bool arm_restore_init = false;      // 🌟 新增：是否等待机械臂复位完成 (true=等完了再走，false=不等了直接走)

        // --- 2. UI 界面状态 (对应 ArmCleanUpdate.msg) ---
        int8_t pipe_type = -1;              // -1:空 1:小管 2:中管 3:大管
        int8_t task_status = -1;            // -1:空 1:等待 2:清扫 3:暂停 4:完成 5:停止
        // 🌟 UI 进度数组: [0]上, [1]下, [2]左, [3]右, [4]全局状态
        // 值含义: 0=未开始, 2=进行中, 1=已完成
        std::vector<int8_t> cleaning_status = {0, 0, 0, 0, 0}; 
        bool arm_init_finish = false;       // 0:未完成 1:完成

        float init_rad_arm = 0.0f;
        float imu_data_last = 0.0f;
        float cumulative_imu_delta = 0.0f;
        float last_safe_val = 0.0f;

        // 🌟 新增：滚刷电机控制指令 (0:关闭, 1:正转, 2:反转)
        int8_t roller_brush_cmd = 0;

        // 🌟 新增：业务发布所需的全局状态
        float pipeline_width = 0.0f;
        float pipeline_height = 0.0f;
        bool is_roller_brush_on = false;
        
        // 🌟 新增：机械臂末端位姿 (由你的状态机通过正运动学算好后填入这里)
        float end_pose_x = 0.0f;
        float end_pose_y = 0.0f;
        float end_pose_z = 0.0f;
    };

    // =========================================================
    // 数据黑板本体
    // =========================================================
    class SystemContext {
    private:
        PerceptionData perception_;
        ChassisData chassis_;
        CommandData cmd_;
        TaskProcessData task_;
        mutable std::mutex ctx_mutex_; // 读写锁保护

    public:
        SystemContext() = default;

        // --- 写入接口 ---
        void updatePerception(const PerceptionData& d) { std::lock_guard<std::mutex> l(ctx_mutex_); perception_ = d; }
        void updateChassis(const ChassisData& d)       { std::lock_guard<std::mutex> l(ctx_mutex_); chassis_ = d; }
        void updateCommand(const CommandData& d)       { std::lock_guard<std::mutex> l(ctx_mutex_); cmd_ = d; }
        void updateTask(const TaskProcessData& d)      { std::lock_guard<std::mutex> l(ctx_mutex_); task_ = d; }

        // --- 读取接口 ---
        PerceptionData getPerception() const { std::lock_guard<std::mutex> l(ctx_mutex_); return perception_; }
        ChassisData getChassis() const       { std::lock_guard<std::mutex> l(ctx_mutex_); return chassis_; }
        CommandData getCommand() const       { std::lock_guard<std::mutex> l(ctx_mutex_); return cmd_; }
        TaskProcessData getTask() const      { std::lock_guard<std::mutex> l(ctx_mutex_); return task_; }
    };

} // namespace core