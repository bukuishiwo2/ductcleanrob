#pragma once
#include <chrono>
#include <string>
#include <cmath>

#include "core/system_context.hpp"
#include "core/arm_state.hpp"
#include "hardware/motor_damiao.hpp"
#include "hardware/motor_acmemach.hpp"
#include "algorithm/safety_monitor.hpp"

namespace logic {

    // 1. 标准化命名：宏观状态 (7大核心状态)
    enum class MacroState {
        IDLE,               // 待机/挂起
        INIT_CALIBRATING,   // 开机初始化标定
        TASK_DISPATCHING,   // 任务调度中 (思考去扫哪)
        ADJUSTING_BRUSH,    // 🌟 新增：专属的刷头姿态调整阶段
        TRANSITIONING,      // 姿态转移中 (空载移动到目标面)
        WALL_TRACKING,      // 贴壁巡线中 (执行清扫)
        RETURNING_HOME,     // 返航收纳中 (清扫完回原点)
        STUCK_RECOVERING,   // 卡死脱困中 (非阻塞)
        PREPARING_U_TURN,   // 🌟 新增：掉头前的姿态对齐阶段
        U_TURNING,          // 车体掉头中
        PAUSED,             // 🌟 新增：由于底盘异常停车触发的机械臂暂停
        RESTORING           // 🌟 新增：专属的单面清扫完成后的退刀复位状态
    };

    // 2. 标准化命名：清扫目标面
    enum class TargetFace {
        NONE,
        FACE_LEFT,
        FACE_RIGHT,
        FACE_TOP,
        FACE_BOTTOM
    };

    // 🌟 1. 定义 UI 动作状态的枚举 (消灭最后一位的魔术数字 5, 6, 7)
    enum class UiArmAction : int8_t {
        WORKING = 5,   // 正在转移/清扫中
        RESTORING = 6, // 复位回原点中
        WAITING = 7,   // 就绪等待中
        IDLE = 9       // 待机全灭
    };

    // =========================================================
    // 🌟 新增：通用的“速度-力矩”自适应柔顺限制器
    // =========================================================
    class AdaptiveTorqueLimiter {
    private:
        // 配置参数 (魔法数字全提出来)
        float max_torque_;
        float min_torque_;
        float vel_deadband_;
        float stuck_ratio_threshold_;
        float recovery_step_;

        // 状态记忆 (上一帧的力矩)
        float last_cmd_torque_;

    public:
        // 构造函数：创建时赋予不同的硬件参数
        AdaptiveTorqueLimiter(float max_tq, float min_tq, float deadband, float stuck_thresh, float step)
            : max_torque_(max_tq), min_torque_(min_tq), vel_deadband_(deadband), 
            stuck_ratio_threshold_(stuck_thresh), recovery_step_(step),
            last_cmd_torque_(max_tq) {} // 初始默认给予最大力矩

        // 1. 动态修改力矩上下限
        void setTorqueLimits(float min_tq, float max_tq) {
            // ⚠️ 工程必备：安全校验，防止外部误传导致 min > max 的致命错误
            if (min_tq > max_tq) {
                // 可以加个打印报警
                return; 
            }
            min_torque_ = min_tq;
            max_torque_ = max_tq;
        }

        // 核心计算接口
        float update(float current_vel, float target_vel);
    };

    class AutoController {
    private:
        MacroState current_state_ = MacroState::IDLE;
        MacroState last_state_    = MacroState::IDLE;
        TargetFace target_face_   = TargetFace::NONE;
        
        // 任务排序辅助结构（对应你原生代码中的逻辑）
        struct CleanTask {
            int face_id;
            int mode_val;
        };

        // 🌟 新增：结构体，用于存放算好的雨刮器参数
        struct SweepParams {
            float target_pos;      // 发给电机的目标角度
            float threshold_pos;   // 大脑用来判断是否越界的阈值
        };

        // 🌟 标定专用变量
        bool calibration_hit_ = false;          // 是否已碰到管顶
        float angle2_up_set_auto_ = 60.0/180.0*M_PI;     // 管顶的真实角度 (默认约 60 度)
        // 🌟 新增：标记是否已经完成过管径计算
        bool size_calculated_ = false;

        bool is_state_first_run_ = true;    // 🌟 新增：记录当前状态是否是刚刚切入的第一帧

        int rotation_counts_ = 0; // 对应你原生的圈数计数
        std::vector<CleanTask> clean_tasks_; // 存放 getSortedTasks 后的结果

        // 🌟 雨刮器(扫掠)控制参数
        int sweep_dir_ = 1;                         // 1代表正向扫，-1代表反向扫
        const float M1_SWEEP_LIMIT = 180.0f * M_PI / 180.0f; // M1 左右扫的最大幅度 (±45度)
        const float M2_SWEEP_MIN = 0.0f * M_PI / 180.0f;    // M2 向下扫的最低点 (5度)
        float M1_SPEED_SET = 0.25f;
        float M2_SPEED_SET = 0.40f;

        // 🌟 功能开关：设为 true 开启顺时针扫四周模式；设为 false 恢复传统的 UI 按需清扫模式
        bool enable_circular_mode_ = true;

        float TAU_M1_SET = 0.040f;
        float TAU_M2_MIN = 0.002f;
        float TAU_M2_MAX = 0.010f;

        // 🌟 新增：掉头防碰撞航向角补偿参数
        float start_yaw_ = 0.0f;       // 掉头开始时的车体航向角
        float init_rad_arm_ = 0.0f;    // 掉头开始时机械臂M1的绝对位置
        double last_safe_val_ = 0.0;   // 角度过零点保护变量

        // 🌟 新增：遇到障碍卡住脱困
        float stuck_m1_pos_ = 0.0f;
        float stuck_m2_pos_ = 0.0f;

        // 🌟 为 M2 实例化一个保护器，把原代码的硬编码参数塞进去！
        AdaptiveTorqueLimiter m2_adaptive_limiter_{
            0.010f * 10000.0f,    // max_torque
            0.002f * 10000.0f,    // min_torque
            0.005f * 100.0f,      // vel_deadband (注意统一量纲)
            0.5f,                 // stuck_ratio_threshold
            0.00002f * 10000.0f   // recovery_step
        };

        // 💡 以后如果你想给 M1 也加保护，只需要加一行：
        // AdaptiveTorqueLimiter m1_adaptive_limiter_{ 0.04*10k, 0.015*10k, ... };

        algorithm::SafetyMonitor safety_monitor_;   // 🌟 新增监控器实例

        // 🌟 状态非阻塞计时器 (消灭 sleep 的核心)
        std::chrono::steady_clock::time_point state_start_time_;
        float get_state_elapsed_seconds();
        void switch_state_to(MacroState new_state);
        std::string state_to_string(MacroState state); // 用于打印日志

        // 🌟 搬迁过来的排序函数
        std::vector<CleanTask> getSortedTasks(const std::vector<int8_t>& data);

        // 🌟 新增：动态计算当前扫掠方向所需的 目标位置 和 检测阈值
        SweepParams get_current_sweep_params(const core::SystemContext& sys_ctx) const;

        // 🌟 2. 声明状态数组生成器
        std::vector<int8_t> generate_ui_status(TargetFace face, UiArmAction action);

        // 内部流程拆分：大脑(决策) 与 肌肉(执行)
        void evaluate_next_state(core::SystemContext& sys_ctx, core::ArmStateManager& arm_ctx);
        void execute_current_state(const core::SystemContext& sys_ctx,  // 🌟 新增这个入参
                                   core::ArmStateManager& arm_ctx, 
                                   damiao::Motor_Control& dm_ctrl, damiao::Motor& m1, damiao::Motor& m2, 
                                   acmemach::Motor& acme_m);
        // 将入参名字改一下，或者直接不传入参，因为 target_face_ 是类的成员变量，翻译官直接读就行！
        void update_blackboard_states(core::SystemContext& sys_ctx);

        // 辅助函数：将角度差限制在 [-180, 180] 之间
        double normalizeAngleDifference(double diff) const {
            while (diff > 180.0) diff -= 360.0;
            while (diff < -180.0) diff += 360.0;
            return diff;
        }

    public:
        AutoController();
        
        // 每次切入自动模式时的初始化
        void init(core::SystemContext& sys_ctx);
        
        // 主控调用的唯一接口 (100Hz 高频调用)
        void process(float dt, core::SystemContext& sys_ctx, core::ArmStateManager& arm_ctx, 
                     damiao::Motor_Control& dm_ctrl, damiao::Motor& m1, damiao::Motor& m2, 
                     acmemach::Motor& acme_m);
    };

} // namespace logic