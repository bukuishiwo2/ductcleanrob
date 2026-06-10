#pragma once

#include <deque>
#include <chrono>
#include <cmath>
#include <mutex>

namespace algorithm {

    // 状态采样数据结构
    struct Sample {
        float pos;
        float vel;
        float torque;
        std::chrono::steady_clock::time_point ts;
    };

    class SafetyMonitor {
    private:
        std::deque<Sample> buffer_M1_;
        std::deque<Sample> buffer_M2_;
        mutable std::mutex buffer_mutex_; 

    public:
        SafetyMonitor() = default;

        void clear_all_buffers(); // 🌟 新增：彻底清空所有电机的历史数据缓存

        // 统一的数据入口：主循环每帧把电机的真实状态塞进来
        void push_samples(const Sample& m1_sample, const Sample& m2_sample, size_t max_size = 500);

        // 🌟 统一查询接口 1：力矩超载与停滞检测 (原 auto_check_collision_stop，用于检测障碍物/管顶)
        // 入参变得极其干净：查哪个电机？力矩阈值多少？时间窗口多长？
        bool check_torque_overload(int motor_id, float tau_threshold, 
                                   std::chrono::milliseconds time_window,
                                   std::chrono::steady_clock::time_point now) const;

        // 🌟 统一查询接口 2：位置极限与停滞检测 (原 auto_check_collision，用于软限位到达判断)
        bool check_position_limit(int motor_id, float pos_threshold, bool is_positive_dir,
                                  std::chrono::milliseconds time_window,
                                  std::chrono::steady_clock::time_point now) const;

        // 🌟 统一查询接口 3：工业级通用反向拖拽检测器
        bool check_inverse_motion(int joint_id, bool is_positive_dir, float inverse_threshold, 
                                  std::chrono::milliseconds time_window, 
                                  std::chrono::steady_clock::time_point now); 
    };

} // namespace algorithm