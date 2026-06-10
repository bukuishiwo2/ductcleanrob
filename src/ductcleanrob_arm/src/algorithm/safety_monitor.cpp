#include "algorithm/safety_monitor.hpp"
#include <algorithm>
#include <iostream>

namespace algorithm {

    // 🌟 彻底清空所有电机的历史数据缓存
    void SafetyMonitor::clear_all_buffers() {
        std::lock_guard<std::mutex> lock(buffer_mutex_);
        buffer_M1_.clear();
        buffer_M2_.clear();
    }

    void SafetyMonitor::push_samples(const Sample& m1_sample, const Sample& m2_sample, size_t max_size) {
        std::lock_guard<std::mutex> lock(buffer_mutex_);
        if (buffer_M1_.size() >= max_size) buffer_M1_.pop_front();
        if (buffer_M2_.size() >= max_size) buffer_M2_.pop_front();
        buffer_M1_.push_back(m1_sample);
        buffer_M2_.push_back(m2_sample);
    }

    bool SafetyMonitor::check_torque_overload(int motor_id, float tau_threshold, 
                                              std::chrono::milliseconds time_window,
                                              std::chrono::steady_clock::time_point now) const 
    {
        std::lock_guard<std::mutex> lock(buffer_mutex_);
        const auto& target_buffer = (motor_id == 1) ? buffer_M1_ : buffer_M2_;
        if(target_buffer.size() < 2) return false; 

        float pos_min = target_buffer.back().pos;
        float pos_max = target_buffer.back().pos;
        float vel_max = 0.0f;
        // 核心逻辑：整个时间窗口内的最小绝对力矩，必须大于阈值 (证明一直卡着在用力)
        float min_abs_torque = std::abs(target_buffer.back().torque);
        int valid_samples = 0;

        // 反向遍历
        for (auto it = target_buffer.rbegin(); it != target_buffer.rend(); ++it) {
            if (now - it->ts > time_window) break; 
            
            valid_samples++;
            if(it->pos < pos_min) pos_min = it->pos;
            if(it->pos > pos_max) pos_max = it->pos;
            if(std::abs(it->vel) > vel_max) vel_max = std::abs(it->vel);
            if(std::abs(it->torque) < min_abs_torque) min_abs_torque = std::abs(it->torque);
        }

        // std::cout << "   [安全监控] 电机 " << motor_id << " 位置范围: [" << pos_min << ", " << pos_max 
        //           << "], 速度最大值: " << vel_max << ", 最小绝对力矩: " << min_abs_torque 
        //           << ", 阈值力矩: " << tau_threshold 
        //           << ", 时间窗口: " << time_window.count() << "ms" << std::endl;

        // if (valid_samples < 2) return false;

        // ==========================================================
        // 🌟 核心修复：要求样本数量必须与 time_window 匹配！
        // ==========================================================
        // 假设主循环是 100Hz (10ms 一个点)
        int expected_samples = time_window.count() / 10; 
        
        // 允许 20% 的 CAN 总线丢包率 (乘以 0.8)
        if (valid_samples < expected_samples * 0.8f) {
            return false; // 🛑 样本量不够，数据还没填满时间窗口，拒绝做出判断！
        }

        // 判定条件：位置卡死(波动<0.03) && 速度近乎0(<0.05) && 力矩持续超标
        return ((pos_max - pos_min) <= 0.03f) && (vel_max < 0.05f) && (min_abs_torque >= tau_threshold);
    }

    bool SafetyMonitor::check_position_limit(int motor_id, float pos_threshold, bool is_positive_dir,
                                             std::chrono::milliseconds time_window,
                                             std::chrono::steady_clock::time_point now) const 
    {
        std::lock_guard<std::mutex> lock(buffer_mutex_);
        const auto& target_buffer = (motor_id == 1) ? buffer_M1_ : buffer_M2_;
        if(target_buffer.size() < 2) return false; 

        float pos_min = target_buffer.back().pos;
        float pos_max = target_buffer.back().pos;
        float vel_max = 0.0f;
        int valid_samples = 0;

        for (auto it = target_buffer.rbegin(); it != target_buffer.rend(); ++it) {
            if (now - it->ts > time_window) break; 
            valid_samples++;
            if(it->pos < pos_min) pos_min = it->pos;
            if(it->pos > pos_max) pos_max = it->pos;
            if(std::abs(it->vel) > vel_max) vel_max = std::abs(it->vel);
        }

        // if (valid_samples < 2) return false;

        // ==========================================================
        // 🌟 核心修复：要求样本数量必须与 time_window 匹配！
        // ==========================================================
        // 假设主循环是 100Hz (10ms 一个点)
        int expected_samples = time_window.count() / 10; 
        
        // 允许 20% 的 CAN 总线丢包率 (乘以 0.8)
        if (valid_samples < expected_samples * 0.8f) {
            return false; // 🛑 样本量不够，数据还没填满时间窗口，拒绝做出判断！
        }

        // std::cout << "   [安全监控] 电机 " << motor_id << " 位置范围: [" << pos_min << ", " << pos_max 
        //           << "], 速度最大值: " << vel_max << ", 阈值位置: " << pos_threshold 
        //           << ", 时间窗口: " << time_window.count() << "ms" << std::endl;

        bool is_pos_trigger = is_positive_dir ? (pos_min >= pos_threshold) : (pos_max <= pos_threshold);
        return is_pos_trigger && ((pos_max - pos_min) <= 0.02f) && (vel_max < 0.05f);
    }

    /**
     * @brief 工业级反向拖拽检测 (最高水位线/峰值回退法)
     */
    bool SafetyMonitor::check_inverse_motion(int joint_id, bool is_positive_dir, float inverse_threshold, 
                                            std::chrono::milliseconds time_window, 
                                            std::chrono::steady_clock::time_point now) 
    {
        std::lock_guard<std::mutex> lock(buffer_mutex_);
        auto& target_buffer = (joint_id == 1) ? buffer_M1_ : buffer_M2_;

        if (target_buffer.size() < 2) return false;

        float current_pos = target_buffer.back().pos;
        float peak_pos = current_pos; // 🌟 记录时间窗口内的“最高水位线”
        int valid_samples = 0;

        // ==========================================================
        // 1. 溯源：在时间窗口内，寻找曾经到达过的“最远位置”
        // ==========================================================
        for (auto it = target_buffer.rbegin(); it != target_buffer.rend(); ++it) {
            if (now - it->ts > time_window) break; 

            if (is_positive_dir) {
                // 向右扫(+)，寻找历史最大值
                if (it->pos > peak_pos) peak_pos = it->pos;
            } else {
                // 向左扫(-)，寻找历史最小值
                if (it->pos < peak_pos) peak_pos = it->pos;
            }
            valid_samples++;
        }

        // ==========================================================
        // 2. 样本量校验 (防止刚切状态时误判)
        // ==========================================================
        int expected_samples = time_window.count() / 10; 
        int required_samples = std::max(2, static_cast<int>(expected_samples * 0.8f));
        if (valid_samples < required_samples) return false;

        // ==========================================================
        // 3. 核心判定：当前位置是不是从“最高水位线”掉下来了？
        // ==========================================================
        if (is_positive_dir) {
            // 曾经冲到了 peak_pos，现在却被逼退到了 current_pos
            if (current_pos < (peak_pos - inverse_threshold)) {
                return true;
            }
        } else {
            // 曾经冲到了 peak_pos，现在却被逼退到了 current_pos
            if (current_pos > (peak_pos + inverse_threshold)) {
                return true;
            }
        }

        return false;
    }

} // namespace algorithm