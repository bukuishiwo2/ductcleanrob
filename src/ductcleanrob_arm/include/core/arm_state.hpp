#pragma once
#include <array>
#include <mutex>
#include <atomic>

namespace core {

    // 基础数据单元
    struct JointState {
        float pos = 0.0f;
        float vel = 0.0f;
        float tau = 0.0f; // 力矩/电流
    };

    // 机械臂状态黑板 (Blackboard)
    class ArmStateManager {
    private:
        std::array<JointState, 3> actual_joints_; // 真实的反馈位置
        std::array<JointState, 3> target_joints_; // 算法计算出的目标位置
        
        mutable std::mutex state_mutex_; // 读写锁，保证多线程安全

        std::atomic<bool> is_error_{false};
        std::atomic<bool> is_enabled_{false};

    public:
        ArmStateManager() = default;

        // --- 写入接口 (供底层 Hardware 线程高频调用) ---
        void updateActualJoint(int index, float pos, float vel, float tau) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            actual_joints_[index] = {pos, vel, tau};
        }

        // --- 读取接口 (供上层 Algorithm / ROS 定时器调用) ---
        JointState getActualJoint(int index) const {
            std::lock_guard<std::mutex> lock(state_mutex_);
            return actual_joints_[index];
        }

        // ========================================================
        // 🌟 批量读取接口 (供 ROS 通信层打包发布 joint_states)
        // ========================================================
        
        // 1. 获取所有关节位置
        std::array<float, 3> getActualPositions() const {
            std::lock_guard<std::mutex> lock(state_mutex_);
            return {actual_joints_[0].pos, actual_joints_[1].pos, actual_joints_[2].pos};
        }

        // 2. 🌟 新增：获取所有关节速度
        std::array<float, 3> getActualVelocities() const {
            std::lock_guard<std::mutex> lock(state_mutex_);
            return {actual_joints_[0].vel, actual_joints_[1].vel, actual_joints_[2].vel};
        }

        // 3. 🌟 新增：获取所有关节力矩/电流
        std::array<float, 3> getActualTorques() const {
            std::lock_guard<std::mutex> lock(state_mutex_);
            return {actual_joints_[0].tau, actual_joints_[1].tau, actual_joints_[2].tau};
        }

        // --- 目标值缓存 (算法层算完存在这里，发指令时从这里拿) ---
        void setTargetPositions(float q1, float q2, float q3) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            target_joints_[0].pos = q1;
            target_joints_[1].pos = q2;
            target_joints_[2].pos = q3;
        }

        // 系统状态标志
        void setError(bool error) { is_error_ = error; }
        bool hasError() const { return is_error_; }
    };

} // namespace core