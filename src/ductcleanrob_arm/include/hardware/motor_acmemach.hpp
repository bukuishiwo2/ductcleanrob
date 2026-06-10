#pragma once

#include <cstdint>
#include <array>
#include <atomic>
#include "hardware/canbus_manager.hpp"
#include <cmath> // for fmodf

namespace acmemach
{
    // ============================================================================
    // 常量与参数定义
    // ============================================================================
    constexpr int32_t TWO_POW_20 = (1 << 20);

    // 控制模式指令
    constexpr uint8_t TORQUE_CONTROL_MODE      = 0xf9;
    constexpr uint8_t SPE_TOR_CONTROL_MODE     = 0xfa;
    constexpr uint8_t POS_SPE_TOR_CONTROL_MODE = 0xfb;
    constexpr uint8_t MOTOR_ENABLE_CMD         = 0xfc;
    constexpr uint8_t MOTOR_DISABLE_CMD        = 0xfd;
    constexpr uint8_t SET_ZERO_POS_CMD         = 0xfe;

    // 电机极限与偏移量
    constexpr float Pos_max = 1.0f;       // unit: round
    constexpr float Spe_max = 58.639f;    // unit: rad/s
    constexpr float Cur_max = 4.0f;       // unit: A
    
    constexpr uint16_t Pos_offset = 0x8000;
    constexpr uint16_t Spe_offset = 0x800;
    constexpr uint16_t Cur_offset = 0x800;

    constexpr float poszero_offset = 57.97f;        //the zero position of the motor, need to be calc.

    // ============================================================================
    // 中空电机核心驱动类
    // ============================================================================
    class Motor : public MotorBase
    {
    private:
        uint32_t Slave_id_;
        uint32_t Master_id_;

        CanSendCallback send_cb_;       // 标准帧发送通道
        CanSendCallback send_ext_cb_;   // 【新增】：扩展帧发送通道

        // 线程安全的实时状态缓存
        std::atomic<float> state_pos_{0.0f};  // 当前角度 (度)
        std::atomic<float> state_vel_{0.0f};  // 当前速度
        std::atomic<float> state_cur_{0.0f};  // 当前电流
        std::atomic<int32_t> raw_abs_pos_{0}; // 原始绝对编码器值

        // 私有发送辅助函数
        void control_cmd(uint8_t cmd);

    public:
        // 构造函数
        Motor(uint32_t Slave_id, uint32_t Master_id, CanSendCallback cb_std, CanSendCallback cb_ext);
        ~Motor() override = default;

        // --- 【核心】：解析管家发来的 8 字节底层数据 ---
        // 取代了原版恶心的 motor_parameters_analysis() 轮询函数！
        void parseFeedback(const std::array<uint8_t, 8>& data) override;

        // --- 状态极速读取接口 (无锁、无阻塞) ---
        float Get_Position() const { return state_pos_.load(); }
        float Get_Velocity() const { return state_vel_.load(); }
        float Get_Current() const  { return state_cur_.load(); }
        int32_t Get_Raw_Abs_Pos() const { return raw_abs_pos_.load(); }

        uint32_t GetSlaveId() const { return Slave_id_; }
        uint32_t GetMasterId() const { return Master_id_; }

        // --- 基础控制与初始化 ---
        void enable();
        void disable();
        void set_zero_position();
        void set_mode(uint8_t mode);
        void motor_init();
        void control_mode_change();
        void reset_mode_change();

        // --- 运动控制 ---
        void motor_control(float pos, float vel, float tor, uint16_t kp, uint16_t kd);

        // 🌟 新增：绝对位置控制 (自动计算相对增量、走最短路径)
        void move_to_absolute_angle(float target_angle, float vel, float tor, uint16_t kp, uint16_t kd);

        // 🌟 完美复原你的快捷方向函数
        void move_up();
        void move_down();
        void move_left();
        void move_right();
    };

} // namespace acmemach