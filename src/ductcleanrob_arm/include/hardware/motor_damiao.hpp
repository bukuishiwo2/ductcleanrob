#pragma once

#include <cstdint>
#include <array>
#include <unordered_map>
#include <atomic>
#include <cmath>
#include <cstring>
#include "hardware/canbus_manager.hpp" // 引入 SocketCAN 万能基类

#define POS_MODE 0x100
#define SPEED_MODE 0x200
#define POSI_MODE 0x300
#define max_retries 20
#define retry_interval 50000

namespace damiao
{
    // ============================================================================
    // 官方原版的枚举和结构体 (完全保留)
    // ============================================================================
    enum DM_Motor_Type
    {
        DM4310,
        DM4310_48V,
        DM4340,
        DM4340_48V,
        DM6006,
        DM8006,
        DM8009,
        DM10010L,
        DM10010,
        DMH3510,
        DMH6215,
        DMG6220,
        Num_Of_Motor
    };

    enum Control_Mode {
        MIT_MODE = 1,
        POS_VEL_MODE = 2,
        VEL_MODE = 3,
        POS_FORCE_MODE = 4,
    };

    enum DM_REG
    {
        UV_Value = 0,
        KT_Value = 1,
        OT_Value = 2,
        OC_Value = 3,
        ACC = 4,
        DEC = 5,
        MAX_SPD = 6,
        MST_ID = 7,
        ESC_ID = 8,
        TIMEOUT = 9,
        CTRL_MODE = 10,
        Damp = 11,
        Inertia = 12,
        hw_ver = 13,
        sw_ver = 14,
        SN = 15,
        NPP = 16,
        Rs = 17,
        LS = 18,
        Flux = 19,
        Gr = 20,
        PMAX = 21,
        VMAX = 22,
        TMAX = 23,
        I_BW = 24,
        KP_ASR = 25,
        KI_ASR = 26,
        KP_APR = 27,
        KI_APR = 28,
        OV_Value = 29,
        GREF = 30,
        Deta = 31,
        V_BW = 32,
        Iaobizhong_c1 = 33,
        Iaobizhong_c2 = 34,
        _c1 = 33,
        VL_c1 = 34,
        can_br = 35,
        sub_ver = 36,
        u_off = 50,
        v_off = 51,
        k1 = 52,
        k2 = 53,
        m_off = 54,
        dir = 55,
        p_m = 80,
        xout = 81,
    };

    typedef struct {
        float Q_MAX;
        float DQ_MAX;
        float TAU_MAX;
    } Limit_param;

    // ============================================================================
    // 类1：Motor (数据对象类)
    // 继承 MotorBase，只为了实现 parseFeedback 来接收底层数据，保留原版所有接口
    // ============================================================================
    class Motor : public MotorBase
    {
    private:
        uint32_t Master_id;
        uint32_t Slave_id;
        DM_Motor_Type Motor_Type;
        Limit_param limit_param{};

        // 使用 atomic 保证多线程读写安全
        std::atomic<float> state_q{0.0f};
        std::atomic<float> state_dq{0.0f};
        std::atomic<float> state_tau{0.0f};

        union ValueUnion { float floatValue; uint32_t uint32Value; };
        struct ValueType { ValueUnion value; bool isFloat; };
        std::unordered_map<uint32_t, ValueType> param_map;

    public:
        Motor(DM_Motor_Type Motor_Type, uint32_t Slave_id, uint32_t Master_id);
        Motor() : Master_id(0x01), Slave_id(0x11), Motor_Type(DM4310) {}
        ~Motor() override = default;

        // 【SocketCAN 适配】：自动接收并解析数据，替代原版的手动 receive()
        void parseFeedback(const std::array<uint8_t, 8>& data) override;

        // 原版接口：手动写入数据 (兼容旧代码)
        void receive_data(float q, float dq, float tau) {
            state_q = q; state_dq = dq; state_tau = tau;
        }

        DM_Motor_Type GetMotorType() const { return this->Motor_Type; }
        uint32_t GetMasterId() const { return this->Master_id; }
        uint32_t GetSlaveId() const { return this->Slave_id; }
        float Get_Position() const { return this->state_q.load(); }
        float Get_Velocity() const { return this->state_dq.load(); }
        float Get_tau() const { return this->state_tau.load(); }
        Limit_param get_limit_param() { return limit_param; }

        void set_param(int key, float value);
        void set_param(int key, uint32_t value);
        float get_param_as_float(int key) const;
        uint32_t get_param_as_uint32(int key) const;
        bool is_have_param(int key) const;
    };

    // ============================================================================
    // 类2：Motor_Control (控制类)
    // 负责所有的发送指令，原版函数签名完全不变！
    // ============================================================================
    class Motor_Control
    {
    private:
        std::unordered_map<uint32_t, Motor*> motors;
        
        // 【SocketCAN 适配】：注入发送回调，替代旧版的 serial_->send
        CanSendCallback send_cb_; 

        // 内部统一的发送接口
        void control_cmd(uint32_t id, uint8_t cmd);
        void write_motor_param(Motor &DM_Motor, uint8_t RID, const uint8_t data[4]);

    public:
        // 构造函数，传入 SocketCAN 发送函数
        Motor_Control(CanSendCallback send_cb) : send_cb_(send_cb) {}
        ~Motor_Control() = default;

        void addMotor(Motor *DM_Motor);

        // --- 以下所有函数和原版官方头文件一模一样！ ---
        void enable(const Motor& motor);
        void enable_old(const Motor& motor, Control_Mode mode);
        void refresh_motor_status(const Motor& motor);
        void disable(const Motor& motor);
        void set_zero_position(const Motor& motor);

        void control_mit(Motor &DM_Motor, float kp, float kd, float q, float dq, float tau);
        void control_pos_vel(Motor &DM_Motor, float pos, float vel);
        void control_vel(Motor &DM_Motor, float vel);
        void control_pos_force(Motor &DM_Motor, float pos, uint16_t vel, uint16_t i);

        float read_motor_param(Motor &DM_Motor, uint8_t RID);
        bool switchControlMode(Motor &DM_Motor, Control_Mode mode);
        bool change_motor_param(Motor &DM_Motor, uint8_t RID, float data);
        void save_motor_param(Motor &DM_Motor);

        // static void changeMotorLimit(Motor &DM_Motor, float P_MAX, float Q_MAX, float T_MAX);
        // static void changeMotorPMAX(Motor &DM_Motor, float P_MAX);
    };

} // namespace damiao