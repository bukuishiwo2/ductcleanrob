#include "hardware/motor_acmemach.hpp"
#include <unistd.h> // for usleep

namespace acmemach
{
    // ============================================================================
    // 构造函数
    // ============================================================================
    Motor::Motor(uint32_t Slave_id, uint32_t Master_id, CanSendCallback cb_std, CanSendCallback cb_ext)
        : Slave_id_(Slave_id), Master_id_(Master_id), send_cb_(cb_std), send_ext_cb_(cb_ext)
    {
        
    }

    // ============================================================================
    // 【核心接收解析】
    // 你的业务代码再也不用死循环等数据了，管家会在后台极速调用这个函数更新状态！
    // ============================================================================
    void Motor::parseFeedback(const std::array<uint8_t, 8>& data)
    {
        // 1. 根据原版逻辑解算拼接比特位
        int32_t raw_pos = static_cast<int32_t>((data[6] << 24) + (data[7] << 16) + (data[1] << 8) + data[2]);
        
        int16_t raw_vel = static_cast<int16_t>(
                            ((data[3] & 0xFF) << 4) + ((data[4] & 0xF0) >> 4)
                          ) - 2048;
                          
        int16_t raw_cur = static_cast<int16_t>(
                            ((data[4] & 0x0F) << 8) + data[5]
                          ) - 2048;

        // 2. 转换为实际物理量 (完全保留你的原版公式)
        float pos_degrees = (raw_pos % TWO_POW_20) * 360.0f / TWO_POW_20;

        pos_degrees = fmodf(pos_degrees - poszero_offset + 360.0f, 360.0f); // 调整零位并保持在 [0, 360) 范围内

        // 3. 安全地存入原子变量，供前台主控制循环随时读取
        raw_abs_pos_.store(raw_pos);
        state_pos_.store(pos_degrees);
        state_vel_.store(static_cast<float>(raw_vel)); // 根据需要转换
        state_cur_.store(static_cast<float>(raw_cur)); // 根据需要转换
    }

    // ============================================================================
    // 基础控制指令发送
    // ============================================================================
    void Motor::control_cmd(uint8_t cmd)
    {
        std::array<uint8_t, 8> data_buf = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, cmd};
        send_cb_(Slave_id_, data_buf);
    }

    void Motor::enable() {
        control_cmd(MOTOR_ENABLE_CMD);
        usleep(1000);
    }

    void Motor::disable() {
        control_cmd(MOTOR_DISABLE_CMD);
        usleep(1000);
    }

    void Motor::set_zero_position() {
        control_cmd(SET_ZERO_POS_CMD);
        usleep(1000);
    }

    void Motor::set_mode(uint8_t mode) {
        control_cmd(mode);
        usleep(1000);
    }

    // 【实现扩展帧函数】
    void Motor::control_mode_change() {
        std::array<uint8_t, 8> data_buf = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        send_ext_cb_(Slave_id_, data_buf); // 🚨 调用扩展帧专用通道！
        usleep(1000);
    }

    void Motor::reset_mode_change() {
        std::array<uint8_t, 8> data_buf = {0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        send_ext_cb_(Slave_id_, data_buf); // 🚨 调用扩展帧专用通道！
        usleep(1000);
    }

    // 【恢复原版的电机初始化序列】
    void Motor::motor_init() {
        disable();
        set_mode(POS_SPE_TOR_CONTROL_MODE);
        control_mode_change(); // 完美触发电机的模式切换！
    }

    // ============================================================================
    // 运动控制：发送目标参数
    // ============================================================================
    void Motor::motor_control(float pos, float vel, float tor, uint16_t kp, uint16_t kd)
    {
        // 公式：严格遵循原版映射
        uint16_t set_position = static_cast<uint16_t>(pos / (Pos_max * 360.0f) * Pos_offset + Pos_offset);
        uint16_t set_speed    = static_cast<uint16_t>((vel / Spe_max) * Spe_offset + Spe_offset);
        uint16_t set_torque   = static_cast<uint16_t>((tor / Cur_max) * Cur_offset + Cur_offset);

        std::array<uint8_t, 8> data_buf = {0};
        
        data_buf[0] = set_position >> 8;
        data_buf[1] = set_position & 0xFF;
        data_buf[2] = set_speed >> 4;
        data_buf[3] = ((set_speed & 0xF) << 4) + (kp >> 8);
        data_buf[4] = kp & 0xFF;
        data_buf[5] = kd >> 4;
        data_buf[6] = ((kd & 0xF) << 4) + (set_torque >> 8);
        data_buf[7] = set_torque & 0xFF;

        send_cb_(Slave_id_, data_buf);
    }

    // ============================================================================
    // 🌟 核心封装：计算差值并走最短路径 (完美复刻你的原版逻辑)
    // ============================================================================
    void Motor::move_to_absolute_angle(float target_angle, float vel, float tor, uint16_t kp, uint16_t kd)
    {
        enable(); 
        
        // 1. 获取当前的【逻辑角度】 (这里已经去除了 67.45 度的物理偏置)
        float current_pos = Get_Position();
        
        // 2. 计算相对增量
        float delta = target_angle - current_pos;
        
        // 3. 走最短路径处理 (将差值限制在 -180 到 180 之间)
        delta = std::fmod(delta, 360.0f);
        if (delta > 180.0f) {
            delta -= 360.0f;
        } else if (delta < -180.0f) {
            delta += 360.0f;
        }

        // 4. 下发相对增量
        motor_control(delta, vel, tor, kp, kd);
    }

    // ============================================================================
    // 快捷方向函数 (代码极其清爽)
    // ============================================================================
    void Motor::move_left()  { move_to_absolute_angle(90.0f,  2.0f, 4.0f, 5, 1); }
    void Motor::move_up()    { move_to_absolute_angle(180.0f, 3.0f, 4.0f, 5, 2); }
    void Motor::move_right() { move_to_absolute_angle(270.0f, 2.0f, 2.0f, 5, 1); }
    void Motor::move_down()  { move_to_absolute_angle(360.0f, 3.0f, 4.0f, 10, 2); }

} // namespace acmemach