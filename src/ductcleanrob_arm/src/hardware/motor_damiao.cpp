#include "hardware/motor_damiao.hpp"
#include <unistd.h>
#include <stdexcept>

namespace damiao
{
    // 全局极限参数表
    static const Limit_param g_limit_param[Num_Of_Motor] = {
        {12.5, 30, 10 }, {12.5, 50, 10 }, {12.5, 8,  28 }, {12.5, 10, 28 },
        {12.5, 45, 12 }, {12.5, 45, 20 }, {12.5, 45, 54 }, {12.5, 25, 200},
        {12.5, 20, 200}, {12.5, 280,1  }, {12.5, 45, 10 }, {12.5, 45, 10 }
    };

    namespace {
        float uint_to_float(uint16_t x, float xmin, float xmax, uint8_t bits) {
            float span = xmax - xmin;
            float data_norm = static_cast<float>(x) / ((1 << bits) - 1);
            return data_norm * span + xmin;
        }
        uint16_t float_to_uint(float x, float xmin, float xmax, uint8_t bits) {
            float span = xmax - xmin;
            float data_norm = (x - xmin) / span;
            return static_cast<uint16_t>(data_norm * ((1 << bits) - 1));
        }
        bool is_in_ranges(int number) {
            return (7 <= number && number <= 10) || (13 <= number && number <= 16) || (35 <= number && number <= 36);
        }
        uint32_t float_to_uint32(float value) { return static_cast<uint32_t>(value); }
        float uint8_to_float(const uint8_t data[4]) {
            uint32_t combined = (static_cast<uint32_t>(data[3]) << 24) | (static_cast<uint32_t>(data[2]) << 16) |
                                (static_cast<uint32_t>(data[1]) << 8)  | static_cast<uint32_t>(data[0]);
            float result;
            std::memcpy(&result, &combined, sizeof(result));
            return result;
        }
    }

    // ============================================================================
    // Motor 类实现 (数据存储与解析)
    // ============================================================================
    Motor::Motor(DM_Motor_Type Motor_Type, uint32_t Slave_id, uint32_t Master_id)
        : Master_id(Master_id), Slave_id(Slave_id), Motor_Type(Motor_Type) {
        this->limit_param = g_limit_param[Motor_Type];
    }

    void Motor::set_param(int key, float value) {
        ValueType v{}; v.value.floatValue = value; v.isFloat = true; param_map[key] = v;
    }
    void Motor::set_param(int key, uint32_t value) {
        ValueType v{}; v.value.uint32Value = value; v.isFloat = false; param_map[key] = v;
    }
    float Motor::get_param_as_float(int key) const {
        auto it = param_map.find(key);
        return (it != param_map.end() && it->second.isFloat) ? it->second.value.floatValue : 0.0f;
    }
    uint32_t Motor::get_param_as_uint32(int key) const {
        auto it = param_map.find(key);
        return (it != param_map.end() && !it->second.isFloat) ? it->second.value.uint32Value : 0;
    }
    bool Motor::is_have_param(int key) const {
        return param_map.find(key) != param_map.end();
    }

    // 合并了原版 receive 和 receive_param 的解析逻辑
    void Motor::parseFeedback(const std::array<uint8_t, 8>& data) {
        if (data[2] == 0x33 || data[2] == 0x55) {
            uint8_t RID = data[3];
            if (is_in_ranges(RID)) {
                uint32_t data_uint32 = (uint32_t(data[7]) << 24) | (uint32_t(data[6]) << 16) | (uint32_t(data[5]) << 8) | data[4];
                set_param(RID, data_uint32);
            } else {
                float data_float = uint8_to_float(data.data() + 4);
                set_param(RID, data_float);
            }
            return;
        }

        uint16_t q_uint   = (static_cast<uint16_t>(data[1]) << 8) | data[2];
        uint16_t dq_uint  = (static_cast<uint16_t>(data[3]) << 4) | (data[4] >> 4);
        uint16_t tau_uint = (static_cast<uint16_t>(data[4] & 0xf) << 8) | data[5];

        float receive_q   = uint_to_float(q_uint,   -limit_param.Q_MAX,   limit_param.Q_MAX,   16);
        float receive_dq  = uint_to_float(dq_uint,  -limit_param.DQ_MAX,  limit_param.DQ_MAX,  12);
        float receive_tau = uint_to_float(tau_uint, -limit_param.TAU_MAX, limit_param.TAU_MAX, 12);

        if (std::abs(receive_q) >= limit_param.Q_MAX || std::abs(receive_dq) >= limit_param.DQ_MAX || std::abs(receive_tau) >= limit_param.TAU_MAX)
            return;

        state_q.store(receive_q);
        state_dq.store(receive_dq);
        state_tau.store(receive_tau);
    }

    // ============================================================================
    // Motor_Control 类实现 (纯发送指令)
    // ============================================================================
    void Motor_Control::addMotor(Motor *DM_Motor) {
        motors.insert({DM_Motor->GetSlaveId(), DM_Motor});
        if (DM_Motor->GetMasterId() != 0) {
            motors.insert({DM_Motor->GetMasterId(), DM_Motor});
        }
    }

    void Motor_Control::control_cmd(uint32_t id, uint8_t cmd) {
        std::array<uint8_t, 8> data_buf = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, cmd};
        send_cb_(id, data_buf);
    }

    void Motor_Control::enable(const Motor& motor) {
        control_cmd(motor.GetSlaveId(), 0xFC);
        usleep(100000);
    }

    void Motor_Control::enable_old(const Motor& motor, Control_Mode mode) {
        uint32_t id = ((mode - 1) << 2) + motor.GetSlaveId();
        control_cmd(id, 0xFC);
        usleep(100000);
    }

    void Motor_Control::refresh_motor_status(const Motor& motor) {
        uint8_t can_low = motor.GetSlaveId() & 0xff;
        uint8_t can_high = (motor.GetSlaveId() >> 8) & 0xff;
        std::array<uint8_t, 8> data_buf = {can_low, can_high, 0xCC, 0x00, 0x00, 0x00, 0x00, 0x00};
        send_cb_(0x7FF, data_buf);
    }

    void Motor_Control::disable(const Motor& motor) {
        control_cmd(motor.GetSlaveId(), 0xFD);
        usleep(100000);
    }

    void Motor_Control::set_zero_position(const Motor& motor) {
        control_cmd(motor.GetSlaveId(), 0xFE);
        usleep(100000);
    }

    void Motor_Control::control_mit(Motor &DM_Motor, float kp, float kd, float q, float dq, float tau) {
        uint32_t id = DM_Motor.GetSlaveId();
        if(motors.find(id) == motors.end()) throw std::runtime_error("Motor_Control id not found");
        
        auto m = motors[id];
        Limit_param limit_param_cmd = m->get_limit_param();
        uint16_t kp_uint = float_to_uint(kp, 0, 500, 12);
        uint16_t kd_uint = float_to_uint(kd, 0, 5, 12);
        uint16_t q_uint = float_to_uint(q, -limit_param_cmd.Q_MAX, limit_param_cmd.Q_MAX, 16);
        uint16_t dq_uint = float_to_uint(dq, -limit_param_cmd.DQ_MAX, limit_param_cmd.DQ_MAX, 12);
        uint16_t tau_uint = float_to_uint(tau, -limit_param_cmd.TAU_MAX, limit_param_cmd.TAU_MAX, 12);

        std::array<uint8_t, 8> data_buf{};
        data_buf[0] = (q_uint >> 8) & 0xff;
        data_buf[1] = q_uint & 0xff;
        data_buf[2] = dq_uint >> 4;
        data_buf[3] = ((dq_uint & 0xf) << 4) | ((kp_uint >> 8) & 0xf);
        data_buf[4] = kp_uint & 0xff;
        data_buf[5] = kd_uint >> 4;
        data_buf[6] = ((kd_uint & 0xf) << 4) | ((tau_uint >> 8) & 0xf);
        data_buf[7] = tau_uint & 0xff;
        send_cb_(id, data_buf);
    }

    void Motor_Control::control_pos_vel(Motor &DM_Motor, float pos, float vel) {
        uint32_t id = DM_Motor.GetSlaveId();
        if(motors.find(id) == motors.end()) throw std::runtime_error("POS_VEL ERROR : id not found");
        std::array<uint8_t, 8> data_buf{};
        std::memcpy(data_buf.data(), &pos, sizeof(float));
        std::memcpy(data_buf.data() + 4, &vel, sizeof(float));
        send_cb_(id + POS_MODE, data_buf);
    }

    void Motor_Control::control_vel(Motor &DM_Motor, float vel) {
        uint32_t id = DM_Motor.GetSlaveId();
        if(motors.find(id) == motors.end()) throw std::runtime_error("VEL ERROR : id not found");
        std::array<uint8_t, 8> data_buf = {0};
        std::memcpy(data_buf.data(), &vel, sizeof(float));
        send_cb_(id + SPEED_MODE, data_buf);
    }

    void Motor_Control::control_pos_force(Motor &DM_Motor, float pos, uint16_t vel, uint16_t i) {
        uint32_t id = DM_Motor.GetSlaveId();
        if(motors.find(id) == motors.end()) throw std::runtime_error("pos_force ERROR : id not found");
        std::array<uint8_t, 8> data_buf{};
        std::memcpy(data_buf.data(), &pos, sizeof(float));
        std::memcpy(data_buf.data() + 4, &vel, sizeof(uint16_t));
        std::memcpy(data_buf.data() + 6, &i, sizeof(uint16_t));
        send_cb_(id + POSI_MODE, data_buf);
    }

    void Motor_Control::write_motor_param(Motor &DM_Motor, uint8_t RID, const uint8_t data[4]) {
        uint32_t id = DM_Motor.GetSlaveId();
        uint8_t can_low = id & 0xff;
        uint8_t can_high = (id >> 8) & 0xff;
        std::array<uint8_t, 8> data_buf{can_low, can_high, 0x55, RID, data[0], data[1], data[2], data[3]};
        send_cb_(0x7FF, data_buf);
    }

    float Motor_Control::read_motor_param(Motor &DM_Motor, uint8_t RID) {
        uint32_t id = DM_Motor.GetSlaveId();
        uint8_t can_low = id & 0xff;
        uint8_t can_high = (id >> 8) & 0xff;
        std::array<uint8_t, 8> data_buf{can_low, can_high, 0x33, RID, 0x00, 0x00, 0x00, 0x00};
        send_cb_(0x7FF, data_buf);
        
        for(uint8_t i = 0; i < max_retries; i++) {
            usleep(retry_interval); // 现在的管家在后台自动接收，无需手动调用 receive_param()
            if (motors[id]->is_have_param(RID)) {
                return is_in_ranges(RID) ? float(motors[id]->get_param_as_uint32(RID)) : motors[id]->get_param_as_float(RID);
            }
        }
        return 0;
    }

    bool Motor_Control::switchControlMode(Motor &DM_Motor, Control_Mode mode) {
        uint8_t write_data[4] = {(uint8_t)mode, 0x00, 0x00, 0x00};
        uint8_t RID = 10;
        write_motor_param(DM_Motor, RID, write_data);
        uint32_t id = DM_Motor.GetSlaveId();
        if (motors.find(id) == motors.end()) return false;

        for(uint8_t i = 0; i < max_retries; i++) {
            usleep(retry_interval);
            if (motors[id]->is_have_param(RID)) {
                return motors[id]->get_param_as_uint32(RID) == mode;
            }
        }
        return false;
    }

    bool Motor_Control::change_motor_param(Motor &DM_Motor, uint8_t RID, float data) {
        if(is_in_ranges(RID)) {
            uint32_t data_uint32 = float_to_uint32(data);
            write_motor_param(DM_Motor, RID, (uint8_t*)&data_uint32);
        } else {
            write_motor_param(DM_Motor, RID, (uint8_t*)&data);
        }
        
        uint32_t id = DM_Motor.GetSlaveId();
        if (motors.find(id) == motors.end()) return false;

        for(uint8_t i = 0; i < max_retries; i++) {
            usleep(retry_interval);
            if (motors[id]->is_have_param(RID)) {
                if (is_in_ranges(RID)) return motors[id]->get_param_as_uint32(RID) == float_to_uint32(data);
                else return std::fabs(motors[id]->get_param_as_float(RID) - data) < 0.1f;
            }
        }
        return false;
    }

    void Motor_Control::save_motor_param(Motor &DM_Motor) {
        disable(DM_Motor);
        uint32_t id = DM_Motor.GetSlaveId();
        uint8_t id_low = id & 0xff;
        uint8_t id_high = (id >> 8) & 0xff;
        std::array<uint8_t, 8> data_buf{id_low, id_high, 0xAA, 0x01, 0x00, 0x00, 0x00, 0x00};
        send_cb_(0x7FF, data_buf);
        usleep(100000);
    }

    // void Motor_Control::changeMotorLimit(Motor &DM_Motor, float P_MAX, float Q_MAX, float T_MAX) {
    //     // g_limit_param[DM_Motor.GetMotorType()]={P_MAX,Q_MAX,T_MAX};
    // }

    // void Motor_Control::changeMotorPMAX(Motor &DM_Motor, float P_MAX) {
    //     // g_limit_param[DM_Motor.GetMotorType()].Q_MAX=P_MAX;
    // }

} // namespace damiao