#ifndef DAMIAO_H
#define DAMIAO_H

#include "rclcpp/rclcpp.hpp"
#include <cstdio>
#include "ros2_socketcan/socket_can_common.hpp"
#include "ros2_socketcan/socket_can_sender.hpp"
#include "ros2_socketcan/socket_can_receiver.hpp"
#include "can_msgs/msg/frame.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include "SerialPort.h"
#include <cmath>
#include <utility>
#include <vector>
#include <unordered_map>
#include <array>
#include <variant>
#include <cstdint>
#include <cmath>
#include <set>
#include <deque>
#include "motor_driver/Acmemach.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_msgs/msg/int32.hpp"
#include "obstacle_dect_msgs/msg/obstacle_info.hpp"
#include "obstacle_dect_msgs/msg/local_obstacles_info.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "obstacle_dect_msgs/msg/turn_info.hpp"
#include "obstacle_dect_msgs/msg/arm_clean_info.hpp"
#include "obstacle_dect_msgs/msg/car_clean_info.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "obstacle_dect_msgs/msg/arm_clean_update.hpp"
#include "obstacle_dect_msgs/msg/robot_control.hpp"

using namespace drivers::socketcan;
using namespace std::chrono_literals;

#define POS_MODE 0x100
#define SPEED_MODE 0x200
#define POSI_MODE 0x300
#define max_retries 20
#define retry_interval 50000

#define ID_Max 0x7FF
#define ID_Joint1 0x03
#define ID_Joint2 0x02
#define ID_Master_init 0x10

#define I1_MAX 195.0f
#define I2_MAX 190.0f

#define V_SCALE 100.0f
#define I_SCALE 10000.0f


namespace damiao
{
#pragma pack(1)
#define Motor_id uint32_t

    /*!
     * @brief Motor Type 电机类型
     */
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

    /*
     * @brief 电机控制模式
     */
    enum Control_Mode
    {
        MIT_MODE = 1,
        POS_VEL_MODE = 2,
        VEL_MODE = 3,
        POS_FORCE_MODE = 4,
    };

    /*
     * @brief 寄存器列表 具体参考达妙手册
     */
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

    // 定义碰撞检测方向
    enum class CollisionDirection
    {
        UP,
        LEFT,
        DOWN,
        RIGHT,
        NONE
    };

    // 控制状态
    enum class MoveState
    {
        CHECKING,
        UP,
        LEFT_KEEP,
        LEFT_KEEP_LIDAR,
        LEFT_LOCAL_OBSTACLE_AVOIDANCE,
        LEFT,
        LEFT_DOWN,
        DOWN,
        RIGHT_UP,
        RIGHT_KEEP,
        RIGHT_KEEP_LIDAR,
        RIGHT,
        RIGHTUP,
        UPLEFT,
        STUCK,
        U_TURN,
        FINISHED,
        GO_LEFT_DOWN,
        LEFT_DOWN_RIGHT,
        RIGHT_DOWN_LEFT, // ground
        GO_RIGHT_DOWN,
        RIGHT_DOWN_FLOOR_UP,
        FLOOR_UP_RIGHT_DOWN, // right
        GO_FLOOR_RIGHT,
        FLOOR_LEFT_RIGHT,
        FLOOR_RIGHT_LEFT, // floor head
        GO_FLOOR,           
        FLOOR_LEFT,
        FLOOR_RIGHT,        // floor
        GO_LEFT_DOWN_LEFT,
        LEFT_DOWN_FLOOR_UP,
        FLOOR_UP_LEFT_DOWN, // left
        RESTORE_INIT,
        STOP,
        KEEP_STAY
    };

    enum class HollowMotorState
    {
        NONE,
        LEFTUP,
        LEFTDOWN,
        LEFTUP_LIDAR,
        LEFTDOWN_LIDAR,
        RIGHTDOWN,
        RIGHTUP,
        RIGHTDOWN_LIDAR,
        RIGHTUP_LIDAR
    };

    enum class ArmPosState
    {
        MIDDLE,
        UP,
        LEFT,
        DOWN,
        RIGHT,
        ERROR
    };

    enum Arm_Move_State_Set
    {
        NOTHING = 0,
        ARM_MOVE_LEFT_KEEP = 1,
        ARM_MOVE_RIGHT_KEEP = 3,
        ARM_MOVE_MIDDLE = 2,
        ARM_MOVE_LEFT_FINISH = 4,
        ARM_MOVE_RIGHT_FINISH = 5,
        ARM_MOVE_DOWN = 6,
        ARM_MOVE_U_TURN = 5,
        ARM_MOVE_ERROR = 7
    };

    enum Car_Move_State_Back
    {
        CAR_NOTHING = 0,
        CAR_MOVE_LEFT = 1,
        CAR_MOVE_RIGHT = 3,
        CAR_MOVE_MIDDLE = 2,
        CAR_MOVE_LATERAL = 4,
        CAR_MOVE_U_TURN = 5,
        CAR_MOVE_ERROR = 7
    };

    enum Arm_Clean_Side
    {
        ARM_CLEAN_NOTHING_SIDE = 0,
        ARM_CLEAN_GROUND_SIDE = 4,
        ARM_CLEAN_LEFT_SIDE = 1,
        ARM_CLEAN_FLOOR_SIDE = 2,
        ARM_CLEAN_RIGHT_SIDE = 3
    };

    enum Arm_Stuck_Obstacle
    {
        OBSTACLE_NOTHING = 0,
        OBSTACLE_UP_LEFT_RIGHT = 1,
        OBSTACLE_UP_RIGHT_LEFT = 2,
        OBSTACLE_DOWN_LEFT_RIGHT = 3,
        OBSTACLE_DOWN_RIGHT_LEFT = 4,
        OBSTACLE_LEFT_UP_DOWN = 5,
        OBSTACLE_LEFT_DOWN_UP = 6,
        OBSTACLE_RIGHT_UP_DOWN = 7,
        OBSTACLE_RIGHT_DOWN_UP = 8
    };

    typedef struct
    {
        uint8_t FrameHeader;
        uint8_t CMD;            // 命令 0x00: 心跳
                                //     0x01: receive fail 0x11: receive success
                                //     0x02: send fail 0x12: send success
                                //     0x03: set baudrate fail 0x13: set baudrate success
                                //     0xEE: communication error 此时格式段为错误码
                                //     8: 超压 9: 欠压 A: 过流 B: MOS过温 C: 电机线圈过温 D: 通讯丢失 E: 过载
        uint8_t canDataLen : 6; // 数据长度
        uint8_t canIde : 1;     // 0: 标准帧 1: 扩展帧
        uint8_t canRtr : 1;     // 0: 数据帧 1: 远程帧
        uint32_t canId;         // 电机反馈的ID
        uint8_t canData[8];
        uint8_t frameEnd; // 帧尾
    } CAN_Receive_Frame;

    typedef struct can_send_frame
    {
        uint8_t FrameHeader[2] = {0x55, 0xAA}; // 帧头
        uint8_t FrameLen = 0x1e;               // 帧长
        uint8_t CMD = 0x03;                    // 命令 1：转发CAN数据帧 2：PC与设备握手，设备反馈OK 3: 非反馈CAN转发，不反馈发送状态
        uint32_t sendTimes = 1;                // 发送次数
        uint32_t timeInterval = 10;            // 时间间隔
        uint8_t IDType = 0;                    // ID类型 0：标准帧 1：扩展帧
        uint32_t canId = 0x01;                 // CAN ID 使用电机ID作为CAN ID
        uint8_t frameType = 0;                 // 帧类型 0： 数据帧 1：远程帧
        uint8_t len = 0x08;                    // len
        uint8_t idAcc = 0;
        uint8_t dataAcc = 0;
        uint8_t data[8] = {0};
        uint8_t crc = 0; // 未解析，任意值

        void modify(const Motor_id id, const uint8_t *send_data)
        {
            canId = id;
            std::copy(send_data, send_data + 8, data);
        }

    } can_send_frame;

#pragma pack()

    typedef struct
    {
        float Q_MAX;
        float DQ_MAX;
        float TAU_MAX;
    } Limit_param;

    // 电机PMAX DQMAX TAUMAX参数
    extern Limit_param limit_param[Num_Of_Motor];

    class MovingAverageFilter {
    public:
        // 构造函数：初始化窗口大小
        MovingAverageFilter(int window_size) : window_size_(window_size), sum_(0.0f) {}

        // 核心功能：输入新值，返回滑动平均值
        float update(float new_value) {
            // 1. 进队：把新数据加入缓存，并累加到总和
            data_buffer_.push_back(new_value);
            sum_ += new_value;

            // 2. 出队：如果数据超过了窗口大小，把最老的数据踢出去，并从总和减去
            if (data_buffer_.size() > window_size_) {
                float old_value = data_buffer_.front(); // 获取最老的数据
                data_buffer_.pop_front();               // 踢出队列
                sum_ -= old_value;                      // 更新总和
            }

            // 3. 计算平均值：总和 / 当前数据量
            // 注意：刚启动时数据量可能还没满15个，用实际大小除，保证启动时数值也是准的
            return sum_ / data_buffer_.size();
        }

    private:
        int window_size_;             // 窗口大小 (比如 15)
        float sum_;                   // 当前窗口内的总和 (维护这个变量是为了加速计算)
        std::deque<float> data_buffer_; // 双端队列，用来存历史数据
    };

    class Motor
    {
    private:
        /* data */
        Motor_id Master_id;
        Motor_id Slave_id;
        float state_q = 0;
        float state_dq = 0;
        float state_tau = 0;
        Limit_param limit_param{};
        DM_Motor_Type Motor_Type;

        union ValueUnion
        {
            float floatValue;
            uint32_t uint32Value;
        };

        struct ValueType
        {
            ValueUnion value;
            bool isFloat;
        };

        std::unordered_map<uint32_t, ValueType> param_map;

    public:
        Motor(DM_Motor_Type Motor_Type, Motor_id Slave_id, Motor_id Master_id);

        void receive_data(float q, float dq, float tau);

        DM_Motor_Type GetMotorType() const { return this->Motor_Type; }

        Motor_id GetMasterId() const { return this->Master_id; }

        Motor_id GetSlaveId() const { return this->Slave_id; }

        float Get_Position() const { return this->state_q; }

        float Get_Velocity() const { return this->state_dq; }

        float Get_tau() const { return this->state_tau; }

        Limit_param get_limit_param() { return limit_param; }

        void set_param(int key, float value);

        void set_param(int key, uint32_t value);

        float get_param_as_float(int key) const;

        uint32_t get_param_as_uint32(int key) const;

        bool is_have_param(int key) const;
    };

    struct Sample
    {
        float pos;
        float vel;
        float torque;
        std::chrono::steady_clock::time_point ts;
    };

    struct CleanTask {
        int face_id;  // 0:上, 1:下, 2:左, 3:右
        int mode_val; // 清洗模式 (1, 2, 3...)
    };

    struct LowPassFilter {
        float alpha; // 滤波系数 [0.0 - 1.0]
        float prev_output;

        LowPassFilter(float coeff = 0.1) : alpha(coeff), prev_output(0.0) {}

        float update(float input) {
            // 公式：当前输出 = alpha * 当前输入 + (1 - alpha) * 上次输出
            prev_output = alpha * input + (1.0f - alpha) * prev_output;
            return prev_output;
        }
        
        void reset() { prev_output = 0.0; }
    };

    class Motor_Control : public rclcpp::Node
    {
    public:
        Motor_Control(std::string node_name, uint8_t joint_CanId1, uint8_t joint_CanId2, std::shared_ptr<Acmemach_motor> acmemach_motor);

        ~Motor_Control();

        bool get_initial_state_from_topic(const std::string &topic_name, std::chrono::seconds timeout);

        void autoModeCallback(const std_msgs::msg::Bool::SharedPtr msg);
        void arm_yaw_cmd_callback(const std_msgs::msg::Float32::SharedPtr msg);
        void arm_pitch_cmd_callback(const std_msgs::msg::Float32::SharedPtr msg);
        void hollow_motor_left_cmd_callback(const std_msgs::msg::Bool::SharedPtr msg);
        void hollow_motor_right_cmd_callback(const std_msgs::msg::Bool::SharedPtr msg);
        void rader_ranging_callback(const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg);
        void car_clean_status_callback(const std_msgs::msg::Bool::SharedPtr msg);
        void car_move_state_callback(const std_msgs::msg::Int8::SharedPtr msg);
        void car_operation_mode_callback(const std_msgs::msg::Int32::SharedPtr msg);
        void local_obstacle_avoidance_callback(const obstacle_dect_msgs::msg::LocalObstaclesInfo::SharedPtr msg);
        void arm_speed_gear_callback(const std_msgs::msg::Int32::SharedPtr msg);
        void rotation_counts_cmd_callback(const std_msgs::msg::Bool::SharedPtr msg);
        void line_patrol_mode_cmd_callback(const std_msgs::msg::Int32::SharedPtr msg);
        void turn_info_callback(const obstacle_dect_msgs::msg::TurnInfo::SharedPtr msg);
        void imu_data_current_callback(const std_msgs::msg::Float64::SharedPtr msg);
        void imu_rpy_data_current_callback(const geometry_msgs::msg::Vector3::SharedPtr msg);
        void car_clean_info_callback(const obstacle_dect_msgs::msg::CarCleanInfo::SharedPtr msg);
        void rtabmap_odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
        void robot_control_ui_callback(const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg);

        void motor_init();

        void can_init();

        void arm_init();

        void robotic_arm_homing();

        std::vector<CleanTask> getSortedTasks(const std::vector<int8_t>& data);

        void TimerCallback_Can_Sender();

        void TimerCallback_pollCan();

        void enable(const Motor &motor);

        void enable_old(const Motor &motor, Control_Mode mode);

        void refresh_motor_status(const Motor &motor);

        void disable(const Motor &motor);

        void set_zero_position(const Motor &motor);

        void control_mit(Motor &DM_Motor, float kp, float kd, float q, float dq, float tau);

        void control_pos_vel(Motor &DM_Motor, float pos, float vel);

        void control_vel(Motor &DM_Motor, float vel);

        void control_pos_force(Motor &DM_Motor, float pos, uint16_t vel, uint16_t i);

        void receive(uint8_t can_id);

        void receive_param();

        void addMotor(Motor *DM_Motor);

        float read_motor_param(Motor &DM_Motor, uint8_t RID);

        bool switchControlMode(Motor &DM_Motor, Control_Mode mode);

        bool change_motor_param(Motor &DM_Motor, uint8_t RID, float data);

        void save_motor_param(Motor &DM_Motor);

        static void changeMotorLimit(Motor &DM_Motor, float P_MAX, float Q_MAX, float T_MAX);

        static void changeMotorPMAX(Motor &DM_Motor, float P_MAX);

        void control_cmd(Motor_id id, uint8_t cmd);

        void write_motor_param(Motor &DM_Motor, uint8_t RID, const uint8_t data[4]);

        void ReceiveLoop();

        void Receive_Once(uint8_t expected_id);

        void check_collision_function();

        void control_rotation_function();

        void check_state_function();

        void store_torque_data(float torque_joint1, float torque_joint2, float angle_joint1, float angle_joint2, float speed_joint1, float speed_joint2);

        bool auto_check_collision(float position_in, float velocity_in, float tau_in,
                                  float pos_threshold, bool is_positive,
                                  std::chrono::milliseconds time_window);

        bool auto_check_collision_stop(std::deque<Sample> target_buffer,
                                       float tau_threshold, std::chrono::milliseconds time_window);

        float adaptive_downforce(int joint_control_choose, float kp_i, float torque_joint_filtered, bool anti_gravity);

        void move_checking();
        void move_go_left_down();
        void move_go_right_down();
        void move_go_floor();
        void move_go_floor_right();
        void move_go_left_down_left();
        void move_left_down_right();
        void move_right_down_left();
        void move_right_down_floor_up();
        void move_floor_up_right_down();
        void move_floor_left();
        void move_floor_right();
        void move_floor_left_right();
        void move_floor_right_left();
        void move_left_down_floor_up();
        void move_floor_up_left_down();
        void move_up();
        void move_left_keep_lidar();
        void move_left_keep();
        void move_left();
        void move_left_down();
        void move_down();
        void move_right_up();
        void move_right_keep_lidar();
        void move_right_keep();
        void move_right();
        void move_rightup();
        void move_upleft();
        void move_finish();
        void move_restore_init();
        void move_stop();
        void move_keep_stay();
        void move_U_turn();

        bool move_overcoming_obstacles();
        bool move_overcoming_obstacles_up_left_right();
        bool move_overcoming_obstacles_up_right_left();
        bool move_overcoming_obstacles_down_left_right();
        bool move_overcoming_obstacles_down_right_left();
        bool move_overcoming_obstacles_left_up_down();
        bool move_overcoming_obstacles_left_down_up();
        bool move_overcoming_obstacles_right_up_down();
        bool move_overcoming_obstacles_right_down_up();

        void controlLoop();
        void trajectory_tracking();

        void move_hollow_motor_left();
        void move_hollow_motor_up();
        void move_hollow_motor_right();
        void move_hollow_motor_down();
        void move_hollow_motor_adative(float pitch_rad);

        void init_soft_start(); 
        void update_profile_accel_only(float &current_pos, float &current_vel, float target_pos, float max_step, float accel_step);

        void roller_brush_control_function(bool positive_turn_on);

        std::shared_ptr<drivers::socketcan::SocketCanSender> get_sender() { return can_sender_; }
        std::shared_ptr<drivers::socketcan::SocketCanReceiver> get_receiver() { return can_receiver_; }

    private:
        // Acmemach_motor* acmemach_motor_;
        std::shared_ptr<Acmemach_motor> acmemach_motor_;

        can_msgs::msg::Frame damiao_motor_frame;

        rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_msg_pub_;

        std::deque<Sample> buffer_;
        std::deque<Sample> shared_buffer_M1_;
        std::deque<Sample> shared_buffer_M2_;
        std::mutex buffer_mutex_motor_data;
        std::multiset<float> pos_window_;
        std::multiset<float> vel_abs_window_;
        std::multiset<float> torque_window_;

        Control_Mode last_mode_;
        bool is_auto_mode_init_ = false;
        bool is_auto_mode_change_init_ = false;
        Arm_Move_State_Set arm_clean_area_set_ = NOTHING;
        Car_Move_State_Back car_move_state_back_ = CAR_NOTHING;
        Arm_Clean_Side arm_clean_single_side_ = ARM_CLEAN_LEFT_SIDE;
        Arm_Stuck_Obstacle arm_stuck_obstacle_ = OBSTACLE_NOTHING;

        // MoveState current_state_ = MoveState::UP;
        // MoveState last_state_ = MoveState::UP;
        MoveState current_state_ = MoveState::CHECKING;
        MoveState last_state_ = MoveState::CHECKING;
        HollowMotorState hollow_motor_state_ = HollowMotorState::NONE;
        ArmPosState arm_pos_state_ = ArmPosState::MIDDLE;

        std::deque<float> torque_joint1_history;
        std::deque<float> torque_joint2_history;

        std::deque<float> angle_joint1_history;
        std::deque<float> angle_joint2_history;

        std::deque<float> speed_joint1_history;
        std::deque<float> speed_joint2_history;

        float torque_joint1_last = 0;
        float torque_joint2_last = 0;

        float angle_joint1_last = 0;
        float angle_joint2_last = 0;

        float speed_joint1_last = 0;
        float speed_joint2_last = 0;

        float torque_joint1_dif_value = 0;
        float torque_joint2_dif_value = 0;

        float angle_joint1_dif_value = 0;
        float angle_joint2_dif_value = 0;

        float speed_joint1_dif_value = 0;
        float speed_joint2_dif_value = 0;

        std::deque<float> torque_joint1_dif_value_history;
        std::deque<float> torque_joint2_dif_value_history;

        std::deque<float> angle_joint1_dif_value_history;
        std::deque<float> angle_joint2_dif_value_history;

        std::deque<float> speed_joint1_dif_value_history;
        std::deque<float> speed_joint2_dif_value_history;

        const size_t max_history_size = 10000;

        damiao::Motor M1;
        damiao::Motor M2;

        // 第一版正常能转：阻尼kd为5，速度dq为1
        // 第二版为正常速度且遇到障碍物能有一定力矩保持，阻力被释放后还能回到设定速度：速度dq为0.8，阻尼系数kd为1，转矩tao为1

        // ！！！！！！
        // 以上为直流电源的问题，换了电源后便可实现大力矩了
        float kp1 = 0.0f, kp2 = 0.0f;
        float kd1 = 0.0f, kd2 = 0.0f;
        float q1 = 0.0f, q2 = 0.0f;
        float dq1 = 0.0f, dq2 = 0.0f;
        float tau1 = 0.0f, tau2 = 0.0f;

        int counter = 0;
        int counter_thread = 0;

        float torque_sample_joint1 = 0;
        float torque_sample_joint2 = 0;
        float speed_sample_joint1 = 0;
        float speed_sample_joint2 = 0;
        float angle_sample_joint1 = 0;
        float angle_sample_joint2 = 0;
        float angle_sample_joint1_last = 0;
        float angle_sample_joint2_last = 0;

        float p_v_position1, p_v_position2;
        float p_v_velocity1, p_v_velocity2;
        float p_v_velocity1_last, p_v_velocity2_last;

        rclcpp::Time last_update_time_;

        // 关节限位
        // float max_pos1 = M_PI / 2, min_pos1 = -M_PI / 2;
        float max_pos1 = M_PI, min_pos1 = -M_PI;
        float max_pos2 = 1.0, min_pos2 = -0.2;

        // //关节2上抬为+，关节1左转为+
        // // float T1_left_set   = 2.5;
        // float T1_leftdown_set = 1.5;
        // float T1_right_set  = 2.35;
        // float T1_rightup_set  = 1.6;
        // // float T2_up_set     = 4.0;
        // float T2_leftdown_set = 2.0;
        // float T2_down_set   = 1.7;
        // float T2_rightup_set= 4.0;
        // float T_max = 5.0;
        // 旧版，2025/8/21注释

        // 关节2上抬为+，关节1左转为+
        float T2_up_set = 3.40;
        float T1_left_set = 1.9;
        float T1_leftdown_set = 1.5;
        float T1_right_set = 2.39;
        float T1_rightup_set = 0.5;
        float T2_leftdown_set = 2.0;
        // float T2_down_set   = 1.7;
        float T2_down_set = 1.4;
        float T2_rightup_set = 4.8;
        float T_max = 5.0;
        // 2025.8.23：新增角度判断 ，防止误判
        // 在第一版小管道里机械臂居中碰地的状态下设置零位，关节2碰到上壁的角度阈值为0.8左右
        // 关节1碰到左壁的角度阈值为 0.52左右
        // 关节1碰到右壁的角度阈值为-0.52左右
        float angle2_up_set = 0.85;
        float angle2_down_set = 0.01;
        float angle1_left_set = 0.45;
        float angle1_right_set = -0.45;
        float angle2_rightup_set = 0.80;
        float angle_offset = 0.03;
        float angle_tt = 0.10;

        float zero_pos = 0.0f;

        float angle2_up_max = 55.0/180.0*M_PI;      // 55 degree
        float angle2_down_min = -10.0/180.0*M_PI;   // -10 degree
        float angle1_left_max = M_PI / 2;
        float angle1_right_min = -M_PI / 2;
        float arm_length_ = 0.65;

        // 反向
        float angle1_left_mmax = 2 * M_PI;

        // 自适应获取力矩、高度阈值
        float T2_up_set_auto = 2.0;
        float angle2_up_set_auto = 0.63;
        // rader's data
        float rader_dis_left = 0.0;
        float rader_dis_right = 0.0;
        float rader_angle_left = 0.0;
        float rader_angle_right = 0.0;
        float rader_dis_left_zero = 0.0;
        float rader_dis_right_zero = 0.0;
        float pipline_height = 0.0;
        float pipline_width = 0.0;

        // the data of cleaning robot arm
        float length_arm = 0.63411;
        // float dis_offset = 0.037;
        float dis_offset = 0.018;
        float rad_init = 0.43633230555; // 25 / 180 * M_PI

        // //the data of cleaning robot arm        nailao xing
        // float length_arm = 0.63267;
        // // float dis_offset = 0.037;
        // float dis_offset = 0.037;
        // float rad_init = 0.43633230555;   //25 / 180 * M_PI
        // float max_hypotenuse = 0.6; //机械臂最大斜边长度

        // shuatou
        float hypotenuse_shuatou = 0.06771;
        float x_shuatou = 0.0228;
        float y_shuatou = 0.06376;
        float rad_small_rot = 0.069813;
        float rad_big_rot = 0.10472;

        // float length_arm = 0.61681;
        // float dis_offset = 0.037;
        // // float dis_offset = 0.018;
        // float rad_init = 0.43633230555;   //25 / 180 * M_PI

        // 2025.10.13
        float arm_angle_keep_limit = 0.35;      // 20 degree
        float arm_angle_keep_limit_lidar = 0.0; // calc by lidar

        float time_ = 0;
        float pos_gain1_, pos_gain2_;
        float vel_gain1_, vel_gain2_;
        float desired_position1_, desired_position2_;
        float desired_velocity1_, desired_velocity2_;
        float desired_torque1_, desired_torque2_;

        bool is_auto_mode_ = false;
        float arm_pitch_cmd_kp_ = 0.0f, arm_yaw_cmd_kp_ = 0.0f;
        bool is_hollow_motor_left_cmd_ = false, is_hollow_motor_right_cmd_ = false;
        bool is_hollow_motor_left_cmd_last_ = false, is_hollow_motor_right_cmd_last_ = false;
        int32_t hollow_motor_cmd_count_ = 0;
        int32_t hollow_motor_cmd_count_max_ = 4;
        float hollow_motor_abs_pos = 0;
        float hollow_motor_pos = 0;
        bool car_move_status_ = true; // false: moving finish  true: moving
        bool car_move_turn_ = false;  // true: need to turn  false: no need to turn
        bool flag_stuck = false;
        bool flag_arm_should_move_ = true;

        bool flag_hollow_motor_rotation = false;
        bool flag_calculate_size = false;
        bool flag_trajectory_tracking = false;
        bool flag_arm_homing_complete = false;
        int32_t arm_speed_gear_ = 1; // 1: low speed
                                     // 2: medium speed
                                     // 3: high speed

        int8_t car_move_area_ = 0; // 0: nothing
                                   // 1: 小车靠右侧管壁0.3m处准备就绪  →  等待机械臂上抬至上臂面且向左旋转设定角度
                                   // 2: 小车向左移动至管道左侧壁0.3m完成  →  等待机械臂左旋至左壁完成清扫且在下壁面向右旋转至设定角度
                                   // 3: 小车向右移动至管道右侧壁0.3m完成  →  等待机械臂右旋至右壁完成清扫且在上壁面向左旋转至设定角度
                                   // 1：小车向前移动一个刷头距离完成  →  重复上述1中动作
                                   // 特殊情况：管道中间有支撑杆件需要避让，由此进行分区域清扫
                                   // 由中间杆件一分为二两个清扫区域，若分开后的区域小车居中可以清扫完毕的话，则只需要小车在左区域居中行驶
                                   // 若分开后的区域小车居中无法清扫完毕的话，则需要小车在左区域靠左侧壁0.3m行驶，右区域靠右侧壁0.3m行驶
                                   // 目前考虑居中能清扫完成的情况：
                                   // 小车进入左边区域后居中，car_move_state_为4，且/car_running_status话题发布true  →  等待机械臂完成一圈的清扫周期
                                   // 待机械臂完成一圈的清扫动作后，即arm_move_state_为4且/arm_clean_status为true，小车/car_running_status话题发布false，向前走一个刷头距离
                                   // 循环直至小车和机械臂越过支撑杆件
                                   // 小车进入右边区域后居中，且需要回到分区域时未清扫的部分位置
                                   // 小车到达位置后居中，car_move_state_为5，且/car_running_status话题发布true  →  等待机械臂完成一圈的清扫周期
                                   // 待机械臂完成一圈的清扫动作后，即arm_move_state_为5且/arm_clean_status为true，小车/car_running_status话题发布false，向前走一个刷头距离
                                   // 循环直至小车和机械臂清扫完成

        int8_t arm_move_state_ = 0; // 0: nothing
                                    // 1: 机械臂上抬至上臂面且向左旋转至设定角度完成  →  等待小车向左移动至管道左侧壁0.3m
                                    // 2: 机械臂左旋转至左壁完成清扫清扫且在下壁面向右旋转至设定角度完成  →  等待小车向右移动至管道右侧壁0.3m
                                    // 3: 机械臂右旋转至右壁完成清扫且在上壁面向左旋转至设定角度完成  →  等待小车向前移动一个刷头距离
                                    // 特殊情况：管道中间有支撑杆件需要避让，由此进行分区域清扫
                                    // 目前考虑居中能清扫完成的情况：
                                    // 当小车在左侧完成居中位置后，即car_move_state_为4，且/car_running_status话题发布true，机械臂获取雷达数据进行清扫一圈的任务
                                    // 待机械臂完成一圈的清扫动作后，arm_move_state_设为4且/arm_clean_status为true，等待小车向前走一个刷头距离
                                    // ......

        int8_t car_operation_mode_ = 0;
        int8_t car_operation_mode_last_ = 0;
        int8_t rotation_counts_ = 0;
        int32_t cmd_line_patrol_mode_ = 1;
        bool cmd_rotation_counts_last_ = false;
        bool car_move_status_last_ = true;
        bool flag_arm_clean_status = true;
        bool flag_arm_restore_init_ = false;
        bool flag_car_move_finish_ = false;
        bool version_debug_ = false;
        bool flag_version_debug_once_ = true;
        bool flag_single_side_clean_ = true;
        bool flag_debug_circle_once_ = false;
        bool first_run = true;
        float time_run = 0.0;
        float smooth_theta_1 = 0.0, smooth_theta_2 = 0.0;

        float local_obstacle_avoidance_coor_x = 0.0f;
        float local_obstacle_avoidance_coor_y = 0.0f;
        bool flag_local_obstacle_avoidance = false;
        float local_througth_width = 0.0f;
        int local_obstacle_count = 0;
        bool flag_arm_postive_ = false;
        float rtab_odom_x_obs_moment = 0.0;
        float dis_odom_x_obstacle_ = 0.0;

        float start_yaw_ = 0.0f;
        bool is_turning_ = false;
        bool flag_end_turning_ = false;
        float imu_data_current_ = 0.0f;
        float imu_data_last_ = 0.0f;
        float imu_rpy_rad_roll = 0.0f;
        float imu_rpy_rad_pitch = 0.0f;
        float imu_rpy_rad_pitch_init_ = 0.0f;
        float imu_rpy_rad_yaw = 0.0f;
        float last_safe_val_ = 0.0;
        bool is_turning_last_ = false;
        float init_rad_arm_ = 0.0;
        float cumulative_imu_delta_ = 0.0;
        bool flag_U_turn_complete_ = false;
        float angle_sample_joint1_now = 0.0;
        float angle_sample_joint2_now = 0.0;

        float last_cmd_torque_limit_M1 = 0.0;
        float last_cmd_torque_limit_M2 = 0.0;
        float filtered_load_j1 = 0.0;
        std::shared_ptr<MovingAverageFilter> j1_filter_;
        std::shared_ptr<MovingAverageFilter> j2_filter_;

        LowPassFilter j1_vel_filter_ = LowPassFilter(0.35);

        float smooth_cmd_pos1_ = 0.0f; 
        float smooth_cmd_pos2_ = 0.0f; 
        
        bool is_initialized_ = false;

        float current_step_vel1_ = 0.0f; 
        float current_step_vel2_ = 0.0f;

        float roll_last = 0.0;

        int8_t pipe_type_ = -1;
        int8_t task_status_ = -1;
        std_msgs::msg::Int8MultiArray arm_cleaning_status_;
        bool arm_init_finish_ = false;
        
        //subs of ui
        bool ui_debug_ = false;
        bool ui_re_measurement_ = false;
        bool ui_auto_mode_ = false;
        bool ui_pause_ = false;
        bool ui_confirm_remeasurement_ = false;
        std_msgs::msg::Int8MultiArray ui_clean_area_;

        bool ui_auto_mode_ready_ = false;
        bool ui_re_measurement_last_ = false;
        bool ui_re_measurement_again_ = false;
        bool flag_remeasurement_once_ = false;
        std::vector<CleanTask> clean_task_result_;

        // state of can bus
        bool car_init_state_ = false;

        unsigned char can_data_frame[8] = {0};
        // struct can_frame can_data_frame;

        std::unordered_map<Motor_id, Motor *> motors;
        SerialPort::SharedPtr serial_;    // serial port
        can_send_frame send_data;         // send data frame
        CAN_Receive_Frame receive_data{}; // receive data frame

        std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender_;
        std::shared_ptr<drivers::socketcan::SocketCanReceiver> can_receiver_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::TimerBase::SharedPtr timer_sender_;
        rclcpp::TimerBase::SharedPtr timer_receiver_;
        rclcpp::TimerBase::SharedPtr control_timer_;
        CanId can_id_recv;
        CanId can_id_;
        std::thread receive_thread_;
        std::thread check_collision_thread_;
        std::thread rotation_thread_;
        std::thread check_state_thread_;
        std::atomic<bool> stopThread_;
        std::mutex mtx_;
        std::mutex mtx_calc_height_;

        std::ofstream data_file_; // 文件流对象

        uint16_t receive_freq_, control_freq_;
        rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_msg_publisher_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr car_clean_status_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr auto_mode_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hollow_motor_left_cmd_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hollow_motor_right_cmd_sub_;
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr arm_pitch_cmd_sub_;
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr arm_yaw_cmd_sub_;
        rclcpp::Subscription<obstacle_dect_msgs::msg::ObstacleInfo>::SharedPtr rader_ranging_sub_;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr size_width_publisher_;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr size_height_publisher_;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr arm_pose_publisher_;
        rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr car_move_state_sub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr car_operation_mode_sub_;
        rclcpp::Subscription<obstacle_dect_msgs::msg::LocalObstaclesInfo>::SharedPtr local_obstacle_avoidance_sub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr arm_speed_gear_sub_;
        // rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rotation_counts_cmd_sub_;
        rclcpp::Subscription<obstacle_dect_msgs::msg::TurnInfo>::SharedPtr turn_info_sub_;
        rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr imu_data_current_sub_;
        // rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr arm_should_move_publisher_;

        rclcpp::Publisher<obstacle_dect_msgs::msg::ArmCleanInfo>::SharedPtr arm_clean_info_publisher_;
        rclcpp::Subscription<obstacle_dect_msgs::msg::CarCleanInfo>::SharedPtr car_clean_info_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr rtab_odom_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr imu_rpy_radian_sub_;
        rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr cmd_line_patrol_mode_sub_;

        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr actual_value_info_publisher_;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr set_value_info_publisher_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr roller_brush_control_publisher_;

        rclcpp::Publisher<obstacle_dect_msgs::msg::ArmCleanUpdate>::SharedPtr arm_clean_update_publisher_;
        rclcpp::Subscription<obstacle_dect_msgs::msg::RobotControl>::SharedPtr robot_control_ui_sub_;

    };
};

#endif
