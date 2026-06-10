#include "ros2/ductcleanrob_arm_node.hpp"
#include <iostream>

using namespace std::chrono_literals;

DuctArmNode::DuctArmNode() : Node("duct_arm_node") {
    RCLCPP_INFO(this->get_logger(), "=== 机器人手臂节点启动中 (解耦架构) ===");

    // 1. 实例化数据中心与翻译官
    sys_ctx_ = std::make_shared<core::SystemContext>();
    arm_ctx_ = std::make_shared<core::ArmStateManager>();
    communicator_ = std::make_shared<ros2_comm::RosCommunicator>(this, sys_ctx_, arm_ctx_);

    // 2. 实例化业务控制器
    manual_ctrl_ = std::make_shared<logic::ManualController>();
    auto_ctrl_ = std::make_shared<logic::AutoController>(); 

    // 3. 硬件层初始化 (完全基于你的真实接口)
    can_manager_ = std::make_shared<CanBusManager>("can1"); 
    
    // 🌟 核心：Lambda 发送回调注入
    auto send_std = [this](uint32_t id, const std::array<uint8_t, 8>& d) { return can_manager_->sendCanMessage(id, d); };
    auto send_ext = [this](uint32_t id, const std::array<uint8_t, 8>& d) { return can_manager_->sendExtendedCanMessage(id, d); };

    // 实例化电机对象 (注意这里的 ID 配置)
    m1_ = std::make_shared<damiao::Motor>(damiao::DM10010L, 0x03, 0x13); 
    m2_ = std::make_shared<damiao::Motor>(damiao::DM10010L, 0x02, 0x12);
    acme_m_ = std::make_shared<acmemach::Motor>(0x01, 0x64, send_std, send_ext);
    
    // 达妙专用控制器
    dm_ctrl_ = std::make_shared<damiao::Motor_Control>(send_std);
    dm_ctrl_->addMotor(m1_.get());
    dm_ctrl_->addMotor(m2_.get());

    // 将接收 ID 注册到管家路由表
    can_manager_->registerMotor(m1_->GetSlaveId(), m1_.get());
    can_manager_->registerMotor(m1_->GetMasterId(), m1_.get());
    can_manager_->registerMotor(m2_->GetSlaveId(), m2_.get());
    can_manager_->registerMotor(m2_->GetMasterId(), m2_.get());
    can_manager_->registerMotor(acme_m_->GetMasterId(), acme_m_.get());

    // 4. 启动通信线程并使能上电
    can_manager_->start();
    std::this_thread::sleep_for(200ms); 

    dm_ctrl_->switchControlMode(*m1_, damiao::POS_FORCE_MODE);
    dm_ctrl_->switchControlMode(*m2_, damiao::POS_FORCE_MODE);
    dm_ctrl_->enable(*m1_);
    dm_ctrl_->enable(*m2_);

    acme_m_->motor_init();
    acme_m_->enable();

    // ==========================================================
    // 🌟 完美复刻升级：开机动态阻塞式安全归位 (Closed-Loop Homing)
    // ==========================================================
    RCLCPP_INFO(this->get_logger(), "执行开机机械臂归位 (Homing)，正在等待电机到达目标位置...");
    
    // 1. 发送归位指令
    dm_ctrl_->control_pos_force(*m1_, M1_ZERO_POS, 0.3f*100.0f, 0.04f*10000.0f);
    dm_ctrl_->control_pos_force(*m2_, M2_ZERO_POS, 0.3f*100.0f, 0.06f*10000.0f);

    // 2. 中空电机复位指令
    acme_m_->enable();
    acme_m_->move_up();
    
    // 3. 动态状态机检测循环
    const int TIMEOUT_MS = 10000; // 最长死等 10 秒，防止彻底卡死导致节点永远挂起
    const int STEP_MS = 50;       // 每 50ms 问一次
    int waited_ms = 0;
    bool homing_success = false;

    while (rclcpp::ok() && waited_ms < TIMEOUT_MS) {
        // 🌟 核心：主动向底层 CAN 总线索要真实状态
        dm_ctrl_->refresh_motor_status(*m1_);
        dm_ctrl_->refresh_motor_status(*m2_);

        // 获取电机真实位置
        float current_m1 = m1_->Get_Position();
        float current_m2 = m2_->Get_Position();

        // 设定容差范围 
        float tolerance = 1.0/180.0f * M_PI; // 1度容差

        // 检查误差是否都在容差范围内
        if (std::abs(current_m1 - M1_ZERO_POS) < tolerance && 
            std::abs(current_m2 - M2_ZERO_POS) < tolerance) {
            homing_success = true;
            break; // 只要到了，立刻跳出循环，一毫秒都不多等！
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(STEP_MS));
        waited_ms += STEP_MS;
        
        // 顺便每秒打印一次等待进度，让你在终端里知道它没死机
        if (waited_ms % 1000 == 0) {
            RCLCPP_INFO(this->get_logger(), "归位中... 当前 M1: %.2f rad, M2: %.2f rad", current_m1, current_m2);
        }
    }

    // 4. 结果汇报
    if (homing_success) {
        // 假设花了一秒半到位，就只会等一秒半！
        RCLCPP_INFO(this->get_logger(), "🌟 归位完美成功！耗时: %.1f 秒，启动核心控制循环...", waited_ms / 1000.0f);
    } else {
        RCLCPP_WARN(this->get_logger(), "⚠️ 归位超时 (10秒)！机械臂可能被异物卡住，强行启动核心控制循环...");
    }

    // 5. 启动控制循环 (100Hz)
    last_update_time_ = this->now();
    control_timer_ = this->create_wall_timer(10ms, std::bind(&DuctArmNode::control_loop, this));
}

DuctArmNode::~DuctArmNode() {
    RCLCPP_WARN(this->get_logger(), "=== 触发析构：执行安全下电程序 ===");
    
    if (control_timer_) control_timer_->cancel();

    if (acme_m_) {
        acme_m_->move_down(); // 先复位到安全位置
        std::this_thread::sleep_for(2000ms); // 等待动作完成
        acme_m_->disable();
        acme_m_->reset_mode_change(); 
    }

    if (dm_ctrl_) {
        dm_ctrl_->disable(*m1_);
        dm_ctrl_->disable(*m2_);
    }
    
    std::this_thread::sleep_for(100ms); 
    if (can_manager_) can_manager_->stop();
}

void DuctArmNode::control_loop() {
    // 1. 计算 dt
    auto now = this->now();
    float dt = (now - last_update_time_).seconds();
    if (dt <= 0.0f) dt = 0.01f;
    last_update_time_ = now;

    // 2. 索要与刷新硬件数据
    dm_ctrl_->refresh_motor_status(*m1_);
    dm_ctrl_->refresh_motor_status(*m2_);
    acme_m_->enable(); // 根据原代码逻辑，当作心跳/查询发送

    // 同步到状态黑板
    arm_ctx_->updateActualJoint(0, m1_->Get_Position(), m1_->Get_Velocity(), m1_->Get_tau());
    arm_ctx_->updateActualJoint(1, m2_->Get_Position(), m2_->Get_Velocity(), m2_->Get_tau());
    arm_ctx_->updateActualJoint(2, acme_m_->Get_Position(), acme_m_->Get_Velocity(), acme_m_->Get_Current());

    auto cmd = sys_ctx_->getCommand();
    auto chassis = sys_ctx_->getChassis();

    // =========================================================
    // 🌟 统一提取底盘的掉头信号
    // =========================================================
    bool is_u_turning = (chassis.car_operation_mode == 5 && chassis.is_turning);

    // 3. 🌟 核心模式路由
    if (cmd.is_auto_mode) {
        if (current_mode_ != SystemMode::AUTO) {
            RCLCPP_INFO(this->get_logger(), "[Mode Switch] 切换到自动模式...");
            auto_ctrl_->init(*sys_ctx_);
            dm_ctrl_->control_pos_force(*m1_, M1_ZERO_POS, 0.2f*100.0f, 0.04f*10000.0f);
            dm_ctrl_->control_pos_force(*m2_, M2_ZERO_POS, 0.2f*100.0f, 0.05f*10000.0f);
            current_mode_ = SystemMode::AUTO;
        }
        auto_ctrl_->process(dt, *sys_ctx_, *arm_ctx_, *dm_ctrl_, *m1_, *m2_, *acme_m_);
    } else {
        // --------------------------------------------------
        // 【手动模式 (包含被掉头强制接管)】
        // --------------------------------------------------
        if (is_u_turning) {
            // 🌟 核心：发生掉头，直接“外包”给自动大脑处理！
            if (current_mode_ != SystemMode::U_TURN_OVERRIDE) {
                RCLCPP_INFO(this->get_logger(), "[Mode Switch] 手动模式被底盘掉头强行接管！交由自动大脑处理避险...");
                current_mode_ = SystemMode::U_TURN_OVERRIDE;
                
                // 唤醒自动大脑，让它重置状态为 IDLE
                auto_ctrl_->init(*sys_ctx_); 
            }
            
            // 临时借用 AutoController。
            // 它的 evaluate_next_state 会瞬间侦测到 is_u_turning，
            // 自动从 IDLE -> PREPARING_U_TURN -> U_TURNING 完美执行全套 IMU 补偿！
            auto_ctrl_->process(dt, *sys_ctx_, *arm_ctx_, *dm_ctrl_, *m1_, *m2_, *acme_m_);
        } 
        else {
            // 🌟 正常手动驾驶，或掉头刚刚结束！
            if (current_mode_ != SystemMode::MANUAL) {
                RCLCPP_INFO(this->get_logger(), "[Mode Switch] 切换到手动控制...");
                current_mode_ = SystemMode::MANUAL;
                
                // 🌟 这里的 init 是神来之笔：
                // 当 AutoController 掉完头后，机械臂停在 180 度。
                // 此时切回 Manual，manual_ctrl_->init() 会读取这真实的 180 度物理坐标，
                // 并把它赋值给内部的 PV 目标位置，实现毫无抽搐的“无缝衔接”！
                manual_ctrl_->init(*sys_ctx_, *arm_ctx_, *dm_ctrl_, *m1_, *m2_);
            }
            // 纯粹的手动摇杆执行逻辑
            manual_ctrl_->process(dt, *sys_ctx_, *arm_ctx_, *dm_ctrl_, *m1_, *m2_, *acme_m_);
        }
    }

    // 4. 定时发布ROS消息
    communicator_->publish_100Hz_states();
    if (++loop_counter_50hz_ >= 2) {
        communicator_->publish_50Hz_states();
        loop_counter_50hz_ = 0;
    }
}

// ==========================================================
// Main 函数：程序的入口
// ==========================================================
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DuctArmNode>();
    rclcpp::spin(node); 
    rclcpp::shutdown();
    return 0;
}