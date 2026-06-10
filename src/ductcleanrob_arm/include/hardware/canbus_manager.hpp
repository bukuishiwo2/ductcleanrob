#pragma once

#include <unordered_map>
#include <memory>
#include <thread>
#include <atomic>
#include <mutex>
#include <array>
#include <functional>
#include <string>

// 引入你系统中的 SocketCAN 相关库
#include "ros2_socketcan/socket_can_common.hpp"
#include "ros2_socketcan/socket_can_sender.hpp"
#include "ros2_socketcan/socket_can_receiver.hpp"

// ============================================================================
// 1. 定义纯虚基类 (万能接口)，所有电机必须继承它
// ============================================================================
class MotorBase {
public:
    virtual ~MotorBase() = default;
    virtual void parseFeedback(const std::array<uint8_t, 8>& data) = 0;
};

// 定义标准的回调函数类型
using CanSendCallback = std::function<bool(uint32_t id, const std::array<uint8_t, 8>& data)>;

// ============================================================================
// 2. 核心类：CAN 总线管家
// ============================================================================
class CanBusManager {
private:
    // 底层 SocketCAN 独占指针
    std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender_;
    std::shared_ptr<drivers::socketcan::SocketCanReceiver> can_receiver_;

    // 路由表：“通讯录”
    std::unordered_map<uint32_t, MotorBase*> motor_registry_;

    // 后台接收线程与控制标志
    std::thread receive_thread_;
    std::atomic<bool> is_running_{false};

    // 发送互斥锁
    std::mutex tx_mutex_;

    // 内部后台循环函数
    void receiveLoop();

public:
    // 构造与析构
    CanBusManager(const std::string& interface_name = "can1");
    ~CanBusManager();

    // 禁用拷贝构造和赋值操作（管家只能有一个）
    CanBusManager(const CanBusManager&) = delete;
    CanBusManager& operator=(const CanBusManager&) = delete;

    // 生命周期控制
    void start();
    void stop();

    // 注册电机设备
    void registerMotor(uint32_t expected_feedback_id, MotorBase* motor);

    // 统一发送接口
    bool sendCanMessage(uint32_t id, const std::array<uint8_t, 8>& data);
    // 【新增】：专门用于发送扩展帧的接口
    bool sendExtendedCanMessage(uint32_t id, const std::array<uint8_t, 8>& data);
};