#include "hardware/canbus_manager.hpp"
#include "can_msgs/msg/frame.hpp"
#include <iostream>
#include <algorithm> // 用于 std::copy

using namespace drivers::socketcan;
using namespace std::chrono_literals;

// --------------------------------------------------------
// 构造函数
// --------------------------------------------------------
CanBusManager::CanBusManager(const std::string& interface_name) {
    // 实例化底层的套接字，关闭 CAN_FD，设置默认格式
    can_sender_ = std::make_shared<SocketCanSender>(
        interface_name, 
        false, 
        CanId(0x7FF, 0, FrameType::DATA, StandardFrame_{})
    );
    
    can_receiver_ = std::make_shared<SocketCanReceiver>(interface_name, false);
}

// --------------------------------------------------------
// 析构函数
// --------------------------------------------------------
CanBusManager::~CanBusManager() {
    stop();
}

// --------------------------------------------------------
// 启动接收线程
// --------------------------------------------------------
void CanBusManager::start() {
    if (!is_running_) {
        is_running_ = true;
        receive_thread_ = std::thread(&CanBusManager::receiveLoop, this);
        std::cout << "[CanBusManager] 后台接收线程已启动。" << std::endl;
    }
}

// --------------------------------------------------------
// 停止接收线程
// --------------------------------------------------------
void CanBusManager::stop() {
    if (is_running_) {
        is_running_ = false;
        if (receive_thread_.joinable()) {
            receive_thread_.join();
            std::cout << "[CanBusManager] 后台接收线程已安全停止。" << std::endl;
        }
    }
}

// --------------------------------------------------------
// 注册电机到路由表
// --------------------------------------------------------
void CanBusManager::registerMotor(uint32_t expected_feedback_id, MotorBase* motor) {
    if (motor != nullptr) {
        motor_registry_[expected_feedback_id] = motor;
    }
}

// --------------------------------------------------------
// 统一发送接口 (线程安全)
// --------------------------------------------------------
bool CanBusManager::sendCanMessage(uint32_t id, const std::array<uint8_t, 8>& data) {
    // 组装底层的 C 数组
    uint8_t raw_data[8];
    std::copy(data.begin(), data.end(), std::begin(raw_data));

    // 加上互斥锁，保护 can_sender_ 不被并发抢占
    std::lock_guard<std::mutex> lock(tx_mutex_);
    try {
        can_sender_->send(
            raw_data, 
            CanId(id, 0, FrameType::DATA, StandardFrame_{}), 
            20ms // 发送超时时间
        );
        return true;
    } 
    catch (const std::exception& e) {
        std::cerr << "[CanBusManager] 发送失败 ID: 0x" << std::hex << id 
                  << " 错误: " << e.what() << std::endl;
        return false;
    }
}

// 【新增】：专门用于发送扩展帧的接口
bool CanBusManager::sendExtendedCanMessage(uint32_t id, const std::array<uint8_t, 8>& data) {
    uint8_t raw_data[8];
    std::copy(data.begin(), data.end(), std::begin(raw_data));

    std::lock_guard<std::mutex> lock(tx_mutex_);
    try {
        // 注意这里使用的是 ExtendedFrame_{}
        can_sender_->send(raw_data, CanId(id, 0, FrameType::DATA, ExtendedFrame_{}), 20ms);
        return true;
    } 
    catch (const std::exception& e) {
        std::cerr << "[CanBusManager] 扩展帧发送失败 ID: 0x" << std::hex << id << std::endl;
        return false;
    }
}

// --------------------------------------------------------
// 后台死循环：接收与路由派发
// --------------------------------------------------------
void CanBusManager::receiveLoop() {
    uint8_t data_buf[8]; // 用于暂存接收到的纯数据

    while (is_running_) {
        try {
            // 1. 阻塞等待接收数据 (设置 10ms 超时，方便及时响应 stop 命令退出线程)
            CanId can_id_recv = can_receiver_->receive(data_buf, 10ms);
            
            uint32_t recv_id = can_id_recv.get();
            if (recv_id == 0) {
                continue; // 没收到有效数据或超时，继续下一次循环
            }

            // 2. 路由派发：查通讯录
            auto it = motor_registry_.find(recv_id);
            if (it != motor_registry_.end()) {
                // 3. 找到了对应的电机，将 C 数组转为 std::array
                std::array<uint8_t, 8> safe_data_arr;
                std::copy(std::begin(data_buf), std::end(data_buf), safe_data_arr.begin());
                
                // 4. 将纯数据扔给对应的电机，让它自己去解包 (调用多态)
                it->second->parseFeedback(safe_data_arr);
            } 
        } 
        catch (const SocketCanTimeout& e) {
            // 正常的超时抛出，不影响运行，忽略即可
        }
        catch (const std::exception& e) {
            // 其他底层异常
            std::cerr << "[CanBusManager] 接收循环发生异常: " << e.what() << std::endl;
        }
    }
}