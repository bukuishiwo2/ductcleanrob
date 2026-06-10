#include "hardware/canbus_manager.hpp"
#include <iostream>
#include <iomanip>
#include <chrono>

// 1. 创建一个“假电机”，专门用来测试接收与路由
class DummyMotor : public MotorBase {
private:
    std::string name_;
public:
    DummyMotor(const std::string& name) : name_(name) {}

    // 必须实现的接口：管家收到数据后会调用这个
    void parseFeedback(const std::array<uint8_t, 8>& data) override {
        std::cout << "[" << name_ << " 收到路由数据] ";
        for (int i = 0; i < 8; ++i) {
            // 打印出 16 进制的字节
            std::cout << std::hex << std::uppercase << std::setw(2) << std::setfill('0') 
                      << (int)data[i] << " ";
        }
        std::cout << std::dec << std::endl; // 恢复十进制
    }
};

int main(int argc, char** argv) {
    std::cout << "--- CanBusManager 独立测试启动 ---" << std::endl;

    // 2. 实例化管家，连接到我们刚刚创建的虚拟 CAN: vcan0
    CanBusManager manager("vcan0");

    // 3. 实例化两个假电机
    DummyMotor mock_m1("达妙电机M1");
    DummyMotor mock_acme("中空电机");

    // 4. 注册到管家：规定收到 0x03 给 M1，收到 0x01 给 中空电机
    manager.registerMotor(0x03, &mock_m1);
    manager.registerMotor(0x01, &mock_acme);

    // 5. 启动后台接收线程
    manager.start();

    // 6. 测试发送功能：在主线程每隔 2 秒发送一帧数据
    std::array<uint8_t, 8> test_data = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x11, 0x22};
    
    while (true) {
        std::cout << "[主线程] 正在发送测试帧..." << std::endl;
        bool success = manager.sendCanMessage(0x100, test_data);
        if (!success) {
            std::cerr << "发送失败！" << std::endl;
        }
        std::this_thread::sleep_for(std::chrono::seconds(2));
    }

    return 0;
}