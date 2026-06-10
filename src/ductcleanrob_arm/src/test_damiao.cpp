#include <iostream>
#include <memory>
#include <chrono>
#include <thread>
#include "hardware/canbus_manager.hpp"
#include "hardware/motor_damiao.hpp"

using namespace std::chrono_literals;

int main() {
    std::cout << "=== 达妙电机 SocketCAN 架构独立测试 ===" << std::endl;

    // 1. 初始化 CAN 管家，连接到虚拟网卡 vcan0
    auto can_manager = std::make_shared<CanBusManager>("can1");

    // 2. 包装发送回调函数
    CanSendCallback send_cb = [&can_manager](uint32_t id, const std::array<uint8_t, 8>& data) {
        return can_manager->sendCanMessage(id, data);
    };

    // 3. 实例化你的电机对象 (数据层)
    // 参数: 型号, Slave_id(电机ID, 比如0x11), Master_id(主机ID, 比如0x64)
    damiao::Motor M1(damiao::DM10010L, 0x03, 0x13);
    damiao::Motor M2(damiao::DM10010L, 0x02, 0x12);

    // 4. 实例化控制对象 (控制层)
    auto dm_control = std::make_shared<damiao::Motor_Control>(send_cb);
    dm_control->addMotor(&M1); // 加入控制管理
    dm_control->addMotor(&M2); // 加入控制管理

    // 5. 【极其关键】将电机注册给管家，建立接收路由字典
    can_manager->registerMotor(M1.GetSlaveId(), &M1);
    can_manager->registerMotor(M1.GetMasterId(), &M1);
    can_manager->registerMotor(M2.GetSlaveId(), &M2);
    can_manager->registerMotor(M2.GetMasterId(), &M2);

    // 6. 启动后台纯硬件接收线程
    can_manager->start();
    std::this_thread::sleep_for(500ms); // 等待管家线程稳定

    std::cout << "[1] 正在切换控制模式并使能电机..." << std::endl;
    // 确保电机处于力位混合模式 (根据你的旧代码习惯，这一步很关键)
    if(dm_control->switchControlMode(M1, damiao::POS_FORCE_MODE) && dm_control->switchControlMode(M2, damiao::POS_FORCE_MODE)) {
        std::cout << "    控制模式切换成功！" << std::endl;
    } else {
        std::cerr << "    控制模式切换失败！请检查连接和电机状态。" << std::endl;
        return -1;
    }

    // 7. 发送一条测试指令 (比如：使能电机)
    std::cout << "[主线程] 正在发送使能指令 (Enable)..." << std::endl;
    dm_control->enable(M1);
    dm_control->enable(M2);
    std::this_thread::sleep_for(1s); // 给电机一点时间上电响应

    float start_pos_m1 = M1.Get_Position();
    float start_pos_m2 = M2.Get_Position();
    std::cout << "[2] M1 初始位置: " << start_pos_m1 << " rad" << std::endl;
    std::cout << "    M2 初始位置: " << start_pos_m2 << " rad" << std::endl;

    dm_control->control_pos_force(M1, 0.0, 0.2*100, 0.01*10000);
    dm_control->control_pos_force(M2, 0.0, 0.2*100, 0.03*10000);


    // 8. 循环读取电机状态，验证解析是否成功
    while (true) {
        dm_control->refresh_motor_status(M1);
        dm_control->refresh_motor_status(M2);
        std::cout << "[状态读取] 位置: " << M1.Get_Position() 
                  << " 速度: " << M1.Get_Velocity() 
                  << " 力矩: " << M1.Get_tau() << std::endl;

        std::cout << "             位置: " << M2.Get_Position() 
                  << " 速度: " << M2.Get_Velocity() 
                  << " 力矩: " << M2.Get_tau() << std::endl;
        
        std::this_thread::sleep_for(2s); // 每两秒打印一次
    }

    return 0;
}