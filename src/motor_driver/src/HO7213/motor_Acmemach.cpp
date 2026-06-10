#include "motor_driver/Acmemach.hpp"

Acmemach_motor::Acmemach_motor(uint8_t motor_canid)
{
    // Master_CAN_ID = master_id; 

	// auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
	// can_msg_pub_ = this->create_publisher<can_msgs::msg::Frame>(pub_topic, qos);

    // can_init();

    // motor_init(motor_canid);

    // can_receiver_ = std::make_shared<SocketCanReceiver>(
    //     "can0",
    //     // 是否使用高速CAN
    //     false
    // );

    // 启动接收线程
    //receive_thread_ = std::thread(&Acmemach_motor::motor_parameters_analysis, this);

    /*timer_ = this->create_wall_timer(
        500ms,
        [this]() {
            //this->refresh_motor_status(M1);
            //this->control_cmd(0x01, 0xFC);
            printf("hello, world........for test.....\n");
        }
    );*/
}

Acmemach_motor::~Acmemach_motor() {
    // motor_disable(acme_motor_id);
}

// void Acmemach_motor::can_init()
// {
//     // RCLCPP_INFO(this->get_logger(), "Initializing CAN sender and receiver...");
//     std::cout << "[INFO] Initializing CAN sender and receiver..." << std::endl;
//     can_sender_ = std::make_shared<SocketCanSender>(
//         "can1",     // can接口
//         false,      // 启用can_fd
//         CanId(      // 默认配置
//             0x7FF,  // 默认ID
//             0,      // 时间戳，0表示立即发送
//             FrameType::DATA,        // 数据帧、遥控帧、错误帧
//             StandardFrame_{})       // 标准格式、扩展格式
//     );

//     can_receiver_ = std::make_shared<SocketCanReceiver>(
//         "can1",     // CAN 接口
//         false       // 是否启用 CAN FD
//     );

//     // timer_sender_ = this->create_wall_timer(1s, std::bind(&Motor_Control::TimerCallback_Can_Sender, this));
//     // timer_receiver_ = this->create_wall_timer(100ms, std::bind(&Motor_Control::TimerCallback_pollCan, this));
// }

void Acmemach_motor::control_cmd(uint8_t CAN_id, uint8_t cmd, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender)
{
    std::array<uint8_t, 8> data_buf = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, cmd};

    // Acmemach_motor_frame.header.frame_id = "Acmemach_motor";
    // Acmemach_motor_frame.header.stamp = this->now();
    // Acmemach_motor_frame.is_extended = false;
    // Acmemach_motor_frame.is_rtr = false;
    // Acmemach_motor_frame.is_error = false;
    // Acmemach_motor_frame.dlc = 8;
    // Acmemach_motor_frame.id = CAN_id;

    // Acmemach_motor_frame.data = data_buf;
    
    // can_msg_pub_->publish(std::move(Acmemach_motor_frame));
    can_sender->send(data_buf, CanId(CAN_id, 0, FrameType::DATA, StandardFrame_{}), 20ms);
    // can_sender->send(data_buf, CanId(CAN_id, 0, FrameType::DATA, ExtendedFrame_{}), 20ms);
}

void Acmemach_motor::control_mode_change(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender)
{
    // control_cmd(CAN_id, mode, can_sender);
    std::array<uint8_t, 8> data_buf = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    can_sender->send(data_buf, CanId(CAN_id, 0, FrameType::DATA, ExtendedFrame_{}), 20ms);
    usleep(1000);
}

void Acmemach_motor::reset_mode_change(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender)
{
    // control_cmd(CAN_id, mode, can_sender);
    std::array<uint8_t, 8> data_buf = {0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    can_sender->send(data_buf, CanId(CAN_id, 0, FrameType::DATA, ExtendedFrame_{}), 20ms);
    usleep(1000);
}

void Acmemach_motor::Set_mode(uint8_t CAN_id, uint16_t mode, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender)
{
    control_cmd(CAN_id, mode, can_sender);
    usleep(1000);
}

void Acmemach_motor::Set_ZeroPos(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender)
{
    control_cmd(CAN_id, set_zero_pos_cmd, can_sender);
    usleep(1000);
}

void Acmemach_motor::motor_enable(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender)
{
    control_cmd(CAN_id, motor_enable_cmd, can_sender);
    usleep(1000);
}

void Acmemach_motor::motor_disable(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender)
{
    control_cmd(CAN_id, motor_disable_cmd, can_sender);
    usleep(1000);
}

void Acmemach_motor::motor_init(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender)
{
    // cansend can1 00000001#0000000000000000
    // Use extended frames to switch modes to extend the CAN control mode, but still use the standard format to control motor movement
    // control_mode_change(CAN_id, can_sender);
    motor_disable(CAN_id, can_sender);
    Set_mode(CAN_id, pos_spe_tor_control_mode, can_sender);
    // Set_ZeroPos(CAN_id, can_sender);
    // motor_enable(CAN_id, can_sender);
    // // A7 A9 ---> 42921
    // // A7 01 ---> 42785
    // // A7 8E ---> 42862
    // float pos = (42862 - 32768)*360/32768;
    // motor_control(acme_motor_id, pos, 1.0, 1.0, 100, 20, can_sender);
    control_mode_change(CAN_id, can_sender);
}

void Acmemach_motor::motor_control(uint8_t CAN_id, float pos, float vel, float tor, uint16_t kp, uint16_t kd, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender)
{
    std::array<uint8_t, 8> data_buf = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    // Acmemach_motor_frame.header.frame_id = "Acmemach_motor";
    // Acmemach_motor_frame.header.stamp = this->now();
    // Acmemach_motor_frame.is_extended = false;
    // Acmemach_motor_frame.is_rtr = false;
    // Acmemach_motor_frame.is_error = false;
    // Acmemach_motor_frame.dlc = 8;
    // Acmemach_motor_frame.id = CAN_id;

    set_position = pos/(Pos_max*360)*Pos_offset + Pos_offset;
    set_speed = (vel/Spe_max)*Spe_offset + Spe_offset;
    set_torque = (tor/Cur_max)*Cur_offset + Cur_offset;

    data_buf[0] = set_position >> 8;
    data_buf[1] = set_position & 0xFF;
    data_buf[2] = set_speed >> 4;
    data_buf[3] = ((set_speed & 0xF) << 4) + (kp >> 8);
    data_buf[4] = kp & 0xFF;
    data_buf[5] = kd >> 4;
    data_buf[6] = ((kd & 0xF)<<4) + (set_torque >> 8);
    data_buf[7] = set_torque & 0xFF;

    // Acmemach_motor_frame.data = data_buf;
    // can_msg_pub_->publish(std::move(Acmemach_motor_frame));
    can_sender->send(data_buf, CanId(CAN_id, 0, FrameType::DATA, StandardFrame_{}), 20ms);
    // can_sender->send(data_buf, CanId(CAN_id, 0, FrameType::DATA, ExtendedFrame_{}), 20ms);
}

// void Acmemach_motor::motor_parameters_analysis(std::shared_ptr<drivers::socketcan::SocketCanReceiver> can_receiver)
// {
//     //while (rclcpp::ok()) {
//     //motor_enable(motor_id);
//     // try {
//     //     can_id_ = can_receiver_->receive(can_data_frame, 5ms);

//     //     // RCLCPP_INFO(this->get_logger(), "Received CAN frame data:");
//     //     // RCLCPP_INFO(
//     //     //     this->get_logger(),
//     //     //     "ID: %d, Extended: %s, Frame Type: %d, Data Length: %u",
//     //     //     can_id_.get(), 
//     //     //     can_id_.is_extended() ? "yes" : "no", 
//     //     //     static_cast<int>(can_id_.frame_type()),
//     //     //     can_id_.length()
//     //     // );
//     //     std::cout << "[INFO] Received CAN frame data:" << std::endl; 
//     //     std::cout << "ID: " << can_id_.get()
//     //       << ", Extended: " << (can_id_.is_extended() ? "yes" : "no")
//     //       << ", Frame Type: " << static_cast<int>(can_id_.frame_type())
//     //       << ", Data Length: " << can_id_.length()
//     //       << std::endl;

//     //     std::ostringstream oss;
//     //     for (uint32_t i = 0; i < can_id_.length(); i++) {
//     //         oss << " 0x" << std::hex << static_cast<int>(can_data_frame[i]);
//     //     }
//     //     // RCLCPP_INFO(this->get_logger(), "Data Bytes:%s", oss.str().c_str());
//     //     std::cout << "Data Bytes:" << oss.str() << std::endl;

//     //     motor_position=(can_data_frame[1]<<8) + can_data_frame[2];
//     //     motor_velocity= (int16_t)(((can_data_frame[3]&0xFF)<<4) + ((can_data_frame[4]&0xF0)>>4)) - 2048;
//     //     motor_current = (int16_t)(((can_data_frame [4]&0x0F)<<8) + can_data_frame[5]) - 2048;

//     //     std::cout << "motor_Acmemach --- POS: " << motor_position
//     //                   << " VEL: " << motor_velocity
//     //                   << " CUR: " << motor_current << std::endl;
//     // }
//     // catch (const SocketCanTimeout& e) {
//     //     // RCLCPP_DEBUG(this->get_logger(), "timeout");
//     //     std::cout << "[DEBUG] timeout" << std::endl;
//     // }
//     // catch (const std::exception& e) {
//     //     // RCLCPP_ERROR(this->get_logger(), "rece err: %s", e.what());
//     //     std::cerr << "[ERROR] rece err: " << e.what() << std::endl;
//     // }
//     // //usleep(1000000);
//     // //}
//     try {
//         can_id_ = can_receiver->receive(can_data_frame, 5ms);

//         // std::cout << "[INFO] Received CAN frame data:" << std::endl; 
//         // std::cout << "ID: " << std::hex << can_id_.get()
//         //   << ", Extended: " << (can_id_.is_extended() ? "yes" : "no")
//         //   << ", Frame Type: " << static_cast<int>(can_id_.frame_type())
//         //   << ", Data Length: " << std::dec << can_id_.length()
//         //   << std::endl;

//         // -----------------------------
//         // ID 和数据长度检查
//         // -----------------------------
//         if (can_id_.get() != 0x64) {
//             std::cout << "[WARN] Ignored frame with unexpected ID: 0x" 
//                       << std::hex << can_id_.get() << std::dec << std::endl;
//             return; // 不处理
//         }

//         if (can_id_.length() != 6) {
//             std::cerr << "[ERROR] Unexpected data length: " 
//                       << can_id_.length() << " (expected 6)" << std::endl;
//             return; // 不处理
//         }

//         // 打印数据
//         std::ostringstream oss;
//         for (uint32_t i = 0; i < can_id_.length(); i++) {
//             oss << " 0x" << std::hex << static_cast<int>(can_data_frame[i]);
//         }
//         std::cout << "Data Bytes:" << oss.str() << std::endl;

//         // -----------------------------
//         // 解析电机数据
//         // -----------------------------
//         motor_position = (can_data_frame[1] << 8) + can_data_frame[2];
//         motor_velocity = static_cast<int16_t>(
//                             ((can_data_frame[3] & 0xFF) << 4) 
//                           + ((can_data_frame[4] & 0xF0) >> 4)
//                          ) - 2048;
//         motor_current  = static_cast<int16_t>(
//                             ((can_data_frame[4] & 0x0F) << 8) 
//                           + can_data_frame[5]
//                          ) - 2048;

//         std::cout << "motor_Acmemach --- POS: " << motor_position
//                   << " VEL: " << motor_velocity
//                   << " CUR: " << motor_current << std::endl;
//     }
//     catch (const SocketCanTimeout& e) {
//         std::cout << "[DEBUG] timeout" << std::endl;
//     }
//     catch (const std::exception& e) {
//         std::cerr << "[ERROR] rece err: " << e.what() << std::endl;
//     }
// }


void Acmemach_motor::motor_parameters_analysis(float &pos, uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender, std::shared_ptr<drivers::socketcan::SocketCanReceiver> can_receiver)
{
    motor_enable(CAN_id, can_sender);
    bool message_found = false;
    // 使用 std::chrono 来实现精准的超时控制
    auto start_time = std::chrono::steady_clock::now();
    auto timeout = std::chrono::milliseconds(20);
    // std::cout << "[DEBUG] Starting to search for frame 0x64..." << std::endl;

    // 在超时时间内持续循环
    while (std::chrono::steady_clock::now() - start_time < timeout) {
        try {
            // 尝试接收一条消息，这里的超时时间设置得很短（甚至可以是0），
            // 相当于“非阻塞”地检查一下有没有新消息。
            can_id_ = can_receiver->receive(can_data_frame, std::chrono::milliseconds(1));

            // std::cerr << "[DEBUG] Polled. got frame id=0x" << std::hex << can_id_.get() << std::dec << std::endl;

            if (can_id_.get() == 0x64) {
                // std::cout << "[INFO] Found expected frame with ID: 0x64" << std::endl;
                message_found = true;
                break;
            } else {
                // 如果不是，打印一条忽略信息（可选），然后继续下一次循环
                // std::cout << "[WARN] Ignored frame with unexpected ID: 0x" 
                //           << std::hex << can_id_.get() << std::dec << std::endl;
            }

        } catch (const drivers::socketcan::SocketCanTimeout&) {
            // 这不是错误！这只是意味着在1ms内没有收到任何消息，缓冲区是空的。
            // 我们需要继续循环，直到找到目标或总超时。
            // 为了防止CPU 100%空转，可以加一个非常短暂的休眠。
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        } catch (const std::exception& e) {
            // std::cerr << "[ERROR] receive error during search: " << e.what() << std::endl;
            return; 
        }
    }

    // try {
    //     std::cout << "[DEBUG] Acmemach_motor::motor_parameters_analysis" << std::endl;
    //     can_id_ = can_receiver->receive(can_data_frame, 20ms);
    //     std::cerr << "DEBUG: recv the data ing......" << std::endl;
    //     std::cerr << "[WARN] got frame id=0x" 
    //       << std::hex << can_id_.get() << std::dec 
    //       << " (expected 0x64)" << std::endl;


    //     if (can_id_.get() != 0x64) {
    //         // std::cout << "[WARN] Ignored frame with unexpected ID: 0x" 
    //         //           << std::hex << can_id_.get() << std::dec << std::endl;
    //         return; 
    //     }

    //     // if (can_id_.length() != 8) {
    //     //     std::cerr << "[ERROR] Unexpected data length: " 
    //     //               << can_id_.length() << " (expected 8)" << std::endl;
    //     //     return; 
    //     // }

        // std::cerr << "DEBUG: will print data" << std::endl;
        // std::ostringstream oss;
        // for (uint32_t i = 0; i < 8; i++) {
        //     oss << " 0x" << std::hex << static_cast<int>(can_data_frame[i]);
        // }
        // std::cerr << "Data Bytes:" << oss.str() << std::endl;
        // std::cerr << "DEBUG: print data finish." << std::endl;

        motor_position = static_cast<int32_t>((can_data_frame[6] << 24) + (can_data_frame[7] << 16) + (can_data_frame[1] << 8) + can_data_frame[2]);
        motor_velocity = static_cast<int16_t>(
                            ((can_data_frame[3] & 0xFF) << 4) 
                          + ((can_data_frame[4] & 0xF0) >> 4)
                         ) - 2048;
        motor_current  = static_cast<int16_t>(
                            ((can_data_frame[4] & 0x0F) << 8) 
                          + can_data_frame[5]
                         ) - 2048;

        pos = (motor_position % TWO_POW_20) * 360.0 / TWO_POW_20; // 1048576 = 2^20

        // std::cerr << "motor_Acmemach --- POS: " << pos
        //           << " VEL: " << motor_velocity
        //           << " CUR: " << motor_current << std::endl;
    // }
    // catch (const SocketCanTimeout& e) {
    //     std::cout << "[DEBUG] timeout" << std::endl;
    // }
    // catch (const std::exception& e) {
    //     std::cerr << "[ERROR] rece err: " << e.what() << std::endl;
    // }
}

int32_t Acmemach_motor::motor_parameters_analysis_abs_pos(uint8_t CAN_id, std::shared_ptr<drivers::socketcan::SocketCanSender> can_sender, std::shared_ptr<drivers::socketcan::SocketCanReceiver> can_receiver)
{
    motor_enable(CAN_id, can_sender);
    bool message_found = false;
    auto start_time = std::chrono::steady_clock::now();
    auto timeout = std::chrono::milliseconds(50);

    while (std::chrono::steady_clock::now() - start_time < timeout) {
        try {
            can_id_ = can_receiver->receive(can_data_frame, std::chrono::milliseconds(1));

            if (can_id_.get() == 0x64) {
                message_found = true;
                break;
            } else {
            }

        } catch (const drivers::socketcan::SocketCanTimeout&) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        } catch (const std::exception& e) {
            return 0;
        }
    }

    motor_position = static_cast<int32_t>((can_data_frame[6] << 24) + (can_data_frame[7] << 16) + (can_data_frame[1] << 8) + can_data_frame[2]);
    return motor_position;
}