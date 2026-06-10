#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int8.hpp" 
#include <string>
#include <cstring>
#include <cerrno>
#include <cstdlib> 
#include <thread>  
#include <chrono>  

// SocketCAN 必要的头文件
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>

class MotorControlNode : public rclcpp::Node
{
public:
  MotorControlNode() : Node("tj_motor_control_node"), socket_fd_(-1), last_cmd_(-1), is_first_cmd_(true)
  {
    // 1. 声明参数：默认使用 can1，站号(ID)为 4
    this->declare_parameter<std::string>("can_interface", "can1");  
    this->declare_parameter<int>("device_addr", 4); 

    this->get_parameter("can_interface", can_interface_);
    this->get_parameter("device_addr", device_addr_);

    // 2. 初始化 SocketCAN (直接绑定现有的 CAN 接口)
    if (!init_can()) {
      RCLCPP_FATAL(this->get_logger(), "SocketCAN 初始化失败! 请确认 %s 已在系统中启动。节点退出。", can_interface_.c_str());
      rclcpp::shutdown();
      return;
    }

    // 3. 订阅话题：对齐到 roller_brush_motor_control
    cmd_sub_ = this->create_subscription<std_msgs::msg::Int8>(
      "roller_brush_motor_control", 10, std::bind(&MotorControlNode::cmd_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "=== 节点启动成功 | 接口: %s | ID: %d ===", 
                can_interface_.c_str(), device_addr_);
    RCLCPP_INFO(this->get_logger(), "控制模式：0-停止, 1-正转, 2-反转");
  }

  ~MotorControlNode()
  {
    if (socket_fd_ >= 0) {
      send_can_cmd("安全停止", 0x00); 
      close(socket_fd_);
    }
  }

private:
  bool init_can()
  {
    struct sockaddr_can addr;
    struct ifreq ifr;

    if ((socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) return false;

    strcpy(ifr.ifr_name, can_interface_.c_str());
    if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) return false;

    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    return (bind(socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) >= 0);
  }

  void send_can_cmd(const std::string& cmd_name, uint8_t data_hex)
  {
    struct can_frame frame;
    frame.can_id = 0x000 + device_addr_;
    frame.can_dlc = 1;
    frame.data[0] = data_hex;

    if (write(socket_fd_, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame)) {
      RCLCPP_ERROR(this->get_logger(), "CAN 发送失败: %s", strerror(errno));
    } else {
      RCLCPP_INFO(this->get_logger(), "发送成功 | 动作: %s | ID: 0x%03X | 数据: 0x%02X", 
                  cmd_name.c_str(), frame.can_id, frame.data[0]);
    }
  }

  void cmd_callback(const std_msgs::msg::Int8::SharedPtr msg)
  {
    if (socket_fd_ < 0) return;

    int8_t current_cmd = msg->data;

    // 只有在【指令改变】时才执行动作，过滤重复指令
    if (is_first_cmd_ || (current_cmd != last_cmd_)) {
      
      // 1-正转与 2-反转 之间直接切换时的保护逻辑
      if (!is_first_cmd_ && current_cmd != 0 && last_cmd_ != 0) {
        RCLCPP_WARN(this->get_logger(), "检测到正反转直接切换：执行强制制动保护...");
        send_can_cmd("制动中继", 0x00);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      
      uint8_t data = 0x00;
      std::string name = "";

      switch (current_cmd) {
        case 1:
          data = 0x01; // 正转数据位
          name = "正转";
          break;
        case 2:
          data = 0x02; // 反转数据位
          name = "反转";
          break;
        case 0:
        default:
          data = 0x00; // 停止数据位
          name = "停止";
          break;
      }
      
      send_can_cmd(name, data);

      is_first_cmd_ = false; 
      last_cmd_ = current_cmd;
    }
  }

  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr cmd_sub_;  
  int socket_fd_;
  std::string can_interface_;
  int device_addr_;
  int8_t last_cmd_;
  bool is_first_cmd_;
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotorControlNode>());
  rclcpp::shutdown();
  return 0;
}