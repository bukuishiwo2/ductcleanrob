#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#define local_ip    "192.168.144.33"
#define local_port  9880

#define ptz_ip      "192.168.144.25"
#define ptz_port    37260

#define UniRC_7pro_ip   "192.168.144.20"
#define UniRC_7pro_port 19856

class PtzNode : public rclcpp::Node
{
public:
    PtzNode() : Node("ptz")
    {
        RCLCPP_INFO(this->get_logger(), "PtzNode initialized");

        remote_ip_ptz = ptz_ip;  
        remote_port_ptz = ptz_port;
        remote_ip_UniRC_7 = UniRC_7pro_ip;  
        remote_port_UniRC_7 = UniRC_7pro_port;
        local_port_ = local_port;

        init_udp_socket();

        auto qos = rclcpp::QoS(10);

        // 创建发布器
        ptz_state_pub_ = this->create_publisher<std_msgs::msg::Bool>("ptz_state", qos);
        zoom_value_pub_ = this->create_publisher<std_msgs::msg::Float32>("zoom_value", qos);
        signal_strength_pub_ = this->create_publisher<std_msgs::msg::Int32>("signal_strength", qos);

        recv_thread_ = std::thread(&PtzNode::recv_loop, this);

        // 每 20ms 发送三种请求指令（50Hz）
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100), 
            std::bind(&PtzNode::send_all_commands, this)
        );

        // // 每 1 秒发送一次十六进制数据
        // timer_ = this->create_wall_timer(std::chrono::seconds(1), std::bind(&PtzNode::send_hex_data, this));
    }

    ~PtzNode()
    {
        RCLCPP_INFO(this->get_logger(), "PtzNode destroyed");
        if (recv_thread_.joinable()) {
            recv_thread_.join();
        }
    }

private:
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ptz_state_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr zoom_value_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr signal_strength_pub_;
    // 发布 ptz_state
    std_msgs::msg::Bool ptz_msg;
    // 发布 zoom_value
    std_msgs::msg::Float32 zoom_msg;
    // 发布 signal_strength
    std_msgs::msg::Int32 signal_msg;


    int sockfd_;
    struct sockaddr_in remote_addr_ptz;
    struct sockaddr_in remote_addr_UniRC_7;
    int local_port_;
    std::string remote_ip_ptz;
    int remote_port_ptz;
    std::string remote_ip_UniRC_7;
    int remote_port_UniRC_7;
    std::thread recv_thread_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::mutex socket_mutex_;

    size_t send_index_ = 0;

    bool ptz_state = true;               // 云台状态
    float zoom_value = 2.5f;             // 变焦倍数
    int signal_strength = 78;            // 图传信号强度

    int8_t zoom_int = 0;
    int8_t zoom_float = 0;
    float zoom_float_ = 0;
    int8_t signal_quality = 0;
    float zoom_float_pre = 0;
    float zoom_value_pre = 1.0;

    void init_udp_socket()
    {
        sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sockfd_ < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to create socket");
            return;
        }

        struct sockaddr_in local_addr;
        memset(&local_addr, 0, sizeof(local_addr));
        local_addr.sin_family = AF_INET;
        local_addr.sin_addr.s_addr = INADDR_ANY;
        local_addr.sin_port = htons(local_port_);

        if (bind(sockfd_, (struct sockaddr *)&local_addr, sizeof(local_addr)) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to bind local port");
            return;
        }

        memset(&remote_addr_ptz, 0, sizeof(remote_addr_ptz));
        remote_addr_ptz.sin_family = AF_INET;
        remote_addr_ptz.sin_port = htons(remote_port_ptz);
        inet_pton(AF_INET, remote_ip_ptz.c_str(), &remote_addr_ptz.sin_addr);

        memset(&remote_addr_UniRC_7, 0, sizeof(remote_addr_UniRC_7));
        remote_addr_UniRC_7.sin_family = AF_INET;
        remote_addr_UniRC_7.sin_port = htons(remote_port_UniRC_7);
        inet_pton(AF_INET, remote_ip_UniRC_7.c_str(), &remote_addr_UniRC_7.sin_addr);
    }

    void send_command(const uint8_t *data, size_t size, const sockaddr_in &target_addr)
    {
        std::lock_guard<std::mutex> lock(socket_mutex_);
        ssize_t sent = sendto(sockfd_, data, size, 0, (const struct sockaddr *)&target_addr, sizeof(target_addr));
        if (sent < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to send UDP data");
        }
    }


    void send_all_commands()
    {
        // 云台状态指令
        uint8_t ptz_status_cmd[10] = {0x55, 0x66, 0x01, 0x00, 0x00, 0x00, 0x00, 0x0A, 0x0F, 0x75};
        // 变焦倍数指令
        uint8_t zoom_cmd[10] = {0x55, 0x66, 0x01, 0x00, 0x00, 0x00, 0x00, 0x18, 0x7C, 0x47};
        // 图传信号强度指令 55660100 00000044 05dc
        uint8_t signal_cmd[10] = {0x55, 0x66, 0x01, 0x00, 0x00, 0x00, 0x00, 0x44, 0x05, 0xDC};

        send_command(ptz_status_cmd, sizeof(ptz_status_cmd), remote_addr_ptz);
        send_command(zoom_cmd, sizeof(zoom_cmd), remote_addr_ptz);
        send_command(signal_cmd, sizeof(signal_cmd), remote_addr_UniRC_7);
    }

    void recv_loop()
    {
        uint8_t buffer[64];
        struct sockaddr_in sender_addr;
        socklen_t sender_len = sizeof(sender_addr);
        while (rclcpp::ok())
        {
            ssize_t len = recvfrom(sockfd_, buffer, sizeof(buffer), 0,
                                   (struct sockaddr *)&sender_addr, &sender_len);

            if (len > 0)
            {
                if(buffer[0] == 0x55 && buffer[1] == 0x66)
                {
                    if(buffer[3] == 0x02)   //变焦倍数
                    {
                        // zoom_value = 2.5f;   
                        zoom_int = buffer[8];
                        zoom_float = buffer[9];
                        // printf("........................the data recv are 0x%x, 0x%x........................\n", zoom_int, zoom_float);
                        // if(zoom_float == 0)
                        //     zoom_float_ = 0;
                        // else
                        //     zoom_float_ = zoom_float / 10.0f;
                        
                        // if(zoom_float_ > 1)
                        //     zoom_float_ = zoom_float_pre;
                        // else
                        //     zoom_float_ = zoom_float_;
                        
                        zoom_value = zoom_int + zoom_float/10.0f;  
                        if(abs(zoom_value - zoom_value_pre) > 10)
                            zoom_value = zoom_value_pre; 
                        zoom_msg.data = zoom_value;
                        zoom_value_pub_->publish(zoom_msg);
                        // RCLCPP_INFO(this->get_logger(), "Received UDP from zoom_msg");
                        zoom_value_pre = zoom_value;
                    }
                    if(buffer[3] == 0x06)   // 云台状态
                    {
                        ptz_state = true;   
                        // if(gimbal_mounting_dir == 0x02 || gimbal_mounting_dir == 0x01)
                        //     ptz_state = true;   
                        // else
                        //     ptz_state = false;
                        ptz_msg.data = ptz_state;   
                        ptz_state_pub_->publish(ptz_msg);   
                        // RCLCPP_INFO(this->get_logger(), "Received UDP from ptz_msg");      
                    }
                    if(buffer[3] == 0x08)   // 图传信号强度
                    {
                        // signal_strength = 78;
                        signal_quality = buffer[13];
                        signal_msg.data = signal_quality;
                        signal_strength_pub_->publish(signal_msg);     
                        // RCLCPP_INFO(this->get_logger(), "Received UDP from signal_msg");
                        // zoom_msg.data = 1.0f;
                        // zoom_value_pub_->publish(zoom_msg);

                        // ptz_msg.data = true;   
                        // ptz_state_pub_->publish(ptz_msg);   
                    }
                }

                std::string hex_str;
                for (ssize_t i = 0; i < len; ++i)
                {
                    char byte_hex[4];
                    snprintf(byte_hex, sizeof(byte_hex), "%02X ", buffer[i]);
                    hex_str += byte_hex;
                }
                signal_msg.data = signal_quality;
                signal_strength_pub_->publish(signal_msg);

                // RCLCPP_INFO(this->get_logger(), "Received UDP [%ld bytes]: %s", len, hex_str.c_str());
            }



        }
    }


};


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PtzNode>());
    rclcpp::shutdown();
    return 0;
}