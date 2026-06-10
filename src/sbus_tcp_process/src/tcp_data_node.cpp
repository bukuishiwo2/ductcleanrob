/*
 * TCP Data Receiver Node
 * 
 * This node receives TCP data, validates JSON format,
 * checks for required keys (timestamp, type, data),
 * and publishes to /tcp topic.
 */

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <thread>
#include <json/json.h>
#include <string>
#include <iostream>

class TcpDataNode : public rclcpp::Node
{
public:
    TcpDataNode() : Node("tcp_data_node")
    {
        
        this->declare_parameter("tcp_port", 8888);
        this->declare_parameter("tcp_host", "0.0.0.0");
        this->declare_parameter("debug", false);
        
        bool debug;
        this->get_parameter("tcp_port", tcp_port_);
        this->get_parameter("tcp_host", tcp_host_);
        this->get_parameter("debug", debug);
        
        // 设置日志级别，便于调试
        if (debug) {
            auto logger = this->get_logger();
            rcutils_logging_set_logger_level(logger.get_name(), RCUTILS_LOG_SEVERITY_DEBUG);
        }
        
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
        
        tcp_publisher_ = this->create_publisher<std_msgs::msg::String>("/tcp", qos);
        
        
        tcp_thread_ = std::thread(&TcpDataNode::runTcpServer, this);
        
        // RCLCPP_INFO(this->get_logger(), "TCP Data Node started on %s:%d", tcp_host_.c_str(), tcp_port_);
    }
    
    ~TcpDataNode()
    {
        running_ = false;
        
        // 关闭服务器socket，这会导致accept()返回错误，从而退出监听循环
        if (server_socket_ >= 0) {
            shutdown(server_socket_, SHUT_RDWR);
            close(server_socket_);
        }
        
        // 等待主服务器线程结束
        if (tcp_thread_.joinable()) {
            tcp_thread_.join();
        }
        
        RCLCPP_INFO(this->get_logger(), "TCP Data Node stopped");
    }

private:
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tcp_publisher_;
    std::thread tcp_thread_;
    std::atomic<bool> running_{true};
    int server_socket_ = -1;
    int tcp_port_;
    std::string tcp_host_;
    
    void runTcpServer()
    {
        
        server_socket_ = socket(AF_INET, SOCK_STREAM, 0);
        if (server_socket_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create socket");
            return;
        }
        
        
        int opt = 1;
        if (setsockopt(server_socket_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to set socket options");
            return;
        }
        
        
        struct sockaddr_in server_addr;
        server_addr.sin_family = AF_INET;
        server_addr.sin_port = htons(tcp_port_);
        
        // 确保绑定到所有接口，包括192.168.144.30
        if (tcp_host_ == "0.0.0.0") {
            server_addr.sin_addr.s_addr = INADDR_ANY;
            // RCLCPP_INFO(this->get_logger(), "Binding to all interfaces (0.0.0.0)");
        } else {
            server_addr.sin_addr.s_addr = inet_addr(tcp_host_.c_str());
            // RCLCPP_INFO(this->get_logger(), "Binding to specific interface: %s", tcp_host_.c_str());
        }
        
        if (bind(server_socket_, (struct sockaddr*)&server_addr, sizeof(server_addr)) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to bind socket to port %d", tcp_port_);
            return;
        }
        
        
        if (listen(server_socket_, 5) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to listen on socket");
            return;
        }
        
        // RCLCPP_INFO(this->get_logger(), "TCP server listening on port %d", tcp_port_);
        
        while (running_) {
            struct sockaddr_in client_addr;
            socklen_t client_len = sizeof(client_addr);
            
            int client_socket = accept(server_socket_, (struct sockaddr*)&client_addr, &client_len);
            if (client_socket < 0) {
                if (running_) {
                    RCLCPP_ERROR(this->get_logger(), "Failed to accept client connection");
                }
                continue;
            }
            
            char client_ip[INET_ADDRSTRLEN];
            inet_ntop(AF_INET, &(client_addr.sin_addr), client_ip, INET_ADDRSTRLEN);
            // RCLCPP_INFO(this->get_logger(), "Client connected from %s:%d", client_ip, ntohs(client_addr.sin_port));
            
            // 发送连接确认消息
            const char* welcome_msg = "{\"status\":\"connected\",\"server\":\"tcp_data_node\"}\n";
            send(client_socket, welcome_msg, strlen(welcome_msg), 0);
            // RCLCPP_DEBUG(this->get_logger(), "Sent welcome message to client");
            
            // 创建新线程处理客户端连接，而不是在主线程中阻塞处理
            std::thread client_thread([this, client_socket, client_ip, client_addr]() {
                handleClient(client_socket);
                // RCLCPP_INFO(this->get_logger(), "Client %s:%d disconnected", client_ip, ntohs(client_addr.sin_port));
                close(client_socket);
            });
            client_thread.detach(); // 分离线程，让它独立运行
        }
    }
    
    // 处理单个JSON字符串
    bool processJsonString(const std::string& json_str) {
        // 处理接收到的数据
        bool valid_json = validateAndProcessJson(json_str);
        
        if (valid_json) {
            // 发布到ROS话题
            std_msgs::msg::String msg;
            msg.data = json_str;
            tcp_publisher_->publish(msg);
            
            // RCLCPP_INFO(this->get_logger(), "Published valid JSON data to /tcp topic");
        }
        
        return valid_json;
    }
    
    // 分割并处理可能包含多个JSON对象的字符串
    std::string processReceivedData(const std::string& data) {
        std::string remaining_data = data;
        std::string processed_data;
        bool any_valid_json = false;
        
        // 尝试解析可能的多个JSON对象
        while (!remaining_data.empty()) {
            // 查找JSON对象的开始和结束
            size_t start_pos = remaining_data.find_first_of('{');
            if (start_pos == std::string::npos) {
                // 没有找到JSON开始标记，退出循环
                break;
            }
            
            // 从开始位置查找匹配的结束括号
            size_t pos = start_pos + 1;
            int brace_count = 1;
            size_t end_pos = std::string::npos;
            
            while (pos < remaining_data.size() && brace_count > 0) {
                if (remaining_data[pos] == '{') {
                    brace_count++;
                } else if (remaining_data[pos] == '}') {
                    brace_count--;
                    if (brace_count == 0) {
                        end_pos = pos;
                        break;
                    }
                }
                pos++;
            }
            
            if (end_pos != std::string::npos) {
                // 提取完整的JSON对象
                std::string json_obj = remaining_data.substr(start_pos, end_pos - start_pos + 1);
                RCLCPP_DEBUG(this->get_logger(), "提取到JSON对象: %s", json_obj.c_str());
                
                // 处理这个JSON对象并发布到ROS2话题
                bool is_valid = processJsonString(json_obj);
                if (is_valid) {
                    any_valid_json = true;
                    processed_data = json_obj; // 保存最后一个有效的JSON，用于响应
                }
                
                // 移除已处理的部分，继续处理剩余数据
                remaining_data = remaining_data.substr(end_pos + 1);
            } else {
                // 没有找到匹配的结束括号，可能是不完整的JSON
                //RCLCPP_WARN(this->get_logger(), "接收到不完整的JSON数据，等待更多数据");
                break;
            }
        }
        
        return any_valid_json ? processed_data : "";
    }

    void handleClient(int client_socket)
    {
        char buffer[4096];
        std::string data_buffer; // 用于存储可能跨多次接收的数据
        
        // 设置socket接收超时，防止线程永久阻塞
        struct timeval tv;
        tv.tv_sec = 30;  // 30秒超时
        tv.tv_usec = 0;
        setsockopt(client_socket, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof tv);
        
        while (running_) {
            ssize_t bytes_received = recv(client_socket, buffer, sizeof(buffer) - 1, 0);
            
            if (bytes_received <= 0) {
                if (bytes_received == 0) {
                    // RCLCPP_INFO(this->get_logger(), "Client closed connection normally");
                } else {
                    // 检查是否是超时或者节点关闭导致的错误
                    if (errno == EAGAIN || errno == EWOULDBLOCK) {
                        if (!running_) {
                            RCLCPP_INFO(this->get_logger(), "Node is shutting down, closing client connection");
                            break;
                        }
                        // 超时但节点仍在运行，继续等待数据
                        continue;
                    } else {
                        RCLCPP_ERROR(this->get_logger(), "Error receiving data: %s (errno: %d)", strerror(errno), errno);
                    }
                }
                break;
            }
            
            buffer[bytes_received] = '\0';
            std::string received_chunk(buffer);
            
            // RCLCPP_INFO(this->get_logger(), "Received %zd bytes", bytes_received);
            //RCLCPP_DEBUG(this->get_logger(), "Received data: %s", received_chunk.c_str());
            
            // 将新接收的数据添加到缓冲区
            data_buffer += received_chunk;
            
            // 处理缓冲区中的数据，可能包含多个JSON对象
            std::string last_valid_json = processReceivedData(data_buffer);
            
            // 发送响应
            std::string response;
            if (!last_valid_json.empty()) {
                response = "{\"status\":\"ok\",\"message\":\"Data processed successfully\"}\n";
                // 清理已处理的数据，保留可能不完整的部分
                size_t last_json_end = data_buffer.find(last_valid_json) + last_valid_json.length();
                data_buffer = data_buffer.substr(last_json_end);
            } else {
                response = "{\"status\":\"error\",\"message\":\"Invalid JSON format or missing required fields\"}\n";
            }
            
            // 发送响应给客户端
            ssize_t bytes_sent = send(client_socket, response.c_str(), response.length(), 0);
            if (bytes_sent < 0) {
                RCLCPP_ERROR(this->get_logger(), "Failed to send response: %s", strerror(errno));
            } else {
                RCLCPP_DEBUG(this->get_logger(), "Sent response (%zd bytes): %s", bytes_sent, response.c_str());
            }
        }
    }
    
    bool validateAndProcessJson(const std::string& data)
    {
        Json::Value root;
        Json::CharReaderBuilder builder;
        std::string errors;
        std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
        
        // 尝试解析JSON
        bool parsing_successful = reader->parse(data.c_str(), data.c_str() + data.size(), &root, &errors);
        if (!parsing_successful) {
            RCLCPP_ERROR(this->get_logger(), "JSON解析失败: %s", errors.c_str());
            RCLCPP_DEBUG(this->get_logger(), "原始数据: %s", data.c_str());
            return false;
        }
        
        // 记录收到的完整JSON
        Json::StreamWriterBuilder writerBuilder;
        writerBuilder["indentation"] = "";
        std::string jsonStr = Json::writeString(writerBuilder, root);
        RCLCPP_DEBUG(this->get_logger(), "解析后的JSON: %s", jsonStr.c_str());
        
        // 验证必需字段
        std::vector<std::string> required_fields = {"timestamp", "type", "data"};
        for (const auto& field : required_fields) {
            if (!root.isMember(field)) {
                RCLCPP_ERROR(this->get_logger(), "缺少必需字段: %s", field.c_str());
                return false;
            }
        }
        
        // 验证字段类型
        if (!root["timestamp"].isNumeric()) {
            RCLCPP_ERROR(this->get_logger(), "timestamp必须是数字类型，当前类型: %s", root["timestamp"].type());
            return false;
        }
        
        if (!root["type"].isString()) {
            RCLCPP_ERROR(this->get_logger(), "type必须是字符串类型，当前类型: %s", root["type"].type());
            return false;
        }
        
        if (!root["data"].isObject()) {
            RCLCPP_ERROR(this->get_logger(), "data必须是对象类型，当前类型: %d", root["data"].type());
            return false;
        }
        
        // 记录有效的JSON数据
        // RCLCPP_INFO(this->get_logger(), "接收到有效的JSON数据 - timestamp: %ld, type: %s", 
        //            root["timestamp"].asInt64(), root["type"].asString().c_str());
        
        // 记录data字段的内容
        std::string dataStr = Json::writeString(writerBuilder, root["data"]);
        RCLCPP_DEBUG(this->get_logger(), "data内容: %s", dataStr.c_str());
        
        return true;
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TcpDataNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}