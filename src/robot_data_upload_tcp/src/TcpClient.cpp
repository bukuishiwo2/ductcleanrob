#include "TcpClient.h"
#include <iostream>



TcpClient::TcpClient(boost::asio::io_context& io_context, rclcpp::Node::SharedPtr node)
    : io_context_(io_context),
      socket_(io_context),
      resolver_(io_context),
      heartbeat_timer_(io_context),
      reconnect_timer_(io_context),
      node_(node)
{
    RCLCPP_INFO(node_->get_logger(), "TcpClient constructed.");
}

void TcpClient::connect(const std::string& host, const std::string& port)
{
    RCLCPP_INFO(node_->get_logger(), "Attempting to connect to %s:%s", host.c_str(), port.c_str());
    host_ = host;
    port_ = port;

    // Resolve the host name and port number into a list of endpoints.
    try {
        auto endpoints = resolver_.resolve(host, port);
        do_connect(endpoints);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "Resolve error: %s", e.what());
    }
}

void TcpClient::do_connect(const tcp::resolver::results_type& endpoints)
{
    auto self(shared_from_this());
    boost::asio::async_connect(socket_, endpoints,
        [this, self](const boost::system::error_code& ec, const tcp::endpoint&)
        {
            if (!ec)
            {
                RCLCPP_INFO(node_->get_logger(), "Connected to %s:%s", host_.c_str(), port_.c_str());
                
                // Start the read loop
                do_read();
                
                // Delay heartbeat start to avoid immediate memory pressure
                heartbeat_timer_.expires_after(std::chrono::seconds(5));
                heartbeat_timer_.async_wait([this, self](const boost::system::error_code& ec) {
                    if (!ec && socket_.is_open()) {
                        check_heartbeat();
                    }
                });
                
                // Resume writing if there are pending messages in the queue
                if (!write_msgs_.empty())
                {
                    do_write();
                }
            }
            else
            {
                RCLCPP_ERROR(node_->get_logger(), "Connect error: %s", ec.message().c_str());
                start_reconnect();
            }
        });
}

void TcpClient::write(const std::string& msg)
{
    // 检查消息大小，避免过大的消息导致内存问题
    if (msg.size() > 8192) { // 8KB限制
        RCLCPP_WARN(node_->get_logger(), "Message too large (%zu bytes), truncating", msg.size());
        return;
    }
    
    auto self(shared_from_this());
    // 使用shared_ptr管理消息，避免lambda捕获大字符串
    auto msg_ptr = std::make_shared<std::string>(msg);
    
    io_context_.post(
        [this, self, msg_ptr]()
        {
            try {
                // 检查队列大小，防止内存堆积
                if (write_msgs_.size() > 100) {
                    RCLCPP_WARN(node_->get_logger(), "Write queue full, dropping message");
                    return;
                }
                
                bool write_in_progress = write_msgs_.empty();

                write_msgs_.push(*msg_ptr);
                
                // If there's no write already in progress, start one.
                if (write_in_progress)
                {
                    do_write();
                }
            } catch (const std::exception& e) {
                RCLCPP_ERROR(node_->get_logger(), "Write queue error: %s", e.what());
            }
        });
}

void TcpClient::close()
{
    // Post the shutdown operation to the io_context to ensure it's executed
    // in the correct thread.
    io_context_.post([this]() { shutdown(); });
}

bool TcpClient::isConnected() const
{
    return socket_.is_open();
}

void TcpClient::do_read()
{
    auto self(shared_from_this());
    socket_.async_read_some(boost::asio::buffer(read_buffer_),
        [this, self](const boost::system::error_code& ec, std::size_t length)
        {
            if (!ec)
            {
                RCLCPP_INFO(node_->get_logger(), "Received: %.*s", static_cast<int>(length), read_buffer_.data());
                // Continue reading.
                do_read();
            }
            // The remote host closed the connection gracefully (EOF).
            else if (ec == boost::asio::error::eof)
            {
                RCLCPP_WARN(node_->get_logger(), "Connection closed by peer.");
                shutdown();
                start_reconnect();
            }
            else
            {
                RCLCPP_ERROR(node_->get_logger(), "Read error: %s", ec.message().c_str());
                shutdown();
                start_reconnect();
            }
        });
}

void TcpClient::do_write()
{
    if (write_msgs_.empty() || !socket_.is_open())
    {
        return;
    }

    auto self(shared_from_this());
    try {
        // 使用shared_ptr管理字符串生命周期，避免内存分配问题
        auto msg_ptr = std::make_shared<std::string>(std::move(write_msgs_.front()));
        write_msgs_.pop(); // 提前pop，减少内存占用
        
        boost::asio::async_write(socket_, boost::asio::buffer(*msg_ptr),
            [this, self, msg_ptr](const boost::system::error_code& ec, std::size_t /*length*/)
            {
                if (!ec)
                {
                    // If there are more messages, continue the write chain.
                    if (!write_msgs_.empty())
                    {
                        do_write();
                    }
                }
                else
                {
                    RCLCPP_ERROR(node_->get_logger(), "Write error: %s", ec.message().c_str());
                    shutdown();
                    start_reconnect();
                }
            });
    } catch (const std::exception& e) {
       // RCLCPP_ERROR(node_->get_logger(), "do_write error: %s", e.());
        // 清空队列，防止内存堆积
        while (!write_msgs_.empty()) {
            write_msgs_.pop();
        }
    }
}

void TcpClient::check_heartbeat()
{
    if (!socket_.is_open()) return;

    auto self(shared_from_this());
    heartbeat_timer_.expires_after(std::chrono::seconds(10));
    heartbeat_timer_.async_wait([this, self](const boost::system::error_code& ec) {
        // If the timer was not cancelled, send a heartbeat.
        if (!ec && socket_.is_open()) {
            try {
                write("heartbeat");
                // Schedule the next heartbeat.
                check_heartbeat();
            } catch (const std::exception& e) {
                RCLCPP_ERROR(node_->get_logger(), "Heartbeat error: %s", e.what());
            }
        }
    });
}

void TcpClient::start_reconnect()
{
    RCLCPP_INFO(node_->get_logger(), "Attempting to reconnect in 5 seconds...");
    auto self(shared_from_this());
    reconnect_timer_.expires_after(std::chrono::seconds(5));
    reconnect_timer_.async_wait([this, self](const boost::system::error_code& ec) {
        if (!ec) {
            // The timer expired without being cancelled, so attempt to reconnect.
            shutdown();
            connect(host_, port_);
        }
    });
}

void TcpClient::shutdown()
{
    if (!socket_.is_open()) return;

    RCLCPP_INFO(node_->get_logger(), "Shutting down connection.");
    boost::system::error_code ec;

    // Gracefully shut down the socket.
    socket_.shutdown(tcp::socket::shutdown_both, ec);
    if (ec) {
        RCLCPP_WARN(node_->get_logger(), "Socket shutdown error: %s", ec.message().c_str());
    }
    
    socket_.close(ec);
    if (ec) {
        RCLCPP_WARN(node_->get_logger(), "Socket close error: %s", ec.message().c_str());
    }

    // Cancel any pending asynchronous operations.
    heartbeat_timer_.cancel();
    reconnect_timer_.cancel();
    
    // Clear the write queue to prevent stale messages from being sent after reconnection
    while (!write_msgs_.empty()) {
        write_msgs_.pop();
    }
}
