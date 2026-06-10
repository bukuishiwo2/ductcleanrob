#ifndef TCP_CLIENT_HPP
#define TCP_CLIENT_HPP

#include <boost/asio.hpp>
#include <boost/asio/steady_timer.hpp>
#include <memory>
#include <string>
#include <queue>
#include <chrono>
#include <array>
#include <rclcpp/rclcpp.hpp>

using boost::asio::ip::tcp;

/**
 * @class TcpClient
 * @brief A robust, asynchronous TCP client that handles connections, reconnections,
 * and heartbeats.
 *
 * This class manages a single TCP connection to a server. It uses boost::asio
 * for all network operations in an asynchronous manner.
 *
 * Features:
 * - Asynchronous connect, read, and write operations.
 * - Automatic reconnection on connection loss.
 * - Periodic heartbeats to keep the connection alive.
 * - A thread-safe message queue for writing data.
 */
class TcpClient : public std::enable_shared_from_this<TcpClient>
{
public:
    /**
     * @brief Constructs a TcpClient.
     * @param io_context The boost::asio::io_context that will run the asynchronous operations.
     * @param node A shared pointer to the ROS2 node for logging.
     */
    TcpClient(boost::asio::io_context& io_context, rclcpp::Node::SharedPtr node);

    /**
     * @brief Initiates a connection to the specified host and port.
     * @param host The hostname or IP address of the server.
     * @param port The port number of the server.
     */
    void connect(const std::string& host, const std::string& port);

    /**
     * @brief Queues a message to be sent to the server.
     * This method is thread-safe.
     * @param msg The message to send.
     */
    void write(const std::string& msg);

    /**
     * @brief Closes the connection gracefully.
     */
    void close();

    /**
     * @brief Checks if the client is currently connected.
     * @return True if connected, false otherwise.
     */
    bool isConnected() const;

private:
    /**
     * @brief Internal handler to perform the asynchronous connection attempt.
     */
    void do_connect(const tcp::resolver::results_type& endpoints);

    /**
     * @brief Initiates an asynchronous read operation.
     */
    void do_read();

    /**
     * @brief Initiates an asynchronous write operation if one is not already in progress.
     */
    void do_write();

    /**
     * @brief Sets up the heartbeat timer to send a keep-alive message.
     */
    void check_heartbeat();

    /**
     * @brief Schedules a reconnection attempt after a delay.
     */
    void start_reconnect();

    /**
     * @brief Shuts down the socket and cancels any pending timers.
     */
    void shutdown();

    // ASIO components
    boost::asio::io_context& io_context_;
    tcp::socket socket_;
    tcp::resolver resolver_;
    boost::asio::steady_timer heartbeat_timer_;
    boost::asio::steady_timer reconnect_timer_;

    // Connection details
    std::string host_;
    std::string port_;

    // Buffer for incoming data
    static constexpr int max_length = 1024;
    std::array<char, max_length> read_buffer_;

    // Queue for outgoing messages
    std::queue<std::string> write_msgs_;

    // ROS2 Node for logging
    rclcpp::Node::SharedPtr node_;
};

#endif // TCP_CLIENT_HPP
