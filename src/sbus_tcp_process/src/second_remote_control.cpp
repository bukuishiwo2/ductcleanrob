#include "second_remote_control.h"

SecondRemoteControl::SecondRemoteControl() : Node("robot_second_control") { 
    // Declare the tcp_topic parameter with a default value
    this->declare_parameter("tcp_topic", "/tcp"); 
    this->declare_parameter("second_remote_control_topic", "/robot/control/second_remote_control");
    
    // Get the tcp_topic parameter value
    tcp_topic_ = this->get_parameter("tcp_topic").as_string();
    second_remote_control_topic_ = this->get_parameter("second_remote_control_topic").as_string();

    // Create subscription to TCP topic
    tcp_sub_ = this->create_subscription<std_msgs::msg::String>(
        tcp_topic_, 10, 
        std::bind(&SecondRemoteControl::tcpCallback, this, std::placeholders::_1));

    // Initialize the publisher for SecondRemoteControl message
    second_remote_control_pub_ = this->create_publisher<obstacle_dect_msgs::msg::SecondRemoteControl>(second_remote_control_topic_, 10);

}



void SecondRemoteControl::tcpCallback(const std_msgs::msg::String::SharedPtr msg) {
    Json::Value root;
    Json::Reader reader;



    // Parse the JSON string from the TCP topic
    if (!reader.parse(msg->data, root)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse JSON from TCP topic");
        return;
    }

    // Check if the message type is "drive"
    if (!root.isMember("type") || root["type"].asString() != "drive") {
        // RCLCPP_DEBUG(this->get_logger(), "Ignoring non-drive message, type: %s", 
        //              root.isMember("type") ? root["type"].asString().c_str() : "missing");
        return; // Ignore non-drive messages
    }

    // Extract values from JSON data object and assign them to the SecondRemoteControl data structure
    Json::Value dataObj = root["data"];
    // RCLCPP_DEBUG(this->get_logger(), "第二遥控数据 Received data: %s", dataObj.toStyledString().c_str());
    

    
    if (!dataObj.isNull() && dataObj.isObject()) {
        if (dataObj.isMember("left_x")) {
            double value = dataObj["left_x"].asDouble();
            left_x = convertToSbusRange(value);
        
            // RCLCPP_DEBUG(this->get_logger(), "left_x: %.3f -> %d", value, left_x);
        } 
        if (dataObj.isMember("left_y")) {
            double value = dataObj["left_y"].asDouble();
            left_y = convertToSbusRange(value);
        
            // RCLCPP_DEBUG(this->get_logger(), "left_y: %.3f -> %d", value, left_y);
        } 
        if (dataObj.isMember("right_x")) {
            double value = dataObj["right_x"].asDouble();
            right_x = convertToSbusRange(value);
            // RCLCPP_DEBUG(this->get_logger(), "right_x: %.3f -> %d", value, right_x);
        } 
        if (dataObj.isMember("right_y")) {
            double value = dataObj["right_y"].asDouble();
            right_y = convertToSbusRange(value);
            // RCLCPP_DEBUG(this->get_logger(), "right_y: %.3f -> %d", value, right_y);
        } 
        if (dataObj.isMember("little_left_x")) {
            double value = dataObj["little_left_x"].asDouble();
            little_left_x = convertToSbusRange(value);
            // RCLCPP_DEBUG(this->get_logger(), "little_left_x: %.3f -> %d", value, little_left_x);
        }
        if (dataObj.isMember("is_auto_drive")) {
            double value = dataObj["is_auto_drive"].asDouble();
            is_auto_drive = convertToSbusRange(value);
            // RCLCPP_DEBUG(this->get_logger(), "is_auto_drive: %.3f -> %d", value, data.is_auto_drive);
        } 
    } 

    data.left_x = left_x;
    data.left_y = left_y;
    data.right_x = right_x;
    data.right_y = right_y;
    data.little_left_x = little_left_x;
    data.is_auto_drive = is_auto_drive;
    // Publish the populated SecondRemoteControl message
    second_remote_control_pub_->publish(data);
}

    





int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<SecondRemoteControl>();
	rclcpp::spin(node);
	rclcpp::shutdown();
	return 0;
}