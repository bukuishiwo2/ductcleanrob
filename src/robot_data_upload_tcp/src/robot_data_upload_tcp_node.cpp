#include "TcpClient.h"
#include "robot_data_upload_tcp.h"
#include <rclcpp/rclcpp.hpp>



int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<RobotDataUploadTcpNode>(); // 构造函数完成，node running
	node->initialize();
	rclcpp::spin(node);
	rclcpp::shutdown();
	return 0;
}