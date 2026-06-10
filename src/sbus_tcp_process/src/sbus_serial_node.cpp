/*
 * Copyright 2024 Jens Willy Johannsen <jens@jwrobotics.com>, JW Robotics
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 * SBUS serial node
 *
 * Publishes:
 *	/sbus
 */

#include "rclcpp/rclcpp.hpp"
#include "sbus_serial_driver.h"
#include "sbus_tcp_process/msg/sbus.hpp"
#include <algorithm>
#include <boost/algorithm/clamp.hpp>
#include "obstacle_dect_msgs/msg/robot_control.hpp"
#include "obstacle_dect_msgs/msg/second_remote_control.hpp"
#include "std_msgs/msg/bool.hpp"

class SbusSerial : public rclcpp::Node
{
public:
	SbusSerial() : Node("sbus_serial")
	{
		// Read/set parameters
		// this->declare_parameter("port", "/dev/ttyS7");
		// this->declare_parameter("port", "/dev/ttyUSB0");
		this->declare_parameter("port", "/dev/ttyUSB_sbus");
		this->declare_parameter("refresh_rate_hz", 50);
		this->declare_parameter("rxMinValue", 172);
		this->declare_parameter("rxMaxValue", 1811);
		// this->declare_parameter("rxMinValue", 1500);
		// this->declare_parameter("rxMaxValue", 1950);
		this->declare_parameter("outMinValue", 15);
		this->declare_parameter("outMaxValue", 239);
		this->declare_parameter("silentOnFailsafe", false);

		// Parameters for "enable channel". If channel number is -1, no enable channel is used.
		this->declare_parameter("enableChannelNum", -1);
		this->declare_parameter("enableChannelProportionalMin", -1.0);
		this->declare_parameter("enableChannelProportionalMax", -1.0);

		// Deadband is in raw values and is both plus and minus around the midpoint and is used for all channels
		this->declare_parameter("deadband", 0);

		int refresh_rate_hz; // Only used locally for scheduling the timer
		this->get_parameter("port", port_);
		this->get_parameter("refresh_rate_hz", refresh_rate_hz);
		this->get_parameter("rxMinValue", rxMinValue_);
		this->get_parameter("rxMaxValue", rxMaxValue_);
		this->get_parameter("outMinValue", outMinValue_);
		this->get_parameter("outMaxValue", outMaxValue_);
		this->get_parameter("silentOnFailsafe", silentOnFailsafe_);
		this->get_parameter("enableChannelNum", enableChannelNum_);
		this->get_parameter("enableChannelProportionalMin", enableChannelProportionalMin_);
		this->get_parameter("enableChannelProportionalMax", enableChannelProportionalMax_);
		this->get_parameter("deadband", deadband_);

		// Used for mapping raw values
		rawSpan_ = static_cast<float>(rxMaxValue_ - rxMinValue_);
		outSpan_ = static_cast<float>(outMaxValue_ - outMinValue_);

		// 定义 QoS
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

		// Create publisher. Topic is "/sbus" and data type is "sbus_tcp_process::Sbus"
		pub_ = this->create_publisher<sbus_tcp_process::msg::Sbus>("sbus", qos);

		robot_control_ui_sub_ = this->create_subscription<obstacle_dect_msgs::msg::RobotControl>(
			"/robot/control/robot_control", qos,
			std::bind(&SbusSerial::robot_control_ui_callback, this, std::placeholders::_1));

		second_remote_control_sub_ = this->create_subscription<obstacle_dect_msgs::msg::SecondRemoteControl>(
			"/robot/control/second_remote_control", qos,
			std::bind(&SbusSerial::second_remote_control_callback, this, std::placeholders::_1));

		master_control_switch_sub_ = this->create_subscription<std_msgs::msg::Bool>(
			"/sbus/hollow_motor_right", qos,
			std::bind(&SbusSerial::master_control_switch_callback, this, std::placeholders::_1));

		channel_locks_.resize(16, false);

		// Initialize SBUS port
		try
		{
			sbusPort_ = new sbus_serial::SBusSerialPort(port_, true);
		}
		catch (...)
		{
			// TODO: add error message in exception and report
			RCLCPP_ERROR(this->get_logger(), "Unable to initalize SBUS port");
			throw; // Re-throw exception
		}

		// Set callback (auto-capture by reference, we need to initialize the timestamp only)
		auto callback = [&](const sbus_serial::SBusMsg receivedSbusMsg)
		{
			// Note: sbus_serial::SBusMsg is not the same as sbus_tcp_process::msg::Sbus
			// First check if we should be silent on failsafe and failsafe is set. If so, do nothing
			if (silentOnFailsafe_ && receivedSbusMsg.failsafe)
				return;

			// Next check if we have an "enable channel" specified. If so, return immediately if the value of the specified channel is outside of the specified min/max
			if (enableChannelNum_ >= 1 && enableChannelNum_ <= 16)
			{
				double enableChannelProportionalValue = (receivedSbusMsg.channels[enableChannelNum_ - 1] - rxMinValue_) / rawSpan_;
				if (enableChannelProportionalValue < enableChannelProportionalMin_ || enableChannelProportionalValue > enableChannelProportionalMax_)
					return;
			}

			std::lock_guard<std::mutex> lock(msg_mutex_);
			sbusMsg_.header.stamp = this->get_clock()->now();
			sbusMsg_.frame_lost = receivedSbusMsg.frame_lost;
			sbusMsg_.failsafe = receivedSbusMsg.failsafe;

			int16_t raw_center = (rxMaxValue_ + rxMinValue_) / 2;

			// // Assign raw channels
			// std::transform(receivedSbusMsg.channels.begin(), receivedSbusMsg.channels.end(), sbusMsg_.raw_channels.begin(), [&](uint16_t rawChannel)
			// {
			// 	return boost::algorithm::clamp(rawChannel, rxMinValue_, rxMaxValue_); // Clamp to min/max raw values
			// });

			// // Map to min/max values
			// std::transform(receivedSbusMsg.channels.begin(), receivedSbusMsg.channels.end(), sbusMsg_.mapped_channels.begin(), [&](uint16_t rawChannel)
			// {
			// 	// Set to center output if within deadband
			// 	int16_t center = (rxMaxValue_ + rxMinValue_) / 2;
			// 	bool inDeadband = rawChannel >= center - deadband_ && rawChannel <= center + deadband_;
			// 	if (inDeadband)
			// 		return (int16_t)(0.5 * outSpan_ + outMinValue_);

			// 	int16_t mappedValue = (rawChannel - rxMinValue_) / rawSpan_ * outSpan_ + outMinValue_;
			// 	return boost::algorithm::clamp(mappedValue, outMinValue_, outMaxValue_); // Clamp to min/max output values
			// });

			// ============================================================
			// 调头后门：通道 6（调头按钮）即使在非 debug 模式下也允许实时上报，
			// 让用户不必打开 debug 也能用遥控器触发调头。
			// 如需关闭后门，把下一行的 kUTurnBypassChannel 改成 -1 即可。
			// ============================================================
			constexpr int kUTurnBypassChannel = 6;

			for (size_t i = 0; i < 16; ++i)
			{
				bool is_protected = false;
				for (int protected_idx : protected_channels_) {
					if ((int)i == protected_idx) { 
						is_protected = true; 
						break; 
					}
				}

				if (is_protected && !debug_mode_ && (int)i != kUTurnBypassChannel)
				{
					if (is_first_frame_)
					{
						sbusMsg_.mapped_channels[i] = default_channel_values_[i];
						
						sbusMsg_.raw_channels[i] = raw_center;
					}
					else
					{
						continue; 
					}
				}
				else
				{
					uint16_t raw_val = receivedSbusMsg.channels[i];

					sbusMsg_.raw_channels[i] = boost::algorithm::clamp(raw_val, rxMinValue_, rxMaxValue_);

					bool inDeadband = (raw_val >= raw_center - deadband_) && (raw_val <= raw_center + deadband_);

					if (inDeadband) {
						sbusMsg_.mapped_channels[i] = (int16_t)(0.5 * outSpan_ + outMinValue_);
					} else {
						int16_t mappedValue = (raw_val - rxMinValue_) / rawSpan_ * outSpan_ + outMinValue_;
						sbusMsg_.mapped_channels[i] = boost::algorithm::clamp(mappedValue, outMinValue_, outMaxValue_);
					}
				}
			}

			if (master_control_switch_){
				sbusMsg_.mapped_channels[0] = (int16_t)(127 + (left_x_-127)*0.5);
				sbusMsg_.mapped_channels[1] = (int16_t)(127 + (left_y_-127)*0.5);
				sbusMsg_.mapped_channels[3] = right_x_;
				sbusMsg_.mapped_channels[2] = right_y_;
				sbusMsg_.raw_channels[3] = (int16_t)(272 + (right_x_ - 15)/outSpan_*rawSpan_);
				sbusMsg_.raw_channels[2] = (int16_t)(272 + (right_y_ - 15)/outSpan_*rawSpan_);
				sbusMsg_.mapped_channels[15] = little_left_x_;

				sbusMsg_.mapped_channels[11] = botton_L1;
			}


			if (is_first_frame_) {
				is_first_frame_ = false;
			}
			has_new_data_.store(true);
		};
		sbusPort_->setCallback(callback);

		// Schedule timer for periodic publishing
		timer_ = this->create_wall_timer(std::chrono::milliseconds(1000 / refresh_rate_hz),
										 std::bind(&SbusSerial::timerCallback, this));

		RCLCPP_INFO(this->get_logger(), "SBUS node started, publisher created, timer scheduled...");
	}

	void robot_control_ui_callback(const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg)
	{
		// RCLCPP_INFO(this->get_logger(), "Received robot control UI message: debug=%d, auto_mode=%d", msg->debug, msg->auto_mode);
		ui_debug_ = msg->debug;
		ui_auto_mode_ = msg->auto_mode;

		// Update internal debug mode
		debug_mode_ = ui_debug_;
	}

	void second_remote_control_callback(const obstacle_dect_msgs::msg::SecondRemoteControl::SharedPtr msg)
	{
		// RCLCPP_INFO(this->get_logger(), "Received second remote control message: is_second_control=%d", msg->is_second_control);
		
		// 假设第二遥控器的通道映射如下：
		// left_x -> 通道 1
		// left_y -> 通道 2
		// right_x -> 通道 3
		// right_y -> 通道 4
		// little_left_x -> 通道 5


		left_x_ = boost::algorithm::clamp(
			static_cast<int16_t>(msg->left_x), outMinValue_, outMaxValue_);
		left_y_ = boost::algorithm::clamp(
			static_cast<int16_t>(msg->left_y), outMinValue_, outMaxValue_);
		right_x_  = boost::algorithm::clamp(
			static_cast<int16_t>(msg->right_x), outMinValue_, outMaxValue_);
		right_y_ = boost::algorithm::clamp(
			static_cast<int16_t>(msg->right_y), outMinValue_, outMaxValue_);
		little_left_x_ = boost::algorithm::clamp(
			static_cast<int16_t>(msg->little_left_x), outMinValue_, outMaxValue_);

		botton_L1 = boost::algorithm::clamp(
			static_cast<int16_t>(msg->is_auto_drive), outMinValue_, outMaxValue_);
	}

	void master_control_switch_callback(const std_msgs::msg::Bool::SharedPtr msg)
	{
		// RCLCPP_INFO(this->get_logger(), "Received master control switch message: %d", msg->data);
		master_control_switch_ = msg->data;
	}

private:
	rclcpp::Publisher<sbus_tcp_process::msg::Sbus>::SharedPtr pub_;
	rclcpp::Subscription<obstacle_dect_msgs::msg::RobotControl>::SharedPtr robot_control_ui_sub_;
	rclcpp::Subscription<obstacle_dect_msgs::msg::SecondRemoteControl>::SharedPtr second_remote_control_sub_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr master_control_switch_sub_;
	sbus_serial::SBusSerialPort *sbusPort_;
	
	// Msg state
	sbus_tcp_process::msg::Sbus sbusMsg_;
	std::mutex msg_mutex_;
	std::atomic<bool> has_new_data_{false};
	
	std::string port_;
	int rxMinValue_;
	int rxMaxValue_;
	int outMinValue_;
	int outMaxValue_;
	int deadband_;
	bool silentOnFailsafe_;
	int enableChannelNum_;
	double enableChannelProportionalMin_;
	double enableChannelProportionalMax_;
	float rawSpan_;
	float outSpan_;
	rclcpp::TimerBase::SharedPtr timer_; // Periodic timer for publishing at defined rate
	rclcpp::Time lastPublishedTimestamp_;

	// true  = 正常更新 (默认)
	// false = 锁住 (保持最后一次的值，不再更新)
	std::vector<bool> channel_locks_;

	bool debug_mode_ = false;
	bool is_first_frame_ = true;
	std::vector<int> protected_channels_ = {5, 8, 9, 10, 11};
	const int16_t SAFE_NEUTRAL_VAL = 0;
	std::vector<int16_t> default_channel_values_ = {
		127, 127, 127, 127, 15, 15, 15, 15, // Ch 1-8
		127, 15, 15, 15, 15, 239, 239, 127  // Ch 9-16
	};

	bool ui_debug_ = false;
	bool ui_auto_mode_ = false;

	bool master_control_switch_ = false;
	bool is_second_control_ = false;
	int16_t left_x_ = 127;
	int16_t left_y_ = 127;
	int16_t right_x_ = 127;
	int16_t right_y_ = 127;
	int16_t little_left_x_ = 127;
	int16_t botton_L1 = 15;

	void timerCallback(){ // 定时器回调
		if(has_new_data_.load()){
			std::lock_guard<std::mutex> lock(msg_mutex_);
			pub_->publish(sbusMsg_);
			has_new_data_ = false;
			// RCLCPP_INFO(this->get_logger(), "SBUS node is running ......");
		}
	}
};

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	auto node = std::make_shared<SbusSerial>();
	rclcpp::spin(node);
	rclcpp::shutdown();
	// printf("test...\n");
	return 0;
}
