#include "rclcpp/rclcpp.hpp"
#include "can_msgs/msg/frame.hpp"
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int8.hpp> 
#include <iomanip>
#include <sstream>


#define battter_cmd_id 0x100

class batter_level_driver : public rclcpp::Node
{
private:
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_msg_pub_; // pub
	rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_msgs_sub_; // can msgs sub
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr battery_percentage_pub_;

    can_msgs::msg::Frame batter_level_frame;
    rclcpp::TimerBase::SharedPtr timer_;
    int frequency_=0;
    bool debug_;
    

public:
    batter_level_driver() : Node("batter_level_driver")
    {   
        this->declare_parameter<int>("frequency", 2);
        this->declare_parameter<bool>("debug", false);

        this->get_parameter_or<int>("frequency", frequency_, 2);
        this->get_parameter_or<bool>("debug", debug_, false);
        
        RCLCPP_INFO(this->get_logger(), "Batter_level_driver_node init...");
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

        can_msg_pub_ = this->create_publisher<can_msgs::msg::Frame>("battery_level_can_msg", qos);
        battery_percentage_pub_ = this->create_publisher<std_msgs::msg::Float32>("battery_level", qos);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000/frequency_), 
            std::bind(&batter_level_driver::can_msgs_send, this)
        );

        can_msgs_sub_ = this->create_subscription<can_msgs::msg::Frame>(
            "can_msgs", qos, std::bind(&batter_level_driver::can_msgs_callback, this, std::placeholders::_1));

    }
    ~batter_level_driver()
    {
    }

    void can_msgs_send()
    {
        batter_level_frame.header.frame_id = "battery_level";
        batter_level_frame.header.stamp = this->now();
        batter_level_frame.is_extended = false;         // 标准帧
        batter_level_frame.is_rtr = false;              // 远程帧
        batter_level_frame.is_error = false;
        batter_level_frame.id = battter_cmd_id;         // 远程帧的ID
        batter_level_frame.dlc = 0;                     // 远程帧数据长度为0，且data字段为空
        batter_level_frame.data = {};                   // 远程帧没有数据字段 

        // ✅ 输出日志
        if(debug_){
            RCLCPP_INFO(this->get_logger(),
            "Sending CAN frame: ID=0x%X, DLC=%d, RTR=%s, Extended=%s, Data=[%s]",
            batter_level_frame.id,
            batter_level_frame.dlc,
            batter_level_frame.is_rtr ? "true" : "false",
            batter_level_frame.is_extended ? "true" : "false",
            batter_level_frame.data.empty() ? "" :
                std::accumulate(
                    std::next(batter_level_frame.data.begin()), batter_level_frame.data.end(),
                    std::to_string(batter_level_frame.data[0]),
                    [](std::string a, uint8_t b) {
                        return std::move(a) + " " + std::to_string(b);
                    }
                ).c_str());
        }

        can_msg_pub_->publish(std::move(batter_level_frame));
    }
    

    void can_msgs_callback(const can_msgs::msg::Frame::SharedPtr msg)
    {
        if (msg->id == 0x100 && !msg->is_rtr)  // 判断是ID为0x100的数据帧（非远程帧）
        {
            std::stringstream data_str;
            for (size_t i = 0; i < msg->dlc; ++i)
            {
                data_str << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(msg->data[i]) << " ";
            }
            if(debug_){
                RCLCPP_INFO(this->get_logger(), "Received CAN frame ID=0x100 with DLC=%d", msg->dlc);
                RCLCPP_INFO(this->get_logger(), "Data bytes: %s", data_str.str().c_str());
            }
            const uint8_t *data = msg->data.data();

            // 解析数据
            uint16_t voltage_raw = (data[0] << 8) | data[1];   // 总电压，单位10mV
            int16_t current_raw = (data[2] << 8) | data[3];    // 电流，单位10mA
            uint16_t capacity_raw = (data[4] << 8) | data[5];  // 剩余容量，单位10mAh

            float voltage = voltage_raw * 0.01f;  // 转换为V （10mV * 0.01 = V）
            float current = current_raw * 0.01f;  // 转换为A （10mA * 0.01 = A）
            float capacity = capacity_raw * 0.01f; // 转换为Ah （10mAh * 0.01 = Ah）

            // TODO: 这里需要你知道电池的总容量，计算剩余百分比
            float total_capacity = 40.0f; // 举例：电池总容量40Ah，实际根据你电池容量填写   24V
            float battery_percentage = (capacity / total_capacity) * 100.0f;
            if (battery_percentage > 100.0f)
                battery_percentage = 100.0f;
            else if (battery_percentage < 0.0f)
                battery_percentage = 0.0f;

            if(voltage == 0.0f && current == 0.0f && capacity == 0.0f)
            {
                // 读到的数据全为0，可能是异常数据，不发布
                return;
            }
            else{
                // 发布剩余电量百分比
                std_msgs::msg::Float32 msg_perc;
                msg_perc.data = battery_percentage;  
                battery_percentage_pub_->publish(msg_perc);
            }

            // // 发布剩余电量百分比
            // std_msgs::msg::Float32 msg_perc;
            // msg_perc.data = battery_percentage;  
            // if(msg_perc.data == 0)
            // {
            //     // battery_percentage_pub_->publish(msg_perc);
            // }
            // else
            // {
            //     battery_percentage_pub_->publish(msg_perc);
            // }
            
            if (debug_){
                RCLCPP_INFO(this->get_logger(),
                "Voltage: %.2f V, Current: %.2f A, Capacity: %.2f Ah, Battery: %.1f%%",
                voltage, current, capacity, battery_percentage);
            }
        }
    }
};


int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<batter_level_driver>());
    rclcpp::shutdown();
    return 0;
} 
