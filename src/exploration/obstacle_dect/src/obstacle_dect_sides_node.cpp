#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "obstacle_dect_msgs/msg/obstacle_info.hpp"
#include "obstacle_dect/SlopeFilter.h"
#include <fstream>
#include <iomanip>  
#include <limits>

#include <vector>
#include <cmath>
#include <algorithm>
#include <iostream>

#define RAD2DEG(x) ((x) * 180.0 / M_PI)

using namespace std;

class ObstacleDectSidesNode : public rclcpp::Node
{
public:
    ObstacleDectSidesNode()
        : Node("obstacle_dect_sides_node")
    {
        this->declare_parameter("sidesLaserAngle", 10.0);
        this->declare_parameter("frontLaserAngle", 30.0);
        this->declare_parameter("scan_topic", "/slamware_ros_sdk_server_node/scan");
        this->declare_parameter("ObstacleMinDist_topic", "/SidesObsMinDist");
        this->declare_parameter("left_scan_topic", "/left_obstacle_scan");
        this->declare_parameter("right_scan_topic", "/right_obstacle_scan");
        this->declare_parameter("front_scan_topic", "/front_obstacle_scan");
        this->declare_parameter("frequency", 10);
        this->declare_parameter("debug", false);

        this->get_parameter("sidesLaserAngle", sides_laser_angle_deg_);
        this->get_parameter("frontLaserAngle", front_laser_angle_deg_);
        this->get_parameter("scan_topic", scan_topic_);
        this->get_parameter("ObstacleMinDist_topic", dist_topic_);
        this->get_parameter("left_scan_topic", left_scan_topic_);
        this->get_parameter("right_scan_topic", right_scan_topic_);
        this->get_parameter("front_scan_topic", front_scan_topic_);
        this->get_parameter("frequency", frequency_);
        this->get_parameter("debug", debug_);

        sides_laser_angle_ = sides_laser_angle_deg_ / 2.0;
        front_laser_angle_ = front_laser_angle_deg_ / 2.0;
        
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10)); 

        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            scan_topic_, qos,
            std::bind(&ObstacleDectSidesNode::scan_callback, this, std::placeholders::_1));

        sides_obstacle_info_pub_ = this->create_publisher<obstacle_dect_msgs::msg::ObstacleInfo>(dist_topic_, qos);
        
        if(debug_){
            left_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(left_scan_topic_, qos);
            right_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(right_scan_topic_, qos);
            front_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(front_scan_topic_, qos);
        }
        
        // Timer to periodically update parameters
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000/frequency_),
            std::bind(&ObstacleDectSidesNode::update_params, this));

        RCLCPP_INFO(this->get_logger(), "Laser warning node started. 😊");

        // tyx_add
        if(debug_){
            scan_csv_file_.open("/data/ductcleanrob/src/data/scan_data.csv", std::ios::app);
        }
        if(scan_csv_file_.is_open() && scan_csv_file_.tellp() == 0){
            scan_csv_file_ << "time,left_raw_K,left_raw_K_SlopeFilter,left_raw_K_SlopeFilter_Upgrade" << std::endl;
        }
    }

    ~ObstacleDectSidesNode(){
        if(scan_csv_file_.is_open()){
            scan_csv_file_.close();
        }
    }

private:
    void update_params()
    {
        this->get_parameter("sidesLaserAngle", sides_laser_angle_deg_);
        sides_laser_angle_ = sides_laser_angle_deg_ / 2.0;
    }

    template <typename It>
    inline float minFinite(It begin, It end,
                        float fallback = std::numeric_limits<float>::infinity())
    {
        float m = fallback;
        for (auto it = begin; it != end; ++it) {
            const float v = static_cast<float>(*it);
            if (std::isfinite(v)) {
                m = std::min(m, v);
            }
        }
        return m;
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        int total_samples = msg->ranges.size();
        double angle_min = msg->angle_min;
        double angle_increment = msg->angle_increment;
        double angle_max_deg = RAD2DEG(angle_min + (total_samples-1) * angle_increment); 

        vector<float> left_ranges_;     // 20°    
        vector<int> left_indices_;
        vector<float> right_ranges_;    // 20° 
        vector<int> right_indices_;    
        vector<float> front_ranges_;    // 62° 
        vector<int> front_indices_;
        vector<float> front_stop_ranges_;  // 20°
        vector<float> left_arm_ranges_;    // 4°
        vector<float> right_arm_ranges_;   // 4°

        for (int i = 0; i < total_samples; ++i)
        {
            double angle_deg = RAD2DEG(angle_min + i * angle_increment);
            // lslidar 镭神激光雷达  LSlidar 0~180 左侧 180~360 右侧
            // if((angle_max_deg - 10)<= angle_deg || angle_deg <= 10){  // front_stop
            //     front_stop_ranges_.push_back(msg->ranges[i]);
            // }
            // if (((90-sides_laser_angle_) <= angle_deg) && (angle_deg <= (90+sides_laser_angle_))){ // 80~100 left                
            //     left_ranges_.push_back(msg->ranges[i]);
            //     left_indices_.push_back(i);
            // }else if(((270-sides_laser_angle_) <= angle_deg) && (angle_deg <= (270+sides_laser_angle_))){ // 260~280 right
            //     right_ranges_.push_back(msg->ranges[i]);
            //     right_indices_.push_back(i);
            // }else if((angle_max_deg - front_laser_angle_)<= angle_deg || angle_deg <= front_laser_angle_){  // front
            //     front_ranges_.push_back(msg->ranges[i]);
            //     front_indices_.push_back(i);
            // }
            // else{
            //     continue;
            // }

            // sllidar 思岚s2e激光雷达
            if(std::fabs(angle_deg) >= (170)){  // front_stop
                front_stop_ranges_.push_back(msg->ranges[i]);
            } 
            if(((90-2) <= angle_deg) && (angle_deg <= (90+2))){
                right_arm_ranges_.push_back(msg->ranges[i]);
            }
            if(((-90-2) <= angle_deg) && (angle_deg <= (-90+2))){
                left_arm_ranges_.push_back(msg->ranges[i]);
            }

            if (((90-sides_laser_angle_) <= angle_deg) && (angle_deg <= (90+sides_laser_angle_))){ // 85~95 right                
                right_ranges_.push_back(msg->ranges[i]);
                right_indices_.push_back(i);
            }else if(((-90-sides_laser_angle_) <= angle_deg) && (angle_deg <= (-90+sides_laser_angle_))){ // -95~-85 left
                left_ranges_.push_back(msg->ranges[i]);
                left_indices_.push_back(i);
            }else if(std::fabs(angle_deg) >= (180-front_laser_angle_)){ // front -180~-165 and 165~180
                front_ranges_.push_back(msg->ranges[i]);
                front_indices_.push_back(i);
            }
            else{
                continue;
            }
        }
        vector<std::pair<double, double>> right_points;
        for(size_t i=0; i<right_ranges_.size(); i++){
            if(!std::isfinite(right_ranges_[i])){
                continue;
            }
            float angle = RAD2DEG(angle_min + right_indices_[i] * angle_increment);
            float rad = (angle - 270) * M_PI / 180.0; // lslidar
            // float rad = (angle - 90) * M_PI / 180.0;    // sllidar
            float distance = right_ranges_[i];
            float x = distance*sin(rad);
            float y = distance*cos(rad);
            if(debug_){
                RCLCPP_INFO(this->get_logger(), "angle: %lf, distance: %lf", angle, distance);
                RCLCPP_INFO(this->get_logger(), "x: %lf, y: %lf", x, y);
            }
            right_points.push_back({x, y});

            // if(scan_csv_file_.is_open()){
            //     scan_csv_file_ << std::fixed << std::setprecision(9)
            //                    << this->get_clock()->now().seconds() << ","                
            //                    << angle  << "," << x << "," << y << std::endl;
            //     RCLCPP_INFO(this->get_logger(),"Successfully record Scan!");
            // }
        }

        double right_raw_K = calK(right_points);  // 原始斜率
        double right_smooth_K = slope_filter_right_.filter(right_raw_K);  // 平滑后的斜率
        double right_angle_k  = atan(right_smooth_K) * 180.0 / M_PI;
        right_points.clear();

        vector<std::pair<double, double>> left_points;
        for(size_t i=0; i<left_ranges_.size(); i++){
            if(!std::isfinite(left_ranges_[i])){
                continue;
            }
            float angle = RAD2DEG(angle_min + left_indices_[i] * angle_increment);
            float rad = (90-angle) * M_PI / 180.0; // lslidar
            // float rad = (-angle-90) * M_PI / 180.0; //sllidar
            float distance = left_ranges_[i];
            float x = distance*sin(rad);
            float y = distance*cos(rad);
            if(debug_){
                RCLCPP_INFO(this->get_logger(), "angle: %lf, distance: %lf", angle, distance);
                RCLCPP_INFO(this->get_logger(), "x: %lf, y: %lf", x, y);
            }
            left_points.push_back({x, y});
        }

        double left_raw_K = calK(left_points);  // 原始斜率
        double left_smooth_K = slope_filter_left_.filter(left_raw_K);  // 平滑后的斜率
        // double left_smooth_K_upgrade = slope_filter_left_upgrade_.filter(left_raw_K); // 优化平滑后的斜率
        double left_angle_k  = atan(left_smooth_K) * 180.0 / M_PI;
        left_points.clear();

        // if(scan_csv_file_.is_open()){
        //     scan_csv_file_ << std::fixed << std::setprecision(9)
        //                    << this->get_clock()->now().seconds() << ","                
        //                    << left_raw_K  << "," << left_smooth_K << "," << left_smooth_K_upgrade << std::endl;
        //     RCLCPP_INFO(this->get_logger(),"Successfully record Scan!");
        // }
        
        if(debug_){
            RCLCPP_INFO(this->get_logger(), "right_angle_k: %lf", right_angle_k);
            RCLCPP_INFO(this->get_logger(), "left_angle_k: %lf", left_angle_k);
            RCLCPP_INFO(this->get_logger(), "---------------------------");
        }

        // 发布 sides_obstacle_scan（两侧视野的雷达数据）
        if(debug_){
            if (!left_ranges_.empty())
            {
                sensor_msgs::msg::LaserScan filtered_msg;
                filtered_msg.header = msg->header;
                filtered_msg.angle_min = angle_min + left_indices_.front() * angle_increment;
                filtered_msg.angle_max = angle_min + left_indices_.back() * angle_increment;
                filtered_msg.angle_increment = angle_increment;
                filtered_msg.time_increment = msg->time_increment;
                filtered_msg.scan_time = msg->scan_time;
                filtered_msg.range_min = msg->range_min;
                filtered_msg.range_max = msg->range_max;
                filtered_msg.ranges = left_ranges_;

                left_scan_pub_->publish(filtered_msg);
            }

            if (!right_ranges_.empty())
            {
                sensor_msgs::msg::LaserScan filtered_msg;
                filtered_msg.header = msg->header;
                filtered_msg.angle_min = angle_min + right_indices_.front() * angle_increment;
                filtered_msg.angle_max = angle_min + right_indices_.back() * angle_increment;
                filtered_msg.angle_increment = angle_increment;
                filtered_msg.time_increment = msg->time_increment;
                filtered_msg.scan_time = msg->scan_time;
                filtered_msg.range_min = msg->range_min;
                filtered_msg.range_max = msg->range_max;
                filtered_msg.ranges = right_ranges_;

                right_scan_pub_->publish(filtered_msg);
            }

            if (!front_ranges_.empty())
            {
                sensor_msgs::msg::LaserScan filtered_msg;
                filtered_msg.header = msg->header;
                filtered_msg.angle_min = angle_min + front_indices_.front() * angle_increment;
                filtered_msg.angle_max = angle_min + front_indices_.back() * angle_increment;
                filtered_msg.angle_increment = angle_increment;
                filtered_msg.time_increment = msg->time_increment;
                filtered_msg.scan_time = msg->scan_time;
                filtered_msg.range_min = msg->range_min;
                filtered_msg.range_max = msg->range_max;
                filtered_msg.ranges = front_ranges_;

                front_scan_pub_->publish(filtered_msg);
            }
            RCLCPP_INFO(this->get_logger(), "left_ranges_size: %ld", left_ranges_.size());
            RCLCPP_INFO(this->get_logger(), "right_ranges_size: %ld", right_ranges_.size());
            RCLCPP_INFO(this->get_logger(), "front_ranges_: %ld", front_ranges_.size());
        }

        float left_min_dist = minFinite(left_ranges_.begin(), left_ranges_.end());

        float right_min_dist = minFinite(right_ranges_.begin(), right_ranges_.end());

        float front_min_dist = minFinite(front_ranges_.begin(), front_ranges_.end());

        float front_stop_min_dist = minFinite(front_stop_ranges_.begin(), front_stop_ranges_.end());

        float left_arm_min_dist = minFinite(left_arm_ranges_.begin(), left_arm_ranges_.end());

        float right_arm_min_dist = minFinite(right_arm_ranges_.begin(), right_arm_ranges_.end());
        
        obstacle_dect_msgs::msg::ObstacleInfo obstacle_info_msg;
        obstacle_info_msg.left_obs_min_dist = float(left_min_dist);
        obstacle_info_msg.right_obs_min_dist = float(right_min_dist);
        obstacle_info_msg.front_obs_min_dist = float(front_min_dist);
        obstacle_info_msg.front_stop_min_dist = float(front_stop_min_dist); // zgp add new
        obstacle_info_msg.left_angle_k = 3.0-float(left_angle_k);
        obstacle_info_msg.right_angle_k = float(right_angle_k + 3.0);
        obstacle_info_msg.left_arm_min_dist = float(left_arm_min_dist);
        obstacle_info_msg.right_arm_min_dist = float(right_arm_min_dist);
        if(debug_){
            RCLCPP_INFO(this->get_logger(), "left_obs_min_dist: %lf", obstacle_info_msg.left_obs_min_dist);
            RCLCPP_INFO(this->get_logger(), "right_obs_min_dist: %lf", obstacle_info_msg.right_obs_min_dist);
            RCLCPP_INFO(this->get_logger(), "front_obs_min_dist: %lf", obstacle_info_msg.front_obs_min_dist);
            RCLCPP_INFO(this->get_logger(), "left_angle_k: %lf", obstacle_info_msg.left_angle_k);
            RCLCPP_INFO(this->get_logger(), "right_angle_k: %lf", obstacle_info_msg.right_angle_k);
        }
        sides_obstacle_info_pub_->publish(obstacle_info_msg);
    }

    double calK(vector<std::pair<double, double>> points){
        size_t N = points.size();
        double k=0., b=0.;
        double sum_x = 0.0, sum_y = 0.0;
        double sum_x2 = 0.0, sum_xy = 0.0;

        for (const auto& p : points) {
            double x = p.first;
            double y = p.second;
            sum_x += x;
            sum_y += y;
            sum_x2 += x * x;
            sum_xy += x * y;
        }

        double denominator = N * sum_x2 - sum_x * sum_x;

        if (denominator == 0.0) {
            RCLCPP_WARN(this->get_logger(), "无法拟合直线: 分母为0");
            return -1;
        }

        k = (N * sum_xy - sum_x * sum_y) / denominator;
        b = (sum_y - k * sum_x) / N;
        if(debug_){
            RCLCPP_INFO(this->get_logger(), "拟合直线: y = %.6f * x + %.6f", k, b);
            RCLCPP_INFO(this->get_logger(), "斜率: k = %.6f", k);
        }
        return k;
    }

    // Parameters
    double sides_laser_angle_deg_=0., front_laser_angle_deg_=0.;
    int frequency_=0;
    float sides_laser_angle_=0., front_laser_angle_=0.;
    string scan_topic_, dist_topic_;
    string left_scan_topic_, right_scan_topic_, front_scan_topic_;
    bool debug_=false;

    // ROS interfaces
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr buzzer_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr left_scan_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr right_scan_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr front_scan_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<obstacle_dect_msgs::msg::ObstacleInfo>::SharedPtr sides_obstacle_info_pub_;

    // SlopeFilter slope_filter_left_{20};
    // SlopeFilter slope_filter_right_{20};
    SlopeFilterUpgrade slope_filter_left_{30.0, 1.6, 0.08, 1.8};
    SlopeFilterUpgrade slope_filter_right_{30.0, 1.6, 0.08, 1.8};

    std::ofstream scan_csv_file_;

};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ObstacleDectSidesNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}