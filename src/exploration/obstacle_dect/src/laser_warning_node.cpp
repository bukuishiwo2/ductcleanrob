/**
 * @file laser_warning_node.cpp
 * @brief 激光雷达障碍物预警节点
 *
 * 功能概述：
 *   订阅激光雷达原始扫描数据，将扫描角度划分为前方、左侧、右侧三个区域，
 *   分别计算各区域内最近障碍物距离，并发布 LaserWarning 消息供下游模块使用。
 *   支持 debug 模式下发布前方视野的过滤后雷达数据用于 RViz 可视化。
 *
 * 话题订阅：
 *   - scan_topic（默认 "scan"）：激光雷达原始扫描数据
 *
 * 话题发布：
 *   - ObstacleMinDist_topic（默认 "/ObstacleMinDist"）：前/左/右三方向最近障碍距离
 *   - warning_scan_topic（默认 "/warning_scan"）：前方视野过滤后的雷达数据（debug模式）
 *
 * 参数：
 *   - LaserAngle：前方检测总角度（度），默认 62.0，半角为 31°
 *   - scan_topic：雷达话题名
 *   - ObstacleMinDist_topic：距离发布话题名
 *   - warning_scan_topic：过滤雷达发布话题名
 *   - frequency：定时器频率（Hz），默认 10
 *   - debug：是否开启调试输出，默认 false
 */

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "obstacle_dect_msgs/msg/laser_warning.hpp"

#include <vector>
#include <cmath>
#include <algorithm>

using namespace std;

// 弧度转角度宏
#define RAD2DEG(x) ((x) * 180.0 / M_PI)

class LaserWarningNode : public rclcpp::Node
{
public:
    LaserWarningNode()
        : Node("laser_warning_node")
    {
        // 声明 ROS 参数及默认值
        this->declare_parameter("LaserAngle", 62.0);                          // 前方检测总角度（度）
        this->declare_parameter("scan_topic", "scan");                        // 雷达话题
        this->declare_parameter("ObstacleMinDist_topic", "/ObstacleMinDist"); // 距离发布话题
        this->declare_parameter("warning_scan_topic", "/warning_scan");       // 过滤雷达发布话题
        this->declare_parameter("frequency", 10);                             // 定时器频率
        this->declare_parameter("debug", false);                              // 调试模式

        // 读取参数
        this->get_parameter("LaserAngle", laser_angle_deg_);
        this->get_parameter("scan_topic", scan_topic_);
        this->get_parameter("ObstacleMinDist_topic", dist_topic_);
        this->get_parameter("warning_scan_topic", warning_topic_);
        this->get_parameter("frequency", frequency_);
        this->get_parameter("debug", debug_);

        // 前方半角 = 总角度 / 2，用于判断某个角度是否属于前方区域
        front_laser_angle_ = laser_angle_deg_ / 2;

        auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

        // 订阅激光雷达原始数据
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            scan_topic_, qos,
            std::bind(&LaserWarningNode::scan_callback, this, std::placeholders::_1));

        // 发布三方向最近障碍距离
        dist_pub_ = this->create_publisher<obstacle_dect_msgs::msg::LaserWarning>(dist_topic_, qos);

        // 发布前方过滤后的雷达数据（debug 模式下使用）
        filtered_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(warning_topic_, qos);

        // 定时器：定期重新读取参数（支持运行时动态修改 LaserAngle）
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000/frequency_),
            std::bind(&LaserWarningNode::update_params, this));

        RCLCPP_INFO(this->get_logger(), "Laser warning node started.");
    }

private:
    /**
     * @brief 定时器回调：动态更新 LaserAngle 参数
     *
     * 允许在节点运行期间通过 ros2 param set 修改检测角度，无需重启节点。
     */
    void update_params()
    {
        this->get_parameter("LaserAngle", laser_angle_deg_);
    }

    /**
     * @brief 激光雷达扫描数据回调
     *
     * 处理流程：
     *   1. 遍历所有扫描点，按角度分配到前方/左侧/右侧三个区域
     *   2. 各区域取有效（有限值）距离中的最小值
     *   3. 减去机器人本体偏移量（前方 0.08m，左右 0.17m）后发布
     *   4. debug 模式下额外发布前方视野的过滤雷达数据
     *
     * 角度划分规则（sllidar，0° 为正前方，顺时针为正）：
     *   - 前方：|angle| > (180 - front_laser_angle_)，即接近 ±180° 的区域
     *   - 左侧：-149° ~ -85°
     *   - 右侧：85° ~ 149°
     *
     * @param msg 激光雷达原始扫描消息
     */
    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        int total_samples = msg->ranges.size();   // 总扫描点数
        double angle_min = msg->angle_min;        // 起始角度（弧度）
        double angle_increment = msg->angle_increment; // 角度步长（弧度）
        // 最大角度（度），用于部分注释掉的 LSlidar 逻辑（当前未使用）
        double angle_max_deg = RAD2DEG(angle_min + (total_samples-1) * angle_increment);

        // 三个方向的距离数据和对应索引
        std::vector<float> front_ranges;
        std::vector<int> front_indices;
        std::vector<float> left_ranges;
        std::vector<int> left_indices;
        std::vector<float> right_ranges;
        std::vector<int> right_indices;

        // 遍历所有扫描点，按角度分区
        for (int i = 0; i < total_samples; ++i)
        {
            // 当前点的角度（度）
            double angle_deg = RAD2DEG(angle_min + i * angle_increment);

            // ---- sllidar 角度划分 ----
            // 前方区域：|angle_deg| > (180 - front_laser_angle_)
            // 即角度绝对值接近 180° 的区域（正前方在 ±180° 附近）
            if(std::fabs(angle_deg) > (180-front_laser_angle_))
            {
                front_ranges.push_back(msg->ranges[i]);
                front_indices.push_back(i);
            }
            // 左侧区域：-149° ~ -85°
            else if(((-149) <= angle_deg) && (angle_deg <= -85))
            {
                left_ranges.push_back(msg->ranges[i]);
                left_indices.push_back(i);
            }
            // 右侧区域：85° ~ 149°
            else if((85 <= angle_deg) && (angle_deg <= 149))
            {
                right_ranges.push_back(msg->ranges[i]);
                right_indices.push_back(i);
            }
            else
            {
                continue; // 其他角度不处理
            }
        }

        // debug 模式：发布前方视野的过滤后雷达数据，用于 RViz 可视化
        if(debug_)
        {
            if (!front_ranges.empty())
            {
                sensor_msgs::msg::LaserScan filtered_msg;
                filtered_msg.header = msg->header;
                // 重建前方区域的角度范围
                filtered_msg.angle_min = angle_min + front_ranges.front() * angle_increment;
                filtered_msg.angle_max = angle_min + front_ranges.back() * angle_increment;
                filtered_msg.angle_increment = angle_increment;
                filtered_msg.time_increment = msg->time_increment;
                filtered_msg.scan_time = msg->scan_time;
                filtered_msg.range_min = msg->range_min;
                filtered_msg.range_max = msg->range_max;
                filtered_msg.ranges = front_ranges;
                filtered_scan_pub_->publish(filtered_msg);
            }
        }

        // 计算左侧最近障碍距离（过滤 inf/nan）
        float left_min_dist = std::numeric_limits<float>::infinity();
        for (float left_range : left_ranges)
        {
            if (std::isfinite(left_range))
            {
                left_min_dist = std::min(left_min_dist, left_range);
            }
        }

        // 计算右侧最近障碍距离（过滤 inf/nan）
        float right_min_dist = std::numeric_limits<float>::infinity();
        for (float right_range : right_ranges)
        {
            if (std::isfinite(right_range))
            {
                right_min_dist = std::min(right_min_dist, right_range);
            }
        }

        // 计算前方最近障碍距离（过滤 inf/nan）
        float front_min_dist = std::numeric_limits<float>::infinity();
        for (float front_range : front_ranges)
        {
            if (std::isfinite(front_range))
            {
                front_min_dist = std::min(front_min_dist, front_range);
            }
        }

        // 构建并发布 LaserWarning 消息
        // 减去机器人本体到雷达的安装偏移量，得到障碍物到机器人边缘的实际距离
        obstacle_dect_msgs::msg::LaserWarning dist_msg;
        dist_msg.front_obs_min_dist = std::max(0.0f, front_min_dist - 0.08f);  // 前方偏移 0.08m
        dist_msg.left_obs_min_dist  = std::max(0.0f, left_min_dist  - 0.17f);  // 左侧偏移 0.17m
        dist_msg.right_obs_min_dist = std::max(0.0f, right_min_dist - 0.17f);  // 右侧偏移 0.17m

        if(debug_)
        {
            RCLCPP_INFO(this->get_logger(), "front_obs_min_dist=%.6f", dist_msg.front_obs_min_dist);
            RCLCPP_INFO(this->get_logger(), "left_obs_min_dist=%.6f",  dist_msg.left_obs_min_dist);
            RCLCPP_INFO(this->get_logger(), "right_obs_min_dist=%.6f", dist_msg.right_obs_min_dist);
        }

        dist_pub_->publish(dist_msg);
    }

    // ---- 参数 ----
    double laser_angle_deg_  = 0.;  // 前方检测总角度（度）
    double front_laser_angle_= 0.;  // 前方检测半角（度）= laser_angle_deg_ / 2
    string scan_topic_;              // 雷达话题名
    string dist_topic_;              // 距离发布话题名
    string warning_topic_;           // 过滤雷达发布话题名
    bool   debug_     = false;       // 调试模式开关
    int    frequency_ = 0;           // 定时器频率（Hz）

    // ---- ROS 接口 ----
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;          // 雷达订阅
    rclcpp::Publisher<obstacle_dect_msgs::msg::LaserWarning>::SharedPtr dist_pub_;   // 距离发布
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr filtered_scan_pub_;    // 过滤雷达发布
    rclcpp::TimerBase::SharedPtr timer_;                                              // 参数更新定时器
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LaserWarningNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
