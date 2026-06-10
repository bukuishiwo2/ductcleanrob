#include <vector>
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include "obstacle_dect_msgs/msg/map_obstacle_point.hpp"
#include "std_msgs/msg/int32.hpp"
#include <std_msgs/msg/bool.hpp>
#include "rtabmap_msgs/msg/odom_info.hpp"
#include "std_srvs/srv/empty.hpp"
#include "obstacle_dect_msgs/msg/local_obstacles_info.hpp"
#include "obstacle_dect_msgs/msg/robot_control.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include <fstream> 

using namespace std::chrono_literals;

namespace ductcleanrob_explore
{
class mapObstacleDect : public rclcpp::Node
{
struct robot_control_info{
    uint8_t clean_area [4];
    bool debug=false;
    bool re_measurement=false;
    bool auto_mode=false;
    bool pause=false;
};
public:
    mapObstacleDect();
    ~mapObstacleDect();
private:
    // pub
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr front_obs_pub_;
    rclcpp::Publisher<obstacle_dect_msgs::msg::MapObstaclePoint>::SharedPtr map_obs_pt_pub_;
    // sub
    rclcpp::Subscription<rtabmap_msgs::msg::OdomInfo>::SharedPtr rtabOdom_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rtabmap_mode_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr operation_mode_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::LocalObstaclesInfo>::SharedPtr local_obstacles_info_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::RobotControl>::SharedPtr robot_control_sub_;
    // service client
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_odom_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_map_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_pause_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_resume_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_odom_pause_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_odom_resume_client_;
    // time callback
    rclcpp::TimerBase::SharedPtr front_scan_timer_;
    rclcpp::Time manual_mode_start_time_;
    // var
    std::string map_topic_;
    enum class Side { LEFT, RIGHT, MIXED, UNKNOWN };
    double rect_length_=0., frequency_=0.;
    double robot_left_width_=0., robot_right_width_=0.;
    double rect_left_width_=0., rect_right_width_=0.;
    int occ_thresh_=40, stride_=1, operation_mode_=0;
    bool debug_=false, odom_info_lost_=false, odom_info_init_=false;
    bool rtabmap_pause_init=false, rtabmap_resume_init=false;
    int filter_obstacle_points_=0;
    bool rtabmap_init_=true;
    bool local_avoiding_=false;
    bool clean_area_empty_=false;
    rclcpp::Time last_avoiding_time_;
    rclcpp::Time last_local_avoiding_time_;
    nav_msgs::msg::OccupancyGrid::SharedPtr map_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    std::ofstream obstacles_point_csv_file_;
    robot_control_info robot_control_info_;
    bool robot_control_init_=false;
    // Callback
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr map);
    void operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg);
    void rtabOdomInfoCallback(const rtabmap_msgs::msg::OdomInfo::SharedPtr msg);
    void rtabmapModeCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void localObsInfoCallback(const obstacle_dect_msgs::msg::LocalObstaclesInfo::SharedPtr msg);
    void robotControlCallback(const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg);
    // Fun
    void rtabmapRequest(rclcpp::Client<std_srvs::srv::Empty>::SharedPtr client);
    void setMapObsPtsInfo(bool flag_obstacle, float map_pt_x, float map_pt_y, float base_pt_x, 
        float base_pt_y, float min_dist, float width);
    geometry_msgs::msg::Point cellCenterToWorld(int gx, int gy) const;
    void visualizeFrontRectObstacles(const std::vector<geometry_msgs::msg::Point>& pts,
            double length_m, double left_width_m, double right_width_m);
    double yawFromQuat(const geometry_msgs::msg::Quaternion &q);
    bool findObstaclesInFrontRect(double length_m,
                                    double left_width_m,
                                    double right_width_m,
                                    std::vector<geometry_msgs::msg::Point> &pts_in_map,
                                    int8_t occ_thresh,
                                    int stride);
    bool pickFrontEdgeObstacle(const std::vector<geometry_msgs::msg::Point>& pts_in_map,
                            geometry_msgs::msg::Point& chosen_in_map,
                            Side& side); // 在矩形内的障碍点（map坐标）中，按“左/右侧规则”挑选一个点
    void visualizePickedObstacle(const geometry_msgs::msg::Point& p_in_map,
                                Side side); // 可视化被选中的点（一个小球）
    bool findMinDistanceObstacle(const std::vector<geometry_msgs::msg::Point>& pts_in_map, 
        geometry_msgs::msg::Point& min_map_pt, 
        geometry_msgs::msg::Point& min_base_pt, 
        float& obstacle_width); // 查找到矩形内距离机器人最近的障碍点
    std::pair<bool, double> fitLineAndGetSlope(const std::vector<geometry_msgs::msg::Point>& pts_in_map) const; // 拟合直线并计算斜率
    bool transformPoint(const geometry_msgs::msg::Point& p_in_map, 
        geometry_msgs::msg::Point& tf_point, 
        std::string frame_id, std::string target_frame_id) const; // 坐标点转换坐标系
    void visualizeMinDistancePoint(const geometry_msgs::msg::Point& p_in_map); // 可视化距离机器人最近的障碍点
    void start();
    void findObsAndVisual();
    void initRTABMap();
    void pauseRTABMap();
    // time
    void dectFrontRectTimerCb();  // 定时器回调
}; // class
}  // namespace