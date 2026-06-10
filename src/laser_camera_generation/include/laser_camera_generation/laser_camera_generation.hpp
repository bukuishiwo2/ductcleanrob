#define __LASER_CAMERA_GENERATION

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <cmath>
#include <vector>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <opencv2/core.hpp>
#include <opencv2/core/eigen.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/calib3d.hpp>

using namespace std;

namespace laser_camera_generation
{
class LaserCameraGeneration : public rclcpp::Node
{
private:
    // 参数
    std::string extrinsics_yaml_;
    std::string laser_frame_;
    std::string camera_frame_;
    std::string pub_scan_cloud_topic_;
    double range_cutoff_;
    double laser_angle_;
    bool broadcast_tf_=false;
    bool use_inverse_=false;

    // 外参定义并初始化一个 4×4 的 double 型矩阵 T_lc_ 为单位阵
    Eigen::Matrix4d T_lc_{Eigen::Matrix4d::Identity()};
    // Eigen::Matrix4d T_cl_{Eigen::Matrix4d::Identity()};

    // tf
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_transform_listener_;

    // 通信
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_cail_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    bool loadExtrinsics(const std::string& yaml_path, Eigen::Matrix4d& T_lc);
    void printMatrix(const Eigen::Matrix4d& T, const std::string& name);
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
    void TranScanToPoints(const sensor_msgs::msg::LaserScan::SharedPtr& scan_in, 
        std::vector<Eigen::Vector3d>& Points);
public:
    LaserCameraGeneration(string node_name);
    ~LaserCameraGeneration();
};

}