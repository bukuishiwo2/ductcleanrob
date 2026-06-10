#include <memory>
#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "std_msgs/msg/bool.hpp"
#include "geometry_msgs/msg/point.hpp"
#include <std_msgs/msg/int32.hpp>

// TF2
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

// Eigen
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>

// PCL
#include "pcl_conversions/pcl_conversions.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl/filters/voxel_grid.h"
#include "pcl/filters/passthrough.h"
#include "pcl/filters/statistical_outlier_removal.h"
#include "pcl/segmentation/extract_clusters.h"
#include "pcl/common/common.h"
#include "pcl/common/transforms.h"
#include <pcl/common/pca.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>

// visual
#include <visualization_msgs/msg/marker.hpp>

// 与 map_obstacle_unified 共用的障碍点消息
#include "obstacle_dect_msgs/msg/map_obstacle_point.hpp"

using namespace std;
using namespace std::chrono_literals;


class DistanceFilter {
private:
    float last_valid_dist_ = -1.0;  // 上一次的有效距离
    int outlier_count_ = 0;         // 连续异常值计数器
    
    const float JUMP_THRESHOLD = 0.03; // 要求的 0.03m 阈值
    const int MAX_OUTLIER_TOLERANCE = 10; // 如果连续10帧都跳变，则认为是真实移动，强制更新
    const float SMOOTH_FACTOR = 0.6;   // 平滑系数 (0~1)，越大越信任旧值

public:
    float update(float raw_dist) {
        if (last_valid_dist_ < 0) {
            last_valid_dist_ = raw_dist;
            return raw_dist;
        }

        float diff = std::abs(raw_dist - last_valid_dist_);

        if (diff > JUMP_THRESHOLD) {
            outlier_count_++;
            
            if (outlier_count_ > MAX_OUTLIER_TOLERANCE) {
                last_valid_dist_ = raw_dist;
                outlier_count_ = 0;
                return raw_dist;
            } else {
                return -1.0; 
            }
        } 
        else {
            last_valid_dist_ = last_valid_dist_ * SMOOTH_FACTOR + raw_dist * (1.0 - SMOOTH_FACTOR);
            outlier_count_ = 0;
            return last_valid_dist_;
        }
    }

    float get_last_valid_dist_(){
        return last_valid_dist_;
    }

    void reset() {
        last_valid_dist_ = -1.0;
        outlier_count_ = 0;
    }
};


class Point3DFilter {
private:
    float last_x = 0.0, last_y = 0.0, last_z = 0.0;
    bool initialized = false;
    int jump_count = 0;
    
    const float ALPHA = 0.6f;    
    const float JUMP_THRES = 0.1f; 
    const int MAX_JUMP_COUNT = 10;   

public:
    struct FilteredResult {
        float x, y, z;
        bool valid;
    };

    FilteredResult update(float raw_x, float raw_y, float raw_z) {
        if (!initialized) {
            last_x = raw_x; last_y = raw_y; last_z = raw_z;
            initialized = true;
            return {raw_x, raw_y, raw_z, true};
        }

        float dist_diff = std::sqrt(pow(raw_x - last_x, 2) + 
                                    pow(raw_y - last_y, 2) + 
                                    pow(raw_z - last_z, 2));

        if (dist_diff > JUMP_THRES) {
            jump_count++;
            if (jump_count < MAX_JUMP_COUNT) {
                return {last_x, last_y, last_z, false}; 
            } else {
                last_x = raw_x; last_y = raw_y; last_z = raw_z;
                jump_count = 0;
                return {raw_x, raw_y, raw_z, true};
            }
        }

        jump_count = 0;
        last_x = last_x * ALPHA + raw_x * (1.0f - ALPHA);
        last_y = last_y * ALPHA + raw_y * (1.0f - ALPHA);
        last_z = last_z * ALPHA + raw_z * (1.0f - ALPHA);

        return {last_x, last_y, last_z, true};
    }

    void reset() { initialized = false; }
};

struct BoxDimension 
{
    float width;
    float height;
    float angle;
    Eigen::Vector3f center;
};

class DepressionDetector : public rclcpp::Node
{
struct pointInfo{
    float x=0.;
    float y=0.;
    float z=0.;
    float distance=0.;
};

struct VoxelAccum
{
  float sx{0.f}, sy{0.f}, sz{0.f};
  uint32_t n{0};
};

public:
    DepressionDetector();
    ~DepressionDetector();

private:
    // ===== TF cache =====
    geometry_msgs::msg::TransformStamped cached_tf_;
    Eigen::Matrix3f cached_R_{Eigen::Matrix3f::Identity()};
    Eigen::Vector3f cached_t_{Eigen::Vector3f::Zero()};
    rclcpp::Time last_tf_update_{0, 0, RCL_ROS_TIME};
    bool tf_valid_{false};

    // TF update hz 
    double tf_update_period_s_{0.05};  // 20 Hz

    // ===== ROI + voxel params =====
    float voxel_size_{0.05f};  // 体素边长：5cm（避障常用，可改 0.02/0.1）
    int sample_stride_{1};     // 可选：跳点采样，1=不跳，2=每2个点取1个（进一步降CPU）

    // “高度以下”过滤：默认 optical frame（y 向下为正） -> y > 0
    bool assume_optical_frame_{true};

    // ===== Reuse containers =====
    std::unordered_map<uint64_t, VoxelAccum> voxel_map_;

    // 输出点云（体素后、并已变换到 target_frame_）
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_transformed_{new pcl::PointCloud<pcl::PointXYZ>};

    // tf2
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    // sub point cloud
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    /**
     * @brief 巡线模式订阅：用于在选点时合成"角点"特征点。
     *        - 1 = 左巡线 → 在最近聚类内取 y 最大的点（最靠左）
     *        - 3 = 右巡线 → 在最近聚类内取 y 最小的点（最靠右）
     *        - 2/0/其他  = 维持原最近 x 行为（聚类内取 x 最小的真实点）
     */
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr operation_mode_sub_;
    // pub 
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr air_vent_info_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filter_point_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
    /**
     * @brief 把检测到的"底部空洞/凹陷"打包成与栅格障碍同构的 MapObstaclePoint
     *        发给 map_obstacle_unified，让空洞与栅格障碍走同一套触发/退避状态机。
     */
    rclcpp::Publisher<obstacle_dect_msgs::msg::MapObstaclePoint>::SharedPtr depression_obs_pt_pub_;
    rclcpp::TimerBase::SharedPtr cloudProcessing_;
    
    pointInfo pts_;
    pointInfo min_x_pt_;
    double z_min_=0., z_max_=0.;
    float stop_y_=0.;
    std::string target_frame_;
    /**
     * @brief 用于把 base 系下的空洞点反算回 map 坐标系，
     *        填充 MapObstaclePoint.map_pt（与栅格检测节点保持同构）。
     */
    std::string map_frame_;
    /**
     * @brief depression_detector 发布的 MapObstaclePoint 与栅格检测器同构，
     *        depression_obstacle_topic_ 默认指向 "depth/depression_obstacle_point"。
     */
    std::string depression_obstacle_topic_;
    /**
     * @brief 缓存最近一次 PCA 计算得到的空洞横向跨度（m）。
     *        触发避障状态机的退避阈值需要它，参考 map_obstacle_avoiding 中
     *        running_odom > R_L + obstacle_width + 0.1 这条退出条件。
     */
    float last_obstacle_width_ = 0.10f;
    /**
     * @brief 当 PCA 长时间没更新时，宽度回退到 fallback 防止过期数据误导上层。
     */
    double obstacle_width_max_age_s_ = 1.0;
    rclcpp::Time last_width_stamp_{0, 0, RCL_ROS_TIME};
    /**
     * @brief 当 PCA 还从未跑过时使用的兜底宽度（m）。
     */
    float fallback_obstacle_width_ = 0.10f;
    size_t min_depression_points_=0;
    int frequency_=0, operation_mode_=0;
    sensor_msgs::msg::PointCloud2::SharedPtr point_cloud_;
    float robot_length_=0.46;
    float cam_height = 0.20;
    float cam_v = tan(36.5 / 180 * M_PI);
    bool visual_=false;
    float min_stop_dist_ = 0.30;
    size_t setMinClusterSize_=0;
    float setClusterRange_=0.;
    float y_min_=0.;
    float y_max_=2.;
    float fx_ = 692.67, fy_ = 693.03, cx_ = 644.26, cy_ = 362.54;
    bool init_camera_info_ = false;

    // constexpr 编译期常量
    static constexpr int32_t kIndexOffset_ = 1 << 20;     // 1,048,576
    static constexpr uint32_t kIndexMask_  = (1u << 21) - 1u;
    static inline uint64_t packVoxelKey(int32_t ix, int32_t iy, int32_t iz);

    DistanceFilter dis_filter_;
    Point3DFilter pt_filter_;

    // func
    void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
    /**
     * @brief 巡线模式回调：仅缓存 operation_mode_，由选点循环消费。
     *        模式语义参见 operation_mode_sub_ 的注释。
     */
    void operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg);
    void extractObsPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr cloud);
    void pubFilteredPoints(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered);
    void setAirVentInfo(bool air_vent);
    void visualization(const pointInfo pts, size_t index);
    void realTimeProcessing();
    bool updateTransformCache(const std::string& src_frame, const rclcpp::Time& now);
    BoxDimension calculateCorrectedDimensions(const pcl::PointCloud<pcl::PointXYZ>::Ptr& plane_cloud, const Eigen::Vector3f& normal);
    /**
     * @brief 由聚类结果拟合空洞底面，返回 PCA 测得的横向尺寸。
     *        返回值的 width=0 表示样本太少或 PCA 失败，调用方应忽略。
     */
    BoxDimension RANSACSegment(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud);
    /**
     * @brief 把当前空洞检测结果打包成 MapObstaclePoint 并发布。
     *        - flag_obstacle=true  时填充实际的 base/map 坐标与宽度；
     *        - flag_obstacle=false 时仅发布"清空"消息，让上层退出避障；
     *        话题与栅格检测器解耦（独立 topic），避免覆盖原检测信号。
     */
    void publishDepressionObstacle(bool flag_obstacle,
                                   float base_x, float base_y,
                                   float base_min_distance,
                                   float obstacle_width,
                                   const rclcpp::Time& stamp);
};