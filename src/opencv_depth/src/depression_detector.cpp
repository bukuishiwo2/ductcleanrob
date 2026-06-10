/**
 * @file depression_detector.cpp
 * @brief 基于深度点云的"地面凹陷/空洞"检测节点
 *
 * 50Hz 主循环 realTimeProcessing → extractObsPointCloud 完整 pipeline：
 *
 *   1) 取 /camera/depth/points 点云 + 相机帧 → base_footprint 的 TF 缓存
 *   2) 体素降采样（voxel_size，默认 0.05m）
 *      ── 在原始相机光学帧内 z/y ROI 后做 voxel hash 累积，再统一变换到 base
 *   3) z 方向直通滤波（z_min~z_max）：只保留地面以下的"凹陷区间"点
 *   4) StatisticalOutlierRemoval：去除孤立飞点
 *   5) 欧式聚类：把空洞分成独立的 cluster
 *   6) 在每个 cluster 中：
 *        ① 危险走廊筛选 |y| < stop_width_y/2（默认走廊 ±0.5m）
 *        ② 取 base.x 最小的点作为该 cluster 的代表（最靠近车头）
 *      在所有 cluster 代表里再取 base.x 最小的，作为 raw_closest_pt
 *   7) RANSAC + PCA 估算空洞实际尺寸（obstacle_width）
 *   8) pt_filter_ 时序低通 → min_x_pt_（输出用最近点）
 *   9) dis_filter_ 异常剔除 → 异常帧丢掉但不主动 reset
 *  10) publishDepressionObstacle：与栅格通道同构的 MapObstaclePoint 上报
 *      （注意 base_pt.x 会做 -0.95 偏置，详见函数内注释）
 *  11) air_vent_info：紧邻空洞时通知摆臂模块让位（与避障状态机解耦）
 *
 * 与 map_obstacle_unified 的协作：
 *   本节点发布在 /depth/depression_obstacle_point；
 *   MapObstacleAvoiding::depressionObsPointCallback 订阅后会刷激活时间戳，
 *   触发"空洞优先"门控（参见 map_obstacle_unified.cpp 中的两层门控 + 上升沿夺权）。
 *   栅格通道与本通道解耦发布、独立栈，避免互相覆盖。
 *
 * 关键参数：
 *   - stop_width_y               危险走廊宽度，决定哪些 y 偏离的点被视为
 *                                  "在车体经过路径上"（默认 1.0m → 走廊±0.5m）
 *   - setMinClusterSize          欧式聚类最小点数，过滤噪声小空洞
 *   - setClusterRange            聚类邻域半径
 *   - min_depression_points      聚类前点云总数下限
 *   - min_stop_dist              air_vent 触发距离
 *   - obstacle_width_max_age_s   PCA 宽度的有效期，过期回退到
 *                                  fallback_obstacle_width
 *   - 硬编码 -0.95（publishDepressionObstacle）：base_pt.x 的安装/几何偏置
 */
#include <opencv_depth/depression_detector.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

DepressionDetector::DepressionDetector() : Node("depression_detector_node")
{
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    point_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/camera/depth/points", qos,
        std::bind(&DepressionDetector::pointCloudCallback, this, std::placeholders::_1));
    camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera/depth/camera_info", qos,
        std::bind(&DepressionDetector::cameraInfoCallback, this, std::placeholders::_1));
    // 巡线模式订阅：与 mapObstacleDect 保持同一话题与同一约定
    //   1=左巡线  2=中间模式  3=右巡线
    operation_mode_sub_ = this->create_subscription<std_msgs::msg::Int32>(
        "output/sbus/operation_mode", qos,
        std::bind(&DepressionDetector::operationModeCallback, this, std::placeholders::_1));
    
    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("depth/depression_marker", qos);
    filter_point_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("depth/filter_points", qos);
    air_vent_info_pub_ = this->create_publisher<std_msgs::msg::Bool>("depth/air_vent_info", qos);
    depression_obstacle_topic_ = this->declare_parameter<std::string>(
        "depression_obstacle_topic", "depth/depression_obstacle_point");
    depression_obs_pt_pub_ = this->create_publisher<obstacle_dect_msgs::msg::MapObstaclePoint>(
        depression_obstacle_topic_, qos);

    frequency_ = this->declare_parameter("frequency", 50.0);
    auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(1.0 / frequency_));
    cloudProcessing_ = this->create_wall_timer(
        period, std::bind(&DepressionDetector::realTimeProcessing, this));
    
    this->declare_parameter("ground_height_threshold", -0.20); 
    this->declare_parameter("stop_distance_x", 0.8); 
    this->declare_parameter("stop_width_y", 1.0);           
    this->declare_parameter("min_depression_points", 300);   
    this->declare_parameter("target_frame", "base_footprint");
    this->declare_parameter<std::string>("map_frame", "map");
    this->declare_parameter("z_min", -2.0);
    this->declare_parameter("z_max", -0.2);
    this->declare_parameter("min_stop_dist", 0.3);
    this->declare_parameter("setMinClusterSize", 200);
    this->declare_parameter("setClusterRange", 0.05);
    this->declare_parameter("voxel_size", 0.05);
    this->declare_parameter("sample_stride", 2);
    this->declare_parameter("assume_optical_frame", true);
    this->declare_parameter("tf_update_period_s", 0.1);
    this->declare_parameter("visual", true);
    this->declare_parameter<double>("obstacle_width_max_age_s", 1.0);
    this->declare_parameter<double>("fallback_obstacle_width", 0.10);

    this->get_parameter("z_min", z_min_);
    this->get_parameter("z_max", z_max_);
    this->get_parameter("stop_width_y", stop_y_);
    this->get_parameter("target_frame", target_frame_);
    this->get_parameter("map_frame", map_frame_);
    this->get_parameter("min_depression_points", min_depression_points_);
    this->get_parameter("setMinClusterSize", setMinClusterSize_);
    this->get_parameter("setClusterRange", setClusterRange_);
    this->get_parameter("min_stop_dist", min_stop_dist_);
    this->get_parameter("voxel_size", voxel_size_);
    this->get_parameter("sample_stride", sample_stride_);
    this->get_parameter("assume_optical_frame", assume_optical_frame_);
    this->get_parameter("tf_update_period_s", tf_update_period_s_);
    this->get_parameter("visual", visual_);
    this->get_parameter("obstacle_width_max_age_s", obstacle_width_max_age_s_);
    {
        double fb_w = 0.10;
        this->get_parameter("fallback_obstacle_width", fb_w);
        fallback_obstacle_width_ = static_cast<float>(fb_w);
        last_obstacle_width_ = fallback_obstacle_width_;
    }

    RCLCPP_INFO(this->get_logger(), "Depression Detector Initialized. 😊");
}

/**
 * @brief 析构：通知摆臂模块"当前没空洞"，避免节点退出后状态残留
 */
DepressionDetector::~DepressionDetector(){
    setAirVentInfo(false);
}

/**
 * @brief 50Hz 主循环：把最新一帧点云送入处理 pipeline
 *
 * 没收到点云时 throttle 警告但不返回错误，避免相机刚启动时刷屏。
 */
void DepressionDetector::realTimeProcessing(){
    if (!point_cloud_) {
       RCLCPP_WARN(this->get_logger(), "Not Received cloud!");
        return; 
    }
    extractObsPointCloud(point_cloud_);
}

/**
 * @brief 点云订阅回调：只缓存最新帧，处理由 50Hz 定时器拉取，避免在订阅
 *        线程上做重活影响 ROS2 executor 的其他回调。
 */
void DepressionDetector::pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
    point_cloud_ = msg;
}

/**
 * @brief 相机内参回调：缓存 fx/fy/cx/cy 备用（当前 pipeline 不直接用，
 *        但 init_camera_info_ 标志位预留给未来需要做"像素→3D 反投影"的逻辑）
 */
void DepressionDetector::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg){
    fx_ = msg->k[0];
    fy_ = msg->k[4];
    cx_ = msg->k[2];
    cy_ = msg->k[5];
    // RCLCPP_INFO(this->get_logger(), "fx_: %f, fy_: %f, cx_: %f, cy_: %f", fx_, fy_, cx_, cy_);
    init_camera_info_ = true;
}

/**
 * @brief 巡线模式回调：仅缓存 operation_mode_，由 extractObsPointCloud 内
 *        的选点循环消费。
 *
 *        - 1=左巡线 → "右下角"语义里取最左侧 y（max y）
 *        - 3=右巡线 → "右下角"语义里取最右侧 y（min y）
 *        - 2 / 0 / 其他 → 维持原 min x 行为（用最近 x 点的 y）
 *
 *        注意：本节点只是缓存值；具体合成逻辑在 extractObsPointCloud 第 5 步。
 */
void DepressionDetector::operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg){
    operation_mode_ = msg->data;
}

inline uint64_t DepressionDetector::packVoxelKey(int32_t ix, int32_t iy, int32_t iz){
    const uint64_t x = static_cast<uint32_t>(ix + kIndexOffset_) & kIndexMask_;
    const uint64_t y = static_cast<uint32_t>(iy + kIndexOffset_) & kIndexMask_;
    const uint64_t z = static_cast<uint32_t>(iz + kIndexOffset_) & kIndexMask_;
    return (x << 42) | (y << 21) | z;
}

bool DepressionDetector::updateTransformCache(const std::string& src_frame, const rclcpp::Time& now)
{
  if (tf_valid_ && (now - last_tf_update_).seconds() < tf_update_period_s_) {
    return true;
  }

  try {
    cached_tf_ = tf_buffer_->lookupTransform(
      target_frame_, src_frame, tf2::TimePointZero, std::chrono::milliseconds(5));

    const auto &tr = cached_tf_.transform.translation;
    const auto &rq = cached_tf_.transform.rotation;

    cached_t_ = Eigen::Vector3f(static_cast<float>(tr.x),
                               static_cast<float>(tr.y),
                               static_cast<float>(tr.z));

    Eigen::Quaternionf q(static_cast<float>(rq.w),
                         static_cast<float>(rq.x),
                         static_cast<float>(rq.y),
                         static_cast<float>(rq.z));
    q.normalize();
    cached_R_ = q.toRotationMatrix(); // transform 3*3 Matrix

    last_tf_update_ = now;
    tf_valid_ = true;
    return true;
  } catch (const tf2::TransformException &ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "TF lookup failed (%s -> %s): %s",
                         src_frame.c_str(), target_frame_.c_str(), ex.what());
    tf_valid_ = false;
    return false;
  }
}

BoxDimension DepressionDetector::RANSACSegment(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud){
    BoxDimension dim;
    dim.width = 0.f;
    dim.height = 0.f;

    if (cloud->points.size() < 50) return dim;

    // 如果输入的 cloud 已经是通过聚类提取出的疑似风口点云
    // 我们可以尝试直接进行 PCA 测量，或者为了更精准，提取其中的底平面
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients());

    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.02); // 放宽到 2cm，适应底面的一点点不平
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);

    pcl::PointCloud<pcl::PointXYZ>::Ptr measure_cloud(new pcl::PointCloud<pcl::PointXYZ>);

    if (inliers->indices.size() > cloud->points.size() * 0.4) {
        // 如果能拟合出一个明显的平面（比如风口底面），就只用平面的点来算尺寸
        // 这样可以排除掉侧壁的噪点
        pcl::ExtractIndices<pcl::PointXYZ> extract;
        extract.setInputCloud(cloud);
        extract.setIndices(inliers);
        extract.setNegative(false); 
        extract.filter(*measure_cloud);
    } else {
        // 如果拟合不出平面（可能是圆弧底或杂乱底），就用所有聚类点来算
        *measure_cloud = *cloud;
    }
    
    // 传入空法向量即可，PCA 会自己算方向
    Eigen::Vector3f dummy_normal(0,0,1); 
    dim = calculateCorrectedDimensions(measure_cloud, dummy_normal);

    RCLCPP_INFO(this->get_logger(),
        "【Depression Size】 PCA Corrected: L=%.3f m, W=%.3f m (Points: %zu)",
        dim.width, dim.height, measure_cloud->size());

    return dim;
}


void DepressionDetector::extractObsPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr cloud){
    const rclcpp::Time now = this->now();
    if (!updateTransformCache(cloud->header.frame_id, now)) {
      return;
    }
    voxel_map_.clear();
    voxel_map_.reserve(200000);

    const float inv_leaf = 1.0f / voxel_size_;

    sensor_msgs::PointCloud2ConstIterator<float> it_x(*cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*cloud, "z");

    const size_t total = static_cast<size_t>(cloud->width) * static_cast<size_t>(cloud->height);

    size_t cnt_stride = 0, cnt_finite = 0, cnt_zroi = 0, cnt_yroi = 0, cnt_insert = 0;
    float minz = 1e9f, maxz = -1e9f, miny = 1e9f, maxy = -1e9f;

    for (size_t i = 0; i < total; ++i, ++it_x, ++it_y, ++it_z) {
        if (sample_stride_ > 1 && (i % static_cast<size_t>(sample_stride_) != 0)) continue;
        cnt_stride++;

        const float x = *it_x;
        const float y = *it_y;
        const float z = *it_z;

        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
        cnt_finite++;

        minz = std::min(minz, z);  maxz = std::max(maxz, z);
        miny = std::min(miny, y);  maxy = std::max(maxy, y);

        // ---- Orbbec optical frame：Z fornt、Y buttom、X right ----
        if (z < -z_max_ || z > -z_min_) continue;
        cnt_zroi++;

        // (2) y for down is +
        if (y <= 0.4) continue;
        cnt_yroi++;

        // voxel hash
        const int32_t ix = static_cast<int32_t>(std::floor(x * inv_leaf));
        const int32_t iy = static_cast<int32_t>(std::floor(y * inv_leaf));
        const int32_t iz = static_cast<int32_t>(std::floor(z * inv_leaf));

        const uint64_t key = packVoxelKey(ix, iy, iz);
        auto &acc = voxel_map_[key];
        acc.sx += x; acc.sy += y; acc.sz += z;
        acc.n  += 1;
        cnt_insert++;
    }

    if (voxel_map_.empty()) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "voxel_map empty. total=%zu stride=%zu finite=%zu zpass=%zu ypass=%zu insert=%zu "
            "y[%.3f,%.3f] z[%.3f,%.3f] zROI=[%.2f,%.2f] yMin=%.2f yMax=%.2f frame=%s",
            total, cnt_stride, cnt_finite, cnt_zroi, cnt_yroi, cnt_insert,
            miny, maxy, minz, maxz,
            z_min_, z_max_, y_min_, y_max_,
            cloud->header.frame_id.c_str());
        return;
    }

    // 6) 输出：取每个体素的 centroid，再做 TF 变换（只变换下采样后的少量点）
    cloud_transformed_->clear();
    cloud_transformed_->points.reserve(voxel_map_.size());

    for (const auto &kv : voxel_map_) {
      const VoxelAccum &acc = kv.second;
      if (acc.n == 0) continue;

      const float inv_n = 1.0f / static_cast<float>(acc.n);
      Eigen::Vector3f p_cam(acc.sx * inv_n, acc.sy * inv_n, acc.sz * inv_n);

      // optical_color_camera_frame -> base_footprint
      Eigen::Vector3f p_out = cached_R_ * p_cam + cached_t_;

      cloud_transformed_->points.emplace_back(p_out.x(), p_out.y(), p_out.z());
    }

    cloud_transformed_->width  = static_cast<uint32_t>(cloud_transformed_->points.size());
    cloud_transformed_->height = 1;
    cloud_transformed_->is_dense = true;
    // RCLCPP_INFO(this->get_logger(), "cloud_transformed_->points.size(): %ld", cloud_transformed_->points.size());
    // pubFilteredPoints(cloud_transformed_);

    // 如果你后续要发布/使用 cloud_transformed_，在这里接着做即可
    // 例如：发布为 PointCloud2（可选，需要 pcl_conversions）
    // sensor_msgs::msg::PointCloud2 out_msg;
    // pcl::toROSMsg(*cloud_transformed_, out_msg);
    // out_msg.header.stamp = cloud->header.stamp;
    // out_msg.header.frame_id = target_frame_;
    // pub_->publish(out_msg)
    
    
    // // 1. convert to PCL format (original camera coordinate system)
    // pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_raw(new pcl::PointCloud<pcl::PointXYZ>);
    // pcl::fromROSMsg(*cloud, *cloud_raw);

    // // =========================================================
    // // [Optimization core] Voxel Grid Downsampling (Voxel Grid)
    // // =========================================================
    // pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_downsampled(new pcl::PointCloud<pcl::PointXYZ>);
    // pcl::VoxelGrid<pcl::PointXYZ> sor;
    // sor.setInputCloud(cloud_raw);
    
    // // leaf size set to 0.02 (2cm) is the golden standard for obstacle avoidance
    // sor.setLeafSize(0.02f, 0.02f, 0.02f); 
    // sor.filter(*cloud_downsampled);

    // if (cloud_downsampled->empty()) return;

    // // storage transformed point cloud
    // pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_transformed(new pcl::PointCloud<pcl::PointXYZ>);
    
    // try {
    //     // 2. get TF transform
    //     geometry_msgs::msg::TransformStamped tf_stamped = 
    //         tf_buffer_->lookupTransform(target_frame_, cloud->header.frame_id, 
    //                                     tf2::TimePointZero, std::chrono::milliseconds(100));
        
    //     // 3. convert ROS TF to Eigen matrix (this is needed for PCL transform)
    //     Eigen::Affine3f transform = Eigen::Affine3f::Identity();
        
    //     // set translation
    //     transform.translation() << tf_stamped.transform.translation.x,
    //                                tf_stamped.transform.translation.y,
    //                                tf_stamped.transform.translation.z;
        
    //     // set rotation (Quaternion)
    //     Eigen::Quaternionf q(
    //         static_cast<float>(tf_stamped.transform.rotation.w),
    //         static_cast<float>(tf_stamped.transform.rotation.x),
    //         static_cast<float>(tf_stamped.transform.rotation.y),
    //         static_cast<float>(tf_stamped.transform.rotation.z)
    //     );
    //     transform.rotate(q);

    //     // 4. execute transform (PCL Native Transform) - very fast
    //     pcl::transformPointCloud(*cloud_downsampled, *cloud_transformed, transform);

    // } catch (tf2::TransformException &ex) {
    //     RCLCPP_WARN(this->get_logger(), "TF transform error: %s", ex.what());
    //     return;
    // }

    // // sensor_msgs::msg::PointCloud2::SharedPtr down_cloud;
    // // pcl::toROSMsg(*cloud_downsampled, *down_cloud);
    // // // 1. transform from camera to base_footprint
    // // sensor_msgs::msg::PointCloud2 cloud_transformed_msg;
    // // try {
    // //     geometry_msgs::msg::TransformStamped transform_stamped = 
    // //         tf_buffer_->lookupTransform(target_frame_, cloud->header.frame_id, 
    // //                                     tf2::TimePointZero, std::chrono::milliseconds(100));
    // //     // transform
    // //     tf2::doTransform(*down_cloud, cloud_transformed_msg, transform_stamped);
    // // } catch (tf2::TransformException &ex) {
    // //     RCLCPP_WARN(this->get_logger(), "TF transform error: %s", ex.what());
    // //     return;
    // // }
    // // 2. convert pcl format with z oirentation filtered
    // // pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_pcl(new pcl::PointCloud<pcl::PointXYZ>);
    // // pcl::fromROSMsg(cloud_transformed_msg, *cloud_pcl);
    
    // filter z
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(cloud_transformed_);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(z_min_, z_max_); // set filter ranges
    pass.filter(*cloud_filtered);

    // // filter x
    // pass.setInputCloud(cloud_filtered);
    // pass.setFilterFieldName("x");
    // pass.setFilterLimits(0.0, 2.0);
    // pass.filter(*cloud_filtered);
    if(cloud_filtered->points.size()<min_depression_points_){
        RCLCPP_DEBUG(this->get_logger(), "Not need extract obstacles!");
        setAirVentInfo(false);
        // 没看到空洞 → 不发消息（与栅格通道 mapObstacleDect 行为一致：
        // 仅在确认存在障碍时才向 map_obstacle_unified 发布 MapObstaclePoint）
        return;
    }

    // 3. noise filtered use statistical Outlier Removal
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_denoised(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> SOR;
    SOR.setInputCloud(cloud_filtered);
    SOR.setMeanK(50); // query points (30~50)
    SOR.setStddevMulThresh(0.5); // standard deviation threshold (0.5~1.0)
    SOR.filter(*cloud_denoised);

    if (cloud_denoised->points.size()<min_depression_points_) {
        RCLCPP_WARN(this->get_logger(), "SOR filtered points are too less!");
        setAirVentInfo(false);
        return;
    }
    RCLCPP_INFO(this->get_logger(), "cloud_denoised->points.size: %ld", cloud_denoised->points.size());

    // 4. European Clustering
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>); // KdTree
    tree->setInputCloud(cloud_denoised);
    vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> european_cluster;
    european_cluster.setClusterTolerance(setClusterRange_);  // cluster range 5cm 
    european_cluster.setMinClusterSize(setMinClusterSize_);  // least 200 points
    european_cluster.setMaxClusterSize(50000);
    european_cluster.setSearchMethod(tree);
    european_cluster.setInputCloud(cloud_denoised);
    european_cluster.extract(cluster_indices);

    // ─── 5. 在所有聚类里挑一个"最近的危险空洞代表点"────────────────────
    //
    // 设计目标：从 N 个聚类（每个都可能是一个独立的凹陷/空洞）里，
    //         选出离车头最近、且落在车体必经走廊内的那一个点，作为
    //         发布给上层 map_obstacle_unified 的"空洞最近点"。
    //
    // 两层筛选：
    //   ① 危险走廊：|y| < stop_y_/2  → 把不在车体经过宽度内的旁路点剔除
    //                                   （stop_y_ 由参数 stop_width_y 配置，
    //                                    默认 1.0 m，所以默认走廊 ±0.5 m）
    //   ② 取代表：聚类内取 base.x 最小的点（最靠车头）
    //   ③ 全局：所有聚类代表里再取 base.x 最小的，作为 raw_closest_pt
    //
    // 注意：这里的 raw_closest_pt 是该聚类**边缘**上的一个点（最小 x 处的
    //       原始点），而不是聚类重心；如果空洞是斜放的椭圆，最小 x 处的 y
    //       很可能偏离重心。下游 driving_action_module 会拿这个 y 来判
    //       "障碍偏哪一侧"，所以 y 的取法很影响避障方向 / 是否调头判断。
    min_x_pt_.x = std::numeric_limits<float>::max();
    float global_min_x = std::numeric_limits<float>::max();
    pcl::PointXYZ raw_closest_pt;        // 最近聚类内 x 最小的真实点
    pcl::PointXYZ raw_max_y_pt;          // 最近聚类内 y 最大的真实点（最靠左）
    pcl::PointXYZ raw_min_y_pt;          // 最近聚类内 y 最小的真实点（最靠右）
    bool found_danger = false;           // 至少一个聚类有点落在危险走廊里

    for (const auto& indices : cluster_indices) {
        // 单聚类内：在走廊内同时跟踪 x_min / y_max / y_min 三个候选
        float cluster_min_x = std::numeric_limits<float>::max();
        float cluster_max_y = -std::numeric_limits<float>::max();
        float cluster_min_y =  std::numeric_limits<float>::max();
        pcl::PointXYZ cluster_closest_pt;
        pcl::PointXYZ cluster_max_y_pt;
        pcl::PointXYZ cluster_min_y_pt;
        bool in_danger_corridor = false; // 该聚类是否有点落在走廊内

        for (const auto& idx : indices.indices) {
            const auto& p = cloud_denoised->points[idx];
            // 危险走廊筛选：|y| < stop_y_/2（车体宽度方向）
            if (std::fabs(p.y) < stop_y_ / 2.0) {
                in_danger_corridor = true;
                if (p.x < cluster_min_x) { cluster_min_x = p.x; cluster_closest_pt = p; }
                if (p.y > cluster_max_y) { cluster_max_y = p.y; cluster_max_y_pt   = p; }
                if (p.y < cluster_min_y) { cluster_min_y = p.y; cluster_min_y_pt   = p; }
            }
        }
        if (!in_danger_corridor) continue;   // 整个聚类都在车体两侧 → 跳过

        // 跨聚类：选 cluster_min_x 最小的聚类为"最近威胁聚类"，并把它
        // 的三个候选（min x / max y / min y）都缓存供 step 5b 按模式合成
        if (cluster_min_x < global_min_x) {
            global_min_x   = cluster_min_x;
            raw_closest_pt = cluster_closest_pt;
            raw_max_y_pt   = cluster_max_y_pt;
            raw_min_y_pt   = cluster_min_y_pt;
            found_danger   = true;
        }
    }

    // ─── 5b. 按巡线模式合成最终特征点 ────────────────────────────────
    //
    // x 维度：始终取 raw_closest_pt.x（最靠车头），下游 base_x<min_dist
    //         触发判定不变，不会因为模式切换而错过避障窗口。
    //
    // y 维度：
    //   mode == 1 (左巡线) → 取 raw_max_y_pt.y（最靠左侧的边）
    //   mode == 3 (右巡线) → 取 raw_min_y_pt.y（最靠右侧的边）
    //   其他 (中间/未初始化) → 维持 raw_closest_pt.y（与改动前等价）
    //
    // 这相当于在最近威胁聚类的 AABB 上合成：
    //   左巡线 → "前-左角"  右巡线 → "前-右角"
    // 由于 x 与 y 可能来自不同真实点，结果是一个**虚拟点**，但仍然落在
    // 聚类的 AABB 上；下游 pt_filter_ 仍然能稳定处理（Q7 维持原状）。
    if (found_danger) {
        if (operation_mode_ == 1) {
            raw_closest_pt.y = raw_max_y_pt.y;
        } else if (operation_mode_ == 3) {
            raw_closest_pt.y = raw_min_y_pt.y;
        }
        // mode == 2 / 0 / 其他：raw_closest_pt 保持不变
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "[DEPR][feature] mode=%d  min_x=%.2f  max_y=%.2f  min_y=%.2f  "
            "-> feature_pt=(%.2f, %.2f)",
            operation_mode_,
            raw_closest_pt.x, raw_max_y_pt.y, raw_min_y_pt.y,
            raw_closest_pt.x, raw_closest_pt.y);
    }

    // 把去噪后的点云发出去，给 RViz 调试空洞分布用
    pubFilteredPoints(cloud_denoised);

    // ─── 6. 用 RANSAC + PCA 算空洞的实际尺寸 ───────────────────────────
    //   - last_obstacle_width_：发布给上层用作 obstacle_width 字段
    //   - 上层避障状态机用其作为退避距离 (R_L + obstacle_width + 0.1)
    //     的输入，所以必须有合理值，不能给 0
    //   - 这里不强制必须拟到平面，dim.width<=0 时保留上一次的宽度（下面的
    //     时效窗口会兜底）
    BoxDimension dim = RANSACSegment(cloud_denoised);
    if (dim.width > 0.f) {
        last_obstacle_width_ = dim.width;
        last_width_stamp_    = this->now();
    }

    // 没找到危险聚类 → 重置时序滤波器（防止下次目标出现时产生平滑拖尾），
    //                  通知摆臂模块当前无空洞，停止下发避障决策。
    //                  注意此时**不发**任何 MapObstaclePoint，下游
    //                  map_obstacle_unified 那边设有时效窗口，
    //                  超时会自然回落到 inactive 状态。
    if (!found_danger) {
        pt_filter_.reset();
        setAirVentInfo(false);
        return;
    }

    // ─── 7. 时序低通滤波，避免单帧抖动直接传到下游 ─────────────────────
    //   pt_filter_ 是一个三轴低通，输入 raw_closest_pt 经平滑后写回 min_x_pt_
    auto filtered_pt = pt_filter_.update(raw_closest_pt.x, raw_closest_pt.y, raw_closest_pt.z);
    min_x_pt_.x = filtered_pt.x;
    min_x_pt_.y = filtered_pt.y;
    min_x_pt_.z = filtered_pt.z;

    // distance：减去摄像头投影修正项 + 半个车长 + 摄像头到 base 的高度修正，
    //           得到"车体前缘到空洞最近点"的有效距离，仅在内部用作空洞临近
    //           判定（min_stop_dist_），并不发给上层的 base_min_distance。
    min_x_pt_.distance = min_x_pt_.x
                       - std::fabs(min_x_pt_.z / cam_v)
                       - (robot_length_ / 2)
                       - (cam_height / cam_v);

    // 可视化最近点（红色 SPHERE Marker）
    if (visual_) visualization(min_x_pt_, 0);

    // ─── 8. 距离方向再过一道异常剔除 ───────────────────────────────────
    //   dis_filter_.update 返回 < 0 表示距离突变超过阈值（异常帧），
    //   直接丢这一帧但不主动 reset，避免拖尾；下游靠时效窗口自然回落。
    float filtered_distance = dis_filter_.update(min_x_pt_.distance);
    if (filtered_distance < 0) {
        RCLCPP_WARN(this->get_logger(), "数据波动过大 (%.2f -> %.2f)，已剔除",
            min_x_pt_.distance, dis_filter_.get_last_valid_dist_());
        return;
    }

    // ─── 9. 选用 obstacle_width：最近一次有效值 / 兜底常量 ─────────────
    //   过期或从未拟到平面时退化为 fallback_obstacle_width_，
    //   避免给上层退避距离 (R_L + obstacle_width + 0.1) 喂"0"
    //   导致状态机过早从 AVOIDING 切到 RESUME。
    float width_to_publish = fallback_obstacle_width_;
    if (last_width_stamp_.nanoseconds() != 0 &&
        (this->now() - last_width_stamp_).seconds() <= obstacle_width_max_age_s_) {
        width_to_publish = last_obstacle_width_;
    }

    // ─── 10. 发布给 map_obstacle_unified（与栅格检测器同构）──────────
    //   消息格式与栅格通道完全一致（MapObstaclePoint），上层的
    //   MapObstacleAvoiding::depressionObsPointCallback 会刷激活时间戳、
    //   触发空洞优先门控。
    //
    //   - base_min_distance: 取 hypot(min_x_pt.x, min_x_pt.y) 作为 base 系
    //     欧式距离，便于和栅格通道一致比较；
    //   - publishDepressionObstacle 内部会对 base_x 再做 -0.72 偏置（"减
    //     少误差"），所以下游 echo 看到的 base_pt.x 比这里的 min_x_pt_.x
    //     少 0.72m，但 base_min_distance 不做该偏置。
    publishDepressionObstacle(true,
        min_x_pt_.x, min_x_pt_.y,
        static_cast<float>(std::hypot(min_x_pt_.x, min_x_pt_.y)),
        width_to_publish,
        point_cloud_->header.stamp);

    // ─── 11. 临界距离判断：仅决定是否需要让摆臂避让，与避障状态机解耦 ──
    //   air_vent: true 表示"空洞已经非常近，需要立即让位 / 摆臂收回"，
    //             由 ductcleanrob_arm 节点订阅 air_vent_info 决定动作。
    RCLCPP_INFO(this->get_logger(), "Filtered Distance: %.2f", filtered_distance);
    if (fabs(min_x_pt_.distance) <= min_stop_dist_ && fabs(min_x_pt_.distance) > 0.01) {
        setAirVentInfo(true);
    } else {
        setAirVentInfo(false);
    }
}

BoxDimension DepressionDetector::calculateCorrectedDimensions(const pcl::PointCloud<pcl::PointXYZ>::Ptr& plane_cloud, const Eigen::Vector3f& normal)
{
    BoxDimension box_dim;
    box_dim.width = 0.0;
    box_dim.height = 0.0;
    
    if (plane_cloud->points.size() < 10) return box_dim;

    // --- 步骤 1: 将点云投影到平面上 (消除 Z 轴深度的影响，只看平面形状) ---
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_projected(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients());
    // 构造平面模型 coefficients (ax+by+cz+d=0)
    // 这里简化处理，假设 plane_cloud 已经是平面了，直接用 PCA 提取主轴即可
    // 如果需要严格投影，可以使用 pcl::ProjectInliers

    // --- 步骤 2: 使用 PCA 寻找点云的"主方向" (解决旋转导致的尺寸偏大问题) ---
    pcl::PCA<pcl::PointXYZ> pca;
    pca.setInputCloud(plane_cloud);
    
    // 获取特征向量 (EigenVectors) - 这就是物体自身的坐标轴
    Eigen::Matrix3f eigen_vectors = pca.getEigenVectors();
    Eigen::Vector3f eigen_values = pca.getEigenValues();
    
    // 这里的 eigen_vectors.col(0) 是主方向 (最长边方向)
    // eigen_vectors.col(1) 是次主方向 (次长边)
    // eigen_vectors.col(2) 应该是法向量方向 (最扁的方向)

    // --- 步骤 3: 将所有点转换到 PCA 坐标系下 ---
    // 这一步相当于把歪着的风口"扶正"了再测量
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_pca(new pcl::PointCloud<pcl::PointXYZ>);
    pca.project(*plane_cloud, *cloud_pca);

    // --- 步骤 4: 统计滤波 (Percentile Filtering) ---
    // 现在 cloud_pca 的 xyz 轴分别对应物体的 长、宽、高 方向
    std::vector<float> dim_1_coords; // 主轴坐标
    std::vector<float> dim_2_coords; // 次轴坐标
    
    dim_1_coords.reserve(cloud_pca->size());
    dim_2_coords.reserve(cloud_pca->size());

    for (const auto& pt : cloud_pca->points) {
        dim_1_coords.push_back(pt.x);
        dim_2_coords.push_back(pt.y);
    }

    std::sort(dim_1_coords.begin(), dim_1_coords.end());
    std::sort(dim_2_coords.begin(), dim_2_coords.end());

    size_t n = dim_1_coords.size();
    
    // 截断比例：建议两端各切掉 5% (共切掉 10%)，应对边缘飞点
    size_t idx_min = static_cast<size_t>(n * 0.05); 
    size_t idx_max = static_cast<size_t>(n * 0.95);

    float d1_min = dim_1_coords[idx_min];
    float d1_max = dim_1_coords[idx_max];
    float d2_min = dim_2_coords[idx_min];
    float d2_max = dim_2_coords[idx_max];

    // --- 步骤 5: 边缘收缩补偿 (Erosion) ---
    // 深度相机在物体边缘往往会产生 2-3cm 的膨胀误差，需要硬性减去
    float edge_erosion = 0.02; // 2cm

    float raw_len1 = (d1_max - d1_min);
    float raw_len2 = (d2_max - d2_min);

    box_dim.width  = std::max(0.0f, raw_len1 - edge_erosion);
    box_dim.height = std::max(0.0f, raw_len2 - edge_erosion);

    // 确保 width 是长边
    if (box_dim.height > box_dim.width) {
        std::swap(box_dim.width, box_dim.height);
    }

    // 计算中心点 (PCA mean 即为几何中心)
    Eigen::Vector4f centroid = pca.getMean();
    box_dim.center = Eigen::Vector3f(centroid[0], centroid[1], centroid[2]);

    return box_dim;
}

void DepressionDetector::visualization(const pointInfo pts, size_t index){
    if (pts.distance < std::numeric_limits<double>::max()) 
    {
        visualization_msgs::msg::Marker marker;
        
        marker.header.frame_id = target_frame_; // frame_id
        marker.header.stamp = this->now();
        marker.ns = "depression_shapes";
        marker.id = index;
        marker.type = visualization_msgs::msg::Marker::SPHERE; // show
        marker.action = visualization_msgs::msg::Marker::ADD;

        // set position
        marker.pose.position.x = pts.x;
        marker.pose.position.y = pts.y;
        marker.pose.position.z = pts.z;
        
        // set directions
        marker.pose.orientation.x = 0.0;
        marker.pose.orientation.y = 0.0;
        marker.pose.orientation.z = 0.0;
        marker.pose.orientation.w = 1.0;

        // set sizes
        marker.scale.x = 0.2; 
        marker.scale.y = 0.2;
        marker.scale.z = 0.2;

        // set color
        marker.color.r = 1.0f;
        marker.color.g = 0.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0f; // Alpha=1.0 表示完全不透明

        // set liftcycle
        marker.lifetime = rclcpp::Duration::from_seconds(0.2); 
        marker_pub_->publish(marker);
    }
    else {
        // if not detect obstacles with pub delete operator and clear 
        visualization_msgs::msg::Marker delete_marker;
        delete_marker.header.frame_id = "base_footprint";
        delete_marker.ns = "depression_shapes";
        delete_marker.id = 0;
        delete_marker.action = visualization_msgs::msg::Marker::DELETE;
        marker_pub_->publish(delete_marker);
    }
}

void DepressionDetector::pubFilteredPoints(const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered){
    sensor_msgs::msg::PointCloud2 output_filtered_msg;
    pcl::toROSMsg(*cloud_filtered, output_filtered_msg);
    output_filtered_msg.header.frame_id = target_frame_;
    output_filtered_msg.header.stamp = point_cloud_->header.stamp;
    filter_point_pub_->publish(output_filtered_msg);
}

void DepressionDetector::setAirVentInfo(bool air_vent){// set car broke
    std_msgs::msg::Bool air_vent_msg;
    air_vent_msg.data = air_vent;
    air_vent_info_pub_->publish(std::move(air_vent_msg));
}

/**
 * @brief 把"空洞最近点"打包成 MapObstaclePoint 发给上层 map_obstacle_unified
 *
 * 与栅格检测器（mapObstacleDect）发布同一个消息格式，让上层
 * MapObstacleAvoiding 的 depressionObsPointCallback 可以走和栅格通道
 * 完全一致的状态机逻辑。
 *
 * 字段说明：
 *   - header.frame_id = map：和栅格通道保持一致（虽然 base_pt 是 base 系，
 *                            但 header 走 map 系，是历史遗留约定）
 *   - flag_obstacle    : 是否上报有效障碍；调用方仅在 found_danger 时传 true
 *   - base_pt.x        : 应用 -0.95 偏置后的 x（详见下方注释）
 *   - base_pt.y        : 直接透传 min_x_pt_.y（base 系，单位 m，左正右负）
 *   - base_min_distance: 调用方传入的 hypot(min_x_pt.x, min_x_pt.y)，
 *                        **未应用** -0.95 偏置；这里保持原样
 *   - obstacle_width   : 由 RANSAC+PCA 估出的尺寸或兜底常量
 *   - map_pt           : 反算 TF（base→map）后的 map 系坐标，仅供 RViz 用
 *
 * ──── 关于 base_pt.x 的 -0.95 偏置 ────────────────────────────────────
 *   depression_detector 算出的 base_x 实际上是"摄像头光学帧投影回 base 系
 *   后再补偿了若干修正项"的近似值，与车体前缘的真实距离存在系统偏差，
 *   主要来自：
 *     1) 摄像头到 base_footprint 原点的安装偏置（约 0.5~0.7 m）
 *     2) 深度相机斜视空洞时 z 投影带来的几何修正
 *     3) 滤波器引入的轻微滞后
 *   实测发现把 base_x 整体减去一个常量后能让上层 driving_action_module
 *   的 base_x<min_dist 阈值（默认 0.36 m）触发时机更接近"车头到空洞前缘"
 *   的真实情景，常量经过现场标定从 0.72 调整到了 0.95。
 *
 *   注意：base_min_distance **没**做这个偏置，所以下游 echo 时会看到
 *   `base_min_distance != hypot(base_pt.x, base_pt.y)`，这是有意而为，
 *   并非数据不一致。
 */
void DepressionDetector::publishDepressionObstacle(
    bool flag_obstacle,
    float base_x, float base_y,
    float base_min_distance,
    float obstacle_width,
    const rclcpp::Time& stamp)
{
    obstacle_dect_msgs::msg::MapObstaclePoint msg;
    msg.header.stamp        = stamp;
    msg.header.frame_id     = map_frame_;          // 与栅格检测器保持一致：header 走 map 系
    msg.flag_obstacle       = flag_obstacle;
    // base_x 减去经验偏置 0.95：补偿"摄像头到车头"的安装偏置 + 几何/滤波修正
    // （详见上面函数注释里的"关于 base_pt.x 的 -0.95 偏置"段落）
    msg.base_pt.x           = base_x - 0.95;
    msg.base_pt.y           = base_y;
    msg.base_pt.z           = 0.0;
    msg.base_min_distance   = base_min_distance;   // 不做偏置：保留 base 系欧氏距离
    msg.obstacle_width      = obstacle_width;
    msg.map_pt.x            = 0.0;
    msg.map_pt.y            = 0.0;
    msg.map_pt.z            = 0.0;

    // 仅在确实检测到空洞时才反算 base→map，避免无效 TF 调用占用查找开销
    if (flag_obstacle) {
        try {
            geometry_msgs::msg::PointStamped p_base, p_map;
            p_base.header.frame_id = target_frame_;
            p_base.header.stamp    = stamp;
            p_base.point.x = base_x;     // map_pt 反算用未做偏置的 base_x
            p_base.point.y = base_y;
            p_base.point.z = 0.0;

            // 用最近一次可用的 TF（TimePointZero）保持轻量；避免 stamp 严格匹配带来的偶发失败
            auto tf_base_to_map = tf_buffer_->lookupTransform(
                map_frame_, target_frame_, tf2::TimePointZero,
                std::chrono::milliseconds(5));
            tf2::doTransform(p_base, p_map, tf_base_to_map);
            msg.map_pt = p_map.point;
        } catch (const tf2::TransformException& ex) {
            // map TF 不可用（例如 SLAM 还没起来）时不阻塞 base 系数据上报；
            // 上层避障状态机的核心阈值用的是 base_pt.x，map_pt 为 0 不影响触发
            RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "TF %s -> %s not ready when publishing depression obstacle: %s",
                target_frame_.c_str(), map_frame_.c_str(), ex.what());
        }
    }

    depression_obs_pt_pub_->publish(std::move(msg));
}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto depressionDetector = std::make_shared<DepressionDetector>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(depressionDetector);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}