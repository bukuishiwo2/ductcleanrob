#include <laser_camera_generation/laser_camera_generation.hpp>

using namespace laser_camera_generation;

LaserCameraGeneration::LaserCameraGeneration(string node_name) : Node(node_name)
{
  // ---- 参数 ----
  this->declare_parameter<std::string>("extrinsics_yaml", "/data/ductcleanrob/src/laser_camera_generation/config/results.yaml");
  this->declare_parameter<std::string>("laser_frame", "laser");
  this->declare_parameter<std::string>("camera_frame", "camera_color_optical_frame");
  this->declare_parameter<double>("range_cutoff", 30.0);
  this->declare_parameter<double>("laser_angle", 270.0);
  this->declare_parameter<std::string>("pub_scan_cloud_topic", "cail/laser_in_camera/points");

  this->get_parameter<std::string>("extrinsics_yaml", extrinsics_yaml_);
  this->get_parameter<std::string>("laser_frame", laser_frame_);
  this->get_parameter<std::string>("camera_frame", camera_frame_);
  this->get_parameter<double>("range_cutoff", range_cutoff_);
  this->get_parameter<double>("laser_angle", laser_angle_);
  this->get_parameter<std::string>("pub_scan_cloud_topic", pub_scan_cloud_topic_);

  // tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  // tf_transform_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  // ---- 读取外参 T_lc (laser->camera) ----
  if (!loadExtrinsics(extrinsics_yaml_, T_lc_)) {
    RCLCPP_FATAL(get_logger(), "Failed to load extrinsics from %s", extrinsics_yaml_.c_str());
    throw std::runtime_error("Cannot load extrinsics");
  }
  RCLCPP_INFO(get_logger(), "Loaded T_lc from %s", extrinsics_yaml_.c_str());
  printMatrix(T_lc_, "T_lc (laser -> camera)");

  // ---- 通信接口 ----
  auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", qos,
    std::bind(&LaserCameraGeneration::scanCallback, this, std::placeholders::_1));

  pub_cloud_cail_ = create_publisher<sensor_msgs::msg::PointCloud2>(
    pub_scan_cloud_topic_, qos);

  RCLCPP_INFO(this->get_logger(), "laser_camera_generation success! 😊");
}

LaserCameraGeneration::~LaserCameraGeneration(){}

bool LaserCameraGeneration::loadExtrinsics(const std::string& yaml_path, Eigen::Matrix4d& T_lc){
  cv::FileStorage fs(yaml_path, cv::FileStorage::READ);
  if (!fs.isOpened()) {
    RCLCPP_ERROR(get_logger(), "OpenCV FileStorage cannot open: %s", yaml_path.c_str());
    return false;
  }
  cv::Mat cvT;
  fs["extrinsicTlc"] >> cvT;  // 键名与你给的 YAML 匹配
  fs.release();

  if (cvT.empty() || cvT.rows != 4 || cvT.cols != 4) {
    RCLCPP_ERROR(get_logger(), "Invalid extrinsicTlc matrix shape: %dx%d", cvT.rows, cvT.cols);
    return false;
  }
  Eigen::Matrix4d T_file;
  cv::cv2eigen(cvT, T_file);
  T_lc = T_file;
  return true;
}

void LaserCameraGeneration::printMatrix(const Eigen::Matrix4d& T, const std::string& name){
  std::ostringstream oss;
  oss.setf(std::ios::fixed); 
  oss.precision(6);
  oss << "\n" << name << " =\n" << T;
  RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
}

void LaserCameraGeneration::TranScanToPoints(const sensor_msgs::msg::LaserScan::SharedPtr& scan_in, std::vector<Eigen::Vector3d>& Points){
  size_t n_pts = scan_in->ranges.size();
  Eigen::ArrayXXd ranges (n_pts, 2);
  Eigen::ArrayXXd output (n_pts, 2);
  Eigen::ArrayXXd co_sine_map (n_pts, 2);

  for (size_t i = 0; i < n_pts; ++i){
    std::cout << scan_in->ranges[i]<< " "<<scan_in->angle_min + (double) i * scan_in->angle_increment <<std::endl;
    double laser_angle = (scan_in->angle_min + (double) i * scan_in->angle_increment) * 180 / M_PI;
    if(fabs(laser_angle) > (180 - laser_angle_ / 2)){ // 激光雷达正前方laser_angle_数据
      // RCLCPP_INFO(this->get_logger(), "laser_angle: %lf", laser_angle);
      ranges (i, 0) = (double) scan_in->ranges[i];
      ranges (i, 1) = (double) scan_in->ranges[i];

      co_sine_map (i, 0) = cos (scan_in->angle_min + (double) i * scan_in->angle_increment);
      co_sine_map (i, 1) = sin (scan_in->angle_min + (double) i * scan_in->angle_increment);
    }else{ // 正后方360-laser_angle_数据进行过滤处理
      continue;
    }
  }

  output = ranges * co_sine_map;

  for (size_t i = 0; i < n_pts; ++i) {
    // TODO: range_cutoff threashold
    const float range = scan_in->ranges[i];
    if (range < range_cutoff_ && range >= scan_in->range_min)
    {
        Points.push_back(Eigen::Vector3d(output (i, 0), output (i, 1), 0) );
    }
  }
}

void LaserCameraGeneration::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg){
  const size_t n = msg->ranges.size();
  if (n == 0) return;
 
  // camera_color_optical_frame camera_color_optical_frame
  // geometry_msgs::msg::TransformStamped laser_camera_optical_tf;
  // try{
  //   laser_camera_optical_tf = tf_buffer_->lookupTransform("camera_color_optical_frame",
  //     msg->header.frame_id, tf2::TimePointZero);
  // }catch(const tf2::TransformException &ex){
  //   RCLCPP_WARN_THROTTLE(
  //     this->get_logger(), *this->get_clock(), 5000,
  //     "TF lookup failed (%s -> %s): %s. Falling back to calibration T_lc_.",
  //     msg->header.frame_id.c_str(), "camera_color_optical_frame", ex.what());
  // }

  std::vector<Eigen::Vector3d> p_l;
  TranScanToPoints(msg, p_l);

  // 预估有效点数量（保守）
  Eigen::Matrix3d Rlc_cail = T_lc_.block(0,0,3,3);
  Eigen::Vector3d tlc_cail(T_lc_(0,3),T_lc_(1,3),T_lc_(2,3));
  Eigen::Matrix3d Rcl_cail = Rlc_cail.transpose();
  Eigen::Vector3d tcl_cail = - Rcl_cail * tlc_cail;

  // RCLCPP_INFO(this->get_logger(),
  //           "tcl_cail = [%.6f, %.6f, %.6f]",
  //           tcl_cail.x(), tcl_cail.y(), tcl_cail.z());

  std::vector<Eigen::Vector3d> pts_cam_cail;
  pts_cam_cail.reserve(n);
  for (size_t i = 0; i < n; i++) {
      pts_cam_cail.emplace_back(Rcl_cail * p_l[i] + tcl_cail);
  }

  // 组织为 PointCloud2（frame = camera_frame_）
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = msg->header.stamp;           // 继承时间戳
  cloud.header.frame_id = camera_frame_;            // 放在相机坐标系下

  sensor_msgs::PointCloud2Modifier mod_cail(cloud);
  mod_cail.setPointCloud2FieldsByString(1, "xyz");
  mod_cail.resize(pts_cam_cail.size());

  sensor_msgs::PointCloud2Iterator<float> it_x_cail(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> it_y_cail(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> it_z_cail(cloud, "z");

  for (const auto& p : pts_cam_cail) {
    *it_x_cail = static_cast<float>(p.x());
    *it_y_cail = static_cast<float>(p.y());
    *it_z_cail = static_cast<float>(p.z());
    ++it_x_cail; ++it_y_cail; ++it_z_cail;
  }

  pub_cloud_cail_->publish(move(cloud));
}


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto laser_camera_generation = std::make_shared<laser_camera_generation::LaserCameraGeneration>("laser_camera_generation");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(laser_camera_generation);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}