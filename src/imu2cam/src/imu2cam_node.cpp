#include "imu2cam/imu2cam_node.hpp"
#include <tf2_eigen/tf2_eigen.hpp>

Imu2CamNode::Imu2CamNode(const rclcpp::NodeOptions & options)
: Node("imu2cam_node", options)
{
  // 从 Kalibr 得到的 T_ci (imu0→cam0)
  // 注意：IMU 量测是**机体坐标系**，我们直接转系，不需要平移部分
  // T_cam_imu_.setIdentity();
  // Eigen::Matrix3d R;
  // R <<  0.04073079, -0.99869341,  0.03086216,
  //       0.02664313, -0.02979123, -0.99920099,
  //       0.99881487,  0.04152051,  0.0253949;
  // Eigen::Vector3d t(0.01994343, 0.02598905, -0.23902989);
  // T_cam_imu_.linear()      = R;
  // T_cam_imu_.translation() = t;
  // R_cam_imu_ = R;
  // t_cam_imu_ = t;

  // ---- 1) 声明参数（用于从 YAML 注入）----
  this->declare_parameter<std::vector<double>>("T_ci", std::vector<double>{});
  this->declare_parameter<double>("timeshift_cam0_to_imu0", 0.0);
  this->declare_parameter<bool>("debug", false);

  // ---- 2) 读取参数 ----
  this->get_parameter("T_ci", T_ci_vec_);

  if (T_ci_vec_.size() != 16) {
    throw std::runtime_error(
      "Parameter 'T_ci' must have 16 doubles (4x4 row-major). "
      "Current size = " + std::to_string(T_ci_vec_.size()));
  }

  timeshift_ = this->get_parameter("timeshift_cam0_to_imu0").as_double();
  this->get_parameter("debug", debug_);
  (void)timeshift_; // 这里暂时不用于旋转量测；若你要做时间补偿可再加逻辑

  // ---- 3) vector -> Eigen::Matrix4d（按行优先）----
  Eigen::Matrix4d T_ci = Eigen::Matrix4d::Identity();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      T_ci(r, c) = T_ci_vec_[r * 4 + c];
    }
  }

  // ---- 4) 提取 R,t 并保存 ----
  T_cam_imu_.setIdentity();
  T_cam_imu_.linear()      = T_ci.block<3,3>(0,0);
  T_cam_imu_.translation() = T_ci.block<3,1>(0,3);

  R_cam_imu_ = T_cam_imu_.linear();
  t_cam_imu_ = T_cam_imu_.translation();

  if(debug_){
    std::ostringstream oss;
    oss.setf(std::ios::fixed);
    oss.precision(8);

    oss << "\nR_cam_imu: [" << R_cam_imu_ << "]\n"
        << "t_cam_imu: [" << t_cam_imu_.x() << ", " << t_cam_imu_.y() << ", " << t_cam_imu_.z() << "]";

    RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
  }

  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "/imu/data", 10,
    std::bind(&Imu2CamNode::imu_callback, this, std::placeholders::_1));

  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data_transformed", 10);
}

void Imu2CamNode::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  // 把 Eigen 向量取出来
  Eigen::Vector3d acc(msg->linear_acceleration.x,
                      msg->linear_acceleration.y,
                      msg->linear_acceleration.z);
  Eigen::Vector3d gyr(msg->angular_velocity.x,
                      msg->angular_velocity.y,
                      msg->angular_velocity.z);

  // 转到 camera 坐标系
  Eigen::Vector3d acc_cam = R_cam_imu_ * acc;
  Eigen::Vector3d gyr_cam = R_cam_imu_ * gyr;

  // 构造新消息
  auto out = std::make_shared<sensor_msgs::msg::Imu>(*msg);
  out->header.frame_id = "camera_color_optical_frame";

  out->linear_acceleration.x = acc_cam.x();
  out->linear_acceleration.y = acc_cam.y();
  out->linear_acceleration.z = acc_cam.z();

  out->angular_velocity.x = gyr_cam.x();
  out->angular_velocity.y = gyr_cam.y();
  out->angular_velocity.z = gyr_cam.z();

  imu_pub_->publish(*out);
}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(Imu2CamNode)