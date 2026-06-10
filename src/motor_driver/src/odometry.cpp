#include "motor_driver/odometry.hpp"

using robotis::ductcleanrob::Odometry;
using namespace std::chrono_literals;

Odometry::Odometry(
  std::shared_ptr<rclcpp::Node> & nh,
  const double wheels_separation,
  const double wheels_radius)
: nh_(nh),
  wheels_separation_(wheels_separation),
  wheels_radius_(wheels_radius),
  use_imu_(false),
  publish_tf_(false),
  last_theta_initialized_(false),
  imu_angle_(0.0f)
{
  RCLCPP_INFO(nh_->get_logger(), "Init Odometry");

  nh_->declare_parameter<std::string>("odometry.frame_id", "odom");
  nh_->declare_parameter<std::string>("odometry.child_frame_id", "base_footprint");
  nh_->declare_parameter<std::string>("odometry.wheel_absolute_odom_topic", "wheel_absolute_odom");
  nh_->declare_parameter<std::string>("odometry.odom_topic", "odom");
  nh_->declare_parameter<std::string>("odometry.wheel_joint_topic", "wheel_joint_states");
  nh_->declare_parameter<std::string>("odometry.imu_topic", "imu/data");

  nh_->declare_parameter<bool>("odometry.use_imu", false);
  nh_->declare_parameter<bool>("odometry.publish_tf", false);
  nh_->declare_parameter<bool>("odometry.debug", false);
  nh_->declare_parameter<double>("odometry.time_scale", 0.9687);

  nh_->get_parameter_or<bool>(
    "odometry.use_imu",
    use_imu_,
    false);

  nh_->get_parameter_or<bool>(
    "odometry.publish_tf",
    publish_tf_,
    false);

  nh_->get_parameter_or<std::string>(
    "odometry.frame_id",
    frame_id_of_odometry_,
    std::string("odom"));
  if (frame_id_of_odometry_[0] == ('/')) {frame_id_of_odometry_.erase(0, 1);}

  nh_->get_parameter_or<std::string>(
    "odometry.child_frame_id",
    child_frame_id_of_odometry_,
    std::string("base_footprint"));
  if (child_frame_id_of_odometry_[0] == ('/')) {child_frame_id_of_odometry_.erase(0, 1);}
  
  nh_->get_parameter_or<std::string>(
    "odometry.imu_topic",
    imu_topic_,
    std::string("imu/data"));

  nh_->get_parameter_or<std::string>(
    "odometry.odom_topic",
    odom_topic_,
    std::string("odom"));

  nh_->get_parameter_or<std::string>(
    "odometry.wheel_joint_topic",
    wheel_joint_topic_,
    std::string("wheel_joint_states"));
  
  nh_->get_parameter_or<std::string>(
    "odometry.wheel_absolute_odom_topic",
    wheel_absolute_odom_topic_,
    std::string("wheel_absolute_odom"));

  nh_->get_parameter_or<double>(
    "odometry.robot_pose_w_offset", robot_pose_w_offset_, 1.63e-04);
  
  nh_->get_parameter_or<bool>(
    "odometry.debug", debug_, false);

  nh_->get_parameter_or<double>(
    "odometry.time_scale", time_scale_, 0.9687);


  auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
  // 相对里程 pub
  odom_pub_ = nh_->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, qos);
  // 绝对里程 pub
  wheel_absolute_odom_pub_ = nh_->create_publisher<std_msgs::msg::Float64>(
    wheel_absolute_odom_topic_, qos);
  
  if(publish_tf_){
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(nh_);
  }

  if (use_imu_) {
    RCLCPP_INFO(nh_->get_logger(), "use_imu_ is : %d, is True", use_imu_);
    uint32_t queue_size = 10;
    joint_state_imu_sync_ = std::make_shared<SynchronizerJointStateImu>(queue_size);

    msg_ftr_joint_state_sub_ =
      std::make_shared<message_filters::Subscriber<sensor_msgs::msg::JointState>>(
      nh_,
      wheel_joint_topic_);

    msg_ftr_imu_sub_ =
      std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Imu>>(
      nh_,
      imu_topic_);

    // connect message filters to synchronizer
    joint_state_imu_sync_->connectInput(*msg_ftr_joint_state_sub_, *msg_ftr_imu_sub_);

    joint_state_imu_sync_->setInterMessageLowerBound(
      0,
      rclcpp::Duration(75ms));

    joint_state_imu_sync_->setInterMessageLowerBound(
      1,
      rclcpp::Duration(15ms));

    joint_state_imu_sync_->registerCallback(
      std::bind(
        &Odometry::joint_state_and_imu_callback,
        this,
        std::placeholders::_1,
        std::placeholders::_2));
  } else {
    RCLCPP_INFO(nh_->get_logger(), "use_imu_ is : %d, is False", use_imu_);
    joint_state_sub_ = nh_->create_subscription<sensor_msgs::msg::JointState>(
      wheel_joint_topic_,
      qos,
      std::bind(&Odometry::joint_state_callback, this, std::placeholders::_1));
  }

  if(debug_){
    wheel_absoluate_odom_csv_file_.open("/data/ductcleanrob/src/data/wheel_absoluate_odom.csv", std::ios::app);
    odom_csv_file_.open("/data/ductcleanrob/src/data/odom.csv", std::ios::app);
  }
}

// 析构函数
Odometry::~Odometry() {
  if(debug_){
    if(wheel_absoluate_odom_csv_file_.is_open()){
      wheel_absoluate_odom_csv_file_.close();
    }
    if(odom_csv_file_.is_open()){
      odom_csv_file_.close();
    }
  }
}

void Odometry::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr joint_state_msg)
{
  const rclcpp::Time current_time = joint_state_msg->header.stamp;
  static rclcpp::Time last_time = current_time;
  const rclcpp::Duration duration = current_time - last_time;

  update_joint_state(joint_state_msg);
  calculate_odometry(duration);
  publish(current_time);

  last_time = current_time;
}

void Odometry::joint_state_and_imu_callback(
  const std::shared_ptr<sensor_msgs::msg::JointState const> & joint_state_msg,
  const std::shared_ptr<sensor_msgs::msg::Imu const> & imu_msg)
{
  RCLCPP_DEBUG(
    nh_->get_logger(),
    "[joint_state_msg_] nanosec : %d [imu_msg] nanosec : %d",
    joint_state_msg->header.stamp.nanosec,
    imu_msg->header.stamp.nanosec);

  const rclcpp::Time current_time = joint_state_msg->header.stamp;
  static rclcpp::Time last_time = current_time;
  const rclcpp::Duration duration = current_time - last_time;

  update_joint_state(joint_state_msg);
  update_imu(imu_msg);
  calculate_odometry(duration);
  publish(current_time);

  last_time = current_time;
}

void Odometry::publish(const rclcpp::Time & now)
{
  auto odom_msg = std::make_unique<nav_msgs::msg::Odometry>();

  odom_msg->header.frame_id = frame_id_of_odometry_;
  odom_msg->child_frame_id = child_frame_id_of_odometry_;
  odom_msg->header.stamp = now;

  odom_msg->pose.pose.position.x = robot_pose_[0];
  odom_msg->pose.pose.position.y = robot_pose_[1];
  odom_msg->pose.pose.position.z = 0;
  
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, robot_pose_[2]);

  odom_msg->pose.pose.orientation.x = q.x();
  odom_msg->pose.pose.orientation.y = q.y();
  odom_msg->pose.pose.orientation.z = q.z();
  odom_msg->pose.pose.orientation.w = q.w();

  odom_msg->twist.twist.linear.x = robot_vel_[0];
  odom_msg->twist.twist.angular.z = robot_vel_[2];

  // TODO(Will Son): Find more accurate covariance.
  odom_msg->pose.covariance[0] = 0.05;
  odom_msg->pose.covariance[7] = 0.05;
  odom_msg->pose.covariance[14] = 1.0e-9;
  odom_msg->pose.covariance[21] = 1.0e-9;
  odom_msg->pose.covariance[28] = 1.0e-9;
  odom_msg->pose.covariance[35] = 0.0872665;

  odom_msg->twist.covariance[0] = 0.001;
  odom_msg->twist.covariance[7] = 1.0e-9;
  odom_msg->twist.covariance[14] = 1.0e-9;
  odom_msg->twist.covariance[21] = 1.0e-9;
  odom_msg->twist.covariance[28] = 1.0e-9;
  odom_msg->twist.covariance[35] = 0.001;

  geometry_msgs::msg::TransformStamped odom_tf;

  odom_tf.transform.translation.x = odom_msg->pose.pose.position.x;
  odom_tf.transform.translation.y = odom_msg->pose.pose.position.y;
  odom_tf.transform.translation.z = odom_msg->pose.pose.position.z;
  odom_tf.transform.rotation = odom_msg->pose.pose.orientation;

  odom_tf.header.frame_id = frame_id_of_odometry_;
  odom_tf.child_frame_id = child_frame_id_of_odometry_;
  odom_tf.header.stamp = now;

  odom_pub_->publish(std::move(odom_msg)); // 发布相对里程
  
  // 绝对里程
  std_msgs::msg::Float64 wheel_absolute_odom_msg;
  wheel_absolute_odom_msg.data = wheel_absolute_odom_;
  wheel_absolute_odom_pub_->publish(std::move(wheel_absolute_odom_msg));

  if (publish_tf_) { // 是否发布tf坐标 odom->base_footprint
    tf_broadcaster_->sendTransform(odom_tf);
  }
}

void Odometry::update_joint_state(
  const std::shared_ptr<sensor_msgs::msg::JointState const> & joint_state)
{
  diff_joint_velocity_[0] = joint_state->velocity[0]; 
  diff_joint_velocity_[1] = -(joint_state->velocity[1]);
  diff_joint_velocity_[2] = joint_state->velocity[2];
  diff_joint_velocity_[3] = -(joint_state->velocity[3]);
}

void Odometry::update_imu(const std::shared_ptr<sensor_msgs::msg::Imu const> & imu)
{
  tf2::Quaternion q(imu->orientation.x,imu->orientation.y,imu->orientation.z,imu->orientation.w);
  tf2::Matrix3x3 m(q);  // 确保这里正确使用了 tf2::Matrix3x3
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);
  imu_angle_ = yaw;

  if(debug_){
    RCLCPP_INFO(nh_->get_logger(), "roll : %f, pitch : %f, imu_angle_ : %f", roll, pitch, imu_angle_);
  }
}

bool Odometry::calculate_odometry(const rclcpp::Duration & duration)
{
  // velocity value of wheel m/s
  double wheel_vel_l = (diff_joint_velocity_[0] + diff_joint_velocity_[2])/2;
  double wheel_vel_r = (diff_joint_velocity_[1] + diff_joint_velocity_[3])/2;

  double delta_s = 0.0;
  double delta_theta = 0.0;

  double theta = 0.0;
  static double last_theta = 0.0;

  // v = translational velocity [m/s] 线速度
  // w = rotational velocity [rad/s] 角速度
  double v = 0.0;
  double w = 0.0;

  double step_time = duration.seconds() * time_scale_;

  if (step_time == 0.0) {
    return false;
  }

  if (std::isnan(wheel_vel_l)) {
    wheel_vel_l = 0.0;
  }

  if (std::isnan(wheel_vel_r)) {
    wheel_vel_r = 0.0;
  }

  delta_s = (wheel_vel_l + wheel_vel_r) / 2.0; // Vcx

  if (use_imu_) {
    if (last_theta_initialized_) {
      theta = imu_angle_;
      delta_theta = theta - last_theta;
    }else{
      theta = imu_angle_;
      last_theta = imu_angle_;
      delta_theta = theta - last_theta;
      last_theta_initialized_ = true;
    }
  }else{
    theta = ((wheel_vel_r - wheel_vel_l) / wheels_separation_) * (step_time/2);
    delta_theta = (fabs(theta) > 1e-9) ? (theta - robot_pose_w_offset_) : theta;
  }

  // compute absolute odom
  wheel_absolute_odom_ += delta_s * step_time;

  // compute odometric pose
  robot_pose_[0] += delta_s * cos(robot_pose_[2] + (delta_theta / 2.0)) * step_time;
  robot_pose_[1] += delta_s * sin(robot_pose_[2] + (delta_theta / 2.0)) * step_time;
  robot_pose_[2] += delta_theta;
  if(debug_){
    RCLCPP_INFO(nh_->get_logger(), "delta_theta: %f", delta_theta);
    RCLCPP_INFO(nh_->get_logger(), "robot_pose_[0]: %f, robot_pose_[1]: %f, robot_pose_[2]: %f", robot_pose_[0], robot_pose_[1], robot_pose_[2]);
  }

  if (odom_csv_file_.is_open()) {
    if (odom_csv_file_.tellp() == 0) {
        odom_csv_file_ << "time,wheel_vel_l,wheel_vel_r,pose_x,pose_y,delta_theta,angle" << std::endl;
    }
    RCLCPP_INFO(nh_->get_logger(), "delta_theta: %f", delta_theta);
    odom_csv_file_ << std::fixed << std::setprecision(16)
                        << nh_->get_clock()->now().seconds() << ","
                        << wheel_vel_l << ","
                        << wheel_vel_r << ","
                        << robot_pose_[0] << ","
                        << robot_pose_[1] << ","
                        << delta_theta << ","
                        << robot_pose_[2] << std::endl;

    RCLCPP_INFO(nh_->get_logger(),"Successfully record odom data in csv!!!");
  }

  // 写入数据到CSV，保留6位小数
  if (wheel_absoluate_odom_csv_file_.is_open()) {
    if (wheel_absoluate_odom_csv_file_.tellp() == 0) { // 文件刚打开且为空
      wheel_absoluate_odom_csv_file_ << "time, wheel_absoluate_odom" << std::endl;
  }
    wheel_absoluate_odom_csv_file_ << std::fixed <<std::setprecision(16)
                                 << nh_->get_clock()->now().seconds()<< ","
                                 << wheel_absolute_odom_ << std::endl;

    RCLCPP_INFO(nh_->get_logger(),"wheel_absoluate_odom: %f", wheel_absolute_odom_);
    RCLCPP_INFO(nh_->get_logger(),"Successfully record wheel_absoluate_odom data in csv!!!");
  }
  
  // compute odometric instantaneouse velocity
  v = delta_s; // Vcx
  // w = delta_theta / step_time / 2;   // Wc
  w = delta_theta / step_time;   // Wc

  // RCLCPP_INFO(nh_->get_logger(), "odometry 线速度v: %f, 角速度w: %f", v, w);
  robot_vel_[0] = v;
  robot_vel_[1] = 0.0;
  robot_vel_[2] = w;

  last_theta = theta;
  return true;
}
