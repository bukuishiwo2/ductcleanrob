#include "mecanum_odometry/mecanum_odometry.hpp"

using namespace mecanum_drive_controller;

MecanumDriveController::MecanumDriveController(string node_name)
    : rclcpp::Node(node_name)
{
    this->declare_parameter<double>("wheels_radius", 0.0635);
    this->declare_parameter<double>("wheel_base", 0.286);
    this->declare_parameter<double>("track_width", 0.30);
    this->declare_parameter<string>("odom_frame_id", std::string("odom"));
    this->declare_parameter<string>("base_frame_id", std::string("base_footprint"));
    this->declare_parameter<bool>("enable_odom_tf", false);
    this->declare_parameter<bool>("debug", true);
    this->declare_parameter<bool>("use_imu", true);

    this->get_parameter_or<double>("wheels_radius", wheel_radius_, 0.0635);
    this->get_parameter_or<double>("wheel_base", wheel_base_, 0.286);
    this->get_parameter_or<double>("track_width", track_width_, 0.30);
    this->get_parameter_or<string>("odom_frame_id", odom_frame_id_, std::string("odom"));
    this->get_parameter_or<string>("base_frame_id", base_frame_id_, std::string("base_footprint"));
    this->get_parameter_or<bool>("enable_odom_tf", publish_tf_, false);
    this->get_parameter_or<bool>("debug", debug_, true);
    this->get_parameter_or<bool>("use_imu", use_imu_, true);

    // 协方差（只填对角线）
    auto pose_diag  = declare_parameter<std::vector<double>>("pose_covariance_diagonal",
                        {0.01, 0.01, 1e6, 1e6, 1e6, 0.02});
    auto twist_diag = declare_parameter<std::vector<double>>("twist_covariance_diagonal",
                        {0.1,  0.1,  1e6, 1e6, 1e6, 0.2});

    // ---- 里程计对象参数 ----
    lx_plus_ly_ = (wheel_base_ + track_width_) / 2;
    odometry_.init(this->get_clock()->now(), base_frame_offset_);
    odometry_.setWheelsParams(lx_plus_ly_, wheel_radius_);

    // ---- 发布器 ----
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("mecanum_odometry", qos);
    if (publish_tf_) tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    absolute_position_x_pub_ = create_publisher<std_msgs::msg::Float64>("wheel_absolute_odom", qos);

    // ---- 订阅 joint_states ----
    if (use_imu_) {
        RCLCPP_INFO(this->get_logger(), "use_imu_ is : %d, is True", use_imu_);
        uint32_t queue_size = 100;
        joint_state_imu_sync_ = std::make_shared<SynchronizerJointStateImu>(queue_size);

        msg_ftr_joint_state_sub_ = 
            std::make_shared<message_filters::Subscriber<sensor_msgs::msg::JointState>>(
                this,
                "wheel_joint_states");

        msg_ftr_imu_sub_ = 
            std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Imu>>(
                this,
                "imu/data");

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
                &MecanumDriveController::joint_state_and_imu_callback,
                this,
                std::placeholders::_1,
                std::placeholders::_2));
    } else {
      wheel_joint_sub_ = create_subscription<sensor_msgs::msg::JointState>("wheel_joint_states", qos, 
        std::bind(&MecanumDriveController::onJointState, this, std::placeholders::_1));
    }

  // 填写协方差对角线
  for (size_t i=0;i<6 && i<pose_diag.size();++i)
    odom_msg_.pose.covariance[i*6+i] = pose_diag[i];
  for (size_t i=0;i<6 && i<twist_diag.size();++i)
    odom_msg_.twist.covariance[i*6+i] = twist_diag[i];

  // 打印时间戳的秒数
  // RCLCPP_INFO(this->get_logger(), "Last timestamp: %.6f", last_stamp_.seconds());

  RCLCPP_INFO(this->get_logger(), "MecanumDriveController ready😊.");
}

void MecanumDriveController::update_imu(const std::shared_ptr<sensor_msgs::msg::Imu const> & imu)
{
  tf2::Quaternion q(imu->orientation.x,imu->orientation.y,imu->orientation.z,imu->orientation.w);
  tf2::Matrix3x3 m(q);  // 确保这里正确使用了 tf2::Matrix3x3
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);
  imu_angle_ = yaw;
  angular_velocity_z_ = imu->angular_velocity.z;
}

void MecanumDriveController::joint_state_and_imu_callback(const sensor_msgs::msg::JointState::ConstSharedPtr& joint_state_msg,
                                                          const sensor_msgs::msg::Imu::ConstSharedPtr& imu_msg)
{
  // RCLCPP_INFO(this->get_logger(), "joint_state_and_imu_callback");
  // dt：优先使用 JointState 的 header.stamp
  rclcpp::Time now = joint_state_msg->header.stamp;
  if (now.nanoseconds() == 0) now = this->now(); // 没有时间戳就用当前时间
  double dt = last_stamp_.nanoseconds()==0 ? 0.0 : (now - last_stamp_).seconds();
  // RCLCPP_INFO(this->get_logger(), "dt: %lf", dt);
  last_stamp_ = now;
  if (dt <= 0.0) return; // 第一次或时间回退，跳过
  // [w_fl w_fl w_rr w_rl] m/s
  const double w_fl = joint_state_msg->velocity[FRONT_LEFT];
  const double w_fr = -joint_state_msg->velocity[FRONT_RIGHT];
  const double w_rr = -joint_state_msg->velocity[REAR_RIGHT];
  const double w_rl = joint_state_msg->velocity[REAR_LEFT];
  update_imu(imu_msg);
  // 调用里程计更新（注意轮序：FL, RL, RR, FR）
  if (!odometry_.update(w_fl, w_rl, w_rr, w_fr, dt, imu_angle_, angular_velocity_z_, use_imu_)) return;

  // Publish odometry message
  // Compute and store orientation info
  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, odometry_.getRz());

  // Publish absolute position (x component)
  auto absolute_position_x_msg = std::make_unique<std_msgs::msg::Float64>();
  absolute_position_x_msg->data = odometry_.getAbsolueX();
  absolute_position_x_pub_->publish(std::move(absolute_position_x_msg));

  // ---- 发布 Odom ----
  odom_msg_.header.stamp = now;
  odom_msg_.header.frame_id = odom_frame_id_;
  odom_msg_.child_frame_id  = base_frame_id_;

  odom_msg_.pose.pose.position.x = odometry_.getX();
  odom_msg_.pose.pose.position.y = odometry_.getY();
  odom_msg_.pose.pose.position.z = 0.0;

  odom_msg_.pose.pose.orientation = tf2::toMsg(orientation);

  odom_msg_.twist.twist.linear.x  = odometry_.getVx();
  odom_msg_.twist.twist.linear.y  = odometry_.getVy();
  odom_msg_.twist.twist.angular.z = odometry_.getWz();

  odom_pub_->publish(odom_msg_);

  // ---- 可选发布 TF: odom -> base ----
  if (publish_tf_ && tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = now;
      tf.header.frame_id = odom_frame_id_;
      tf.child_frame_id  = base_frame_id_;
      tf.transform.translation.x = odometry_.getX();
      tf.transform.translation.y = odometry_.getY();
      tf.transform.translation.z = 0.0;
      tf.transform.rotation = odom_msg_.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
  }

}

void MecanumDriveController::onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    // [w_fl w_fl w_rr w_rl] m/s
    const double w_fl = msg->velocity[FRONT_LEFT];
    const double w_fr = -msg->velocity[FRONT_RIGHT];
    const double w_rr = -msg->velocity[REAR_RIGHT];
    const double w_rl = msg->velocity[REAR_LEFT];

    // dt：优先使用 JointState 的 header.stamp
    rclcpp::Time now = msg->header.stamp;
    if (now.nanoseconds() == 0) now = this->now(); // 没有时间戳就用当前时间
    double dt = last_stamp_.nanoseconds()==0 ? 0.0 : (now - last_stamp_).seconds();
    // RCLCPP_INFO(this->get_logger(), "dt: %lf", dt);
    last_stamp_ = now;
    if (dt <= 0.0) return; // 第一次或时间回退，跳过

    // 调用里程计更新（注意轮序：FL, RL, RR, FR）
    if (!odometry_.update(w_fl, w_rl, w_rr, w_fr, dt, imu_angle_, angular_velocity_z_, use_imu_)) return;

    // Publish odometry message
    // Compute and store orientation info
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, odometry_.getRz());

    // Publish absolute position (x component)
    auto absolute_position_x_msg = std::make_unique<std_msgs::msg::Float64>();
    absolute_position_x_msg->data = odometry_.getAbsolueX();
    absolute_position_x_pub_->publish(std::move(absolute_position_x_msg));

    // ---- 发布 Odom ----
    odom_msg_.header.stamp = now;
    odom_msg_.header.frame_id = odom_frame_id_;
    odom_msg_.child_frame_id  = base_frame_id_;

    odom_msg_.pose.pose.position.x = odometry_.getX();
    odom_msg_.pose.pose.position.y = odometry_.getY();
    odom_msg_.pose.pose.position.z = 0.0;

    odom_msg_.pose.pose.orientation = tf2::toMsg(orientation);

    odom_msg_.twist.twist.linear.x  = odometry_.getVx();
    odom_msg_.twist.twist.linear.y  = odometry_.getVy();
    odom_msg_.twist.twist.angular.z = odometry_.getWz();

    odom_pub_->publish(odom_msg_);

    // ---- 可选发布 TF: odom -> base ----
    if (publish_tf_ && tf_broadcaster_) {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = now;
        tf.header.frame_id = odom_frame_id_;
        tf.child_frame_id  = base_frame_id_;
        tf.transform.translation.x = odometry_.getX();
        tf.transform.translation.y = odometry_.getY();
        tf.transform.translation.z = 0.0;
        tf.transform.rotation = odom_msg_.pose.pose.orientation;
        tf_broadcaster_->sendTransform(tf);
    }
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto mecanum_drive_controller = std::make_shared<mecanum_drive_controller::MecanumDriveController>("mecanum_drive_controller");
  rclcpp::spin(mecanum_drive_controller);
  rclcpp::shutdown();
  return 0;
}