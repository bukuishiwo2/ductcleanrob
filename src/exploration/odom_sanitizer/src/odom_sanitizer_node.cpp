#include <algorithm>
#include <cmath>
#include <deque>
#include <initializer_list>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

/*
 * odom_sanitizer
 *
 * 放在 robot_localization EKF 之前，作为轮速计/视觉里程计的物理一致性质检层。
 * 节点不直接丢弃传感器，而是根据 IMU、cmd_vel 与 odom 的残差动态放大协方差，
 * 让 EKF 在异常期间自动降低对应观测权重，实现“软熔断”。
 */
namespace
{
constexpr double kEpsilon = 1e-9;

// ROS Odometry 6x6 covariance 按行展开：[x, y, z, roll, pitch, yaw]。
std::size_t covIndex(std::size_t row, std::size_t col)
{
  return row * 6U + col;
}

bool isZeroStamp(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0U;
}

bool allFinite(std::initializer_list<double> values)
{
  return std::all_of(values.begin(), values.end(), [](double value) {
    return std::isfinite(value);
  });
}
}  // namespace

class OdomSanitizerNode final : public rclcpp::Node
{
public:
  OdomSanitizerNode()
  : Node("odom_sanitizer")
  {
    declareParameters();
    loadParameters();

    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(queue_depth_);
    auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(queue_depth_)).reliable();

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, sensor_qos,
      std::bind(&OdomSanitizerNode::imuCallback, this, std::placeholders::_1));

    // mecanum_odometry / wheel_absolute_odom 为 Reliable；勿用 SensorDataQoS(BEST_EFFORT)
    wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      wheel_raw_topic_, cmd_qos,
      std::bind(&OdomSanitizerNode::wheelCallback, this, std::placeholders::_1));

    vo_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      vo_raw_topic_, sensor_qos,
      std::bind(&OdomSanitizerNode::voCallback, this, std::placeholders::_1));

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, cmd_qos,
      std::bind(&OdomSanitizerNode::cmdCallback, this, std::placeholders::_1));

    wheel_pub_ = create_publisher<nav_msgs::msg::Odometry>(wheel_healthy_topic_, cmd_qos);
    vo_pub_ = create_publisher<nav_msgs::msg::Odometry>(vo_healthy_topic_, cmd_qos);

    RCLCPP_INFO(
      get_logger(),
      "odom_sanitizer started: imu=%s wheel=%s vo=%s cmd=%s",
      imu_topic_.c_str(), wheel_raw_topic_.c_str(), vo_raw_topic_.c_str(),
      cmd_vel_topic_.c_str());
  }

private:
  void declareParameters()
  {
    // 话题名全部参数化，便于在不同底盘/仿真/实机中通过 launch remap 或参数覆盖。
    declare_parameter<std::string>("imu_topic", "/imu/data");
    declare_parameter<std::string>("wheel_raw_topic", "/odom_wheel_raw");
    declare_parameter<std::string>("vo_raw_topic", "/odom_vo_raw");
    declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    declare_parameter<std::string>("wheel_healthy_topic", "/odom_wheel_healthy");
    declare_parameter<std::string>("vo_healthy_topic", "/odom_vo_healthy");

    declare_parameter<int>("queue_depth", 50);

    // IMU 低通：alpha 越小越平滑，但会带来更大延迟。管道内电机高频振动建议 0.10~0.25。
    declare_parameter<double>("imu_alpha", 0.15);

    // 轮速计异常阈值：分别对应线加速度残差和 yaw 角速度残差。
    declare_parameter<double>("wheel_accel_residual_threshold", 1.5);
    declare_parameter<double>("wheel_yaw_residual_threshold", 0.2);

    // cmd_vel 自身正在剧烈加速时，不把 wheel_ax 与 IMU 的短时差异误判为直线打滑。
    declare_parameter<double>("cmd_accel_small_threshold", 0.5);

    // VO 假死判据：cmd 和轮速都显示在走，但 VO 速度接近 0。
    declare_parameter<double>("vo_cmd_active_threshold", 0.2);
    declare_parameter<double>("vo_wheel_moving_threshold", 0.15);
    declare_parameter<double>("vo_deadlock_velocity_threshold", 0.05);

    // VO 残差阈值：freeze 用于指数惩罚，spike 用于中值滤波后的单点毛刺检测。
    declare_parameter<double>("vo_freeze_residual_threshold", 0.15);
    declare_parameter<double>("vo_velocity_spike_threshold", 0.3);

    // 管道内正常运动 roll/pitch 应近似稳定；若此时 VO z 突跳，通常是视觉匹配串行。
    declare_parameter<double>("vo_z_jump_threshold", 0.1);
    declare_parameter<double>("imu_stable_angle_threshold", 0.05);
    declare_parameter<int>("vo_median_window_size", 5);

    // 协方差软惩罚：base_cov * exp(gamma * (R/T)^2)，并用 max_dynamic_covariance 饱和。
    declare_parameter<double>("covariance_gamma", 2.0);
    declare_parameter<double>("max_dynamic_covariance", 500.0);

    // 若上游已经给了更大的协方差，默认不把它降低，避免“质检层”反向提高信任度。
    declare_parameter<bool>("preserve_larger_input_covariance", true);

    // 基础方差：没有异常时写入/保持的最低观测噪声基准，需与 EKF 配置量级一致。
    declare_parameter<double>("wheel_base_cov_x", 0.02);
    declare_parameter<double>("wheel_base_cov_yaw", 0.02);
    declare_parameter<double>("vo_base_cov_x", 0.02);
    declare_parameter<double>("vo_base_cov_z", 0.05);
    declare_parameter<double>("vo_base_cov_orientation", 0.05);
  }

  void loadParameters()
  {
    get_parameter("imu_topic", imu_topic_);
    get_parameter("wheel_raw_topic", wheel_raw_topic_);
    get_parameter("vo_raw_topic", vo_raw_topic_);
    get_parameter("cmd_vel_topic", cmd_vel_topic_);
    get_parameter("wheel_healthy_topic", wheel_healthy_topic_);
    get_parameter("vo_healthy_topic", vo_healthy_topic_);

    queue_depth_ = static_cast<int>(std::max<int64_t>(1, get_parameter("queue_depth").as_int()));

    // clamp alpha，避免参数写错导致低通滤波变成发散滤波。
    get_parameter("imu_alpha", imu_alpha_);
    imu_alpha_ = std::clamp(imu_alpha_, 0.0, 1.0);
    get_parameter("wheel_accel_residual_threshold", wheel_accel_residual_threshold_);
    get_parameter("wheel_yaw_residual_threshold", wheel_yaw_residual_threshold_);
    get_parameter("cmd_accel_small_threshold", cmd_accel_small_threshold_);

    get_parameter("vo_cmd_active_threshold", vo_cmd_active_threshold_);
    get_parameter("vo_wheel_moving_threshold", vo_wheel_moving_threshold_);
    get_parameter("vo_deadlock_velocity_threshold", vo_deadlock_velocity_threshold_);
    get_parameter("vo_freeze_residual_threshold", vo_freeze_residual_threshold_);
    get_parameter("vo_velocity_spike_threshold", vo_velocity_spike_threshold_);
    get_parameter("vo_z_jump_threshold", vo_z_jump_threshold_);
    get_parameter("imu_stable_angle_threshold", imu_stable_angle_threshold_);
    vo_median_window_size_ =
      static_cast<std::size_t>(std::max<int64_t>(1, get_parameter("vo_median_window_size").as_int()));

    get_parameter("covariance_gamma", covariance_gamma_);
    get_parameter("max_dynamic_covariance", max_dynamic_covariance_);
    max_dynamic_covariance_ = std::max(1.0, max_dynamic_covariance_);
    get_parameter("preserve_larger_input_covariance", preserve_larger_input_covariance_);

    get_parameter("wheel_base_cov_x", wheel_base_cov_x_);
    get_parameter("wheel_base_cov_yaw", wheel_base_cov_yaw_);
    get_parameter("vo_base_cov_x", vo_base_cov_x_);
    get_parameter("vo_base_cov_z", vo_base_cov_z_);
    get_parameter("vo_base_cov_orientation", vo_base_cov_orientation_);
  }

  rclcpp::Time stampOrNow(const builtin_interfaces::msg::Time & stamp) const
  {
    // 部分调试源可能不给 header stamp；用当前 ROS time 保证差分逻辑仍可工作。
    if (isZeroStamp(stamp)) {
      return now();
    }
    return rclcpp::Time(stamp);
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    const auto stamp = stampOrNow(msg->header.stamp);
    bool time_reset = false;
    const double raw_ax = msg->linear_acceleration.x;
    const double raw_wz = msg->angular_velocity.z;

    if (!allFinite({
          raw_ax,
          raw_wz,
          msg->orientation.x,
          msg->orientation.y,
          msg->orientation.z,
          msg->orientation.w})) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "IMU frame contains non-finite acceleration/angular velocity/orientation; frame dropped.");
      return;
    }

    {
      std::lock_guard<std::mutex> lock(state_mutex_);

      // rosbag 倒放/重启传感器可能造成时间倒流，必须清空历史，避免跨时间段差分。
      if (has_imu_stamp_ && stamp < last_imu_stamp_) {
        resetAllStateLocked();
        time_reset = true;
      }

      // 一阶低通：抑制电机/管壁振动导致的高频 IMU 噪声。
      if (!has_imu_) {
        smoothed_imu_ax_ = raw_ax;
        smoothed_imu_wz_ = raw_wz;
        has_imu_ = true;
      } else {
        smoothed_imu_ax_ = imu_alpha_ * raw_ax + (1.0 - imu_alpha_) * smoothed_imu_ax_;
        smoothed_imu_wz_ = imu_alpha_ * raw_wz + (1.0 - imu_alpha_) * smoothed_imu_wz_;
      }

      updateRollPitchLocked(*msg);
      last_imu_stamp_ = stamp;
      has_imu_stamp_ = true;
    }

    if (time_reset) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500,
        "IMU timestamp moved backwards; odom_sanitizer histories were reset.");
    }
  }

  void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    const auto stamp = now();
    const double vx = msg->linear.x;
    const double wz = msg->angular.z;

    if (!allFinite({vx, wz})) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "cmd_vel contains non-finite linear.x/angular.z; frame dropped.");
      return;
    }

    std::lock_guard<std::mutex> lock(state_mutex_);

    if (has_cmd_stamp_) {
      const double dt = (stamp - last_cmd_stamp_).seconds();
      if (dt > kEpsilon) {
        // cmd_ax 用来判断“导航层是否真的要求快速加速”，防止误判轮速打滑。
        cmd_ax_ = (vx - last_cmd_vx_) / dt;
      }
    }

    last_cmd_vx_ = vx;
    last_cmd_wz_ = wz;
    last_cmd_stamp_ = stamp;
    has_cmd_stamp_ = true;
  }

  void wheelCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    auto out = *msg;
    const auto stamp = stampOrNow(msg->header.stamp);
    const double wheel_vx = msg->twist.twist.linear.x;
    const double wheel_wz = msg->twist.twist.angular.z;

    if (!allFinite({wheel_vx, wheel_wz})) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Wheel odom twist contains non-finite linear.x/angular.z; frame dropped.");
      return;
    }

    // Callback 中先在锁内计算健康度与目标方差，出锁后再发布/打日志，减少锁占用时间。
    bool publish = true;
    bool time_reset = false;
    bool invalid_dt = false;
    bool linear_slip = false;
    bool yaw_slip = false;
    double accel_residual = 0.0;
    double yaw_residual = 0.0;
    double x_cov = wheel_base_cov_x_;
    double yaw_cov = wheel_base_cov_yaw_;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);

      // 时间倒流说明历史速度不可再用于 dv/dt，重置所有跨传感器状态。
      if (has_wheel_stamp_ && stamp < last_wheel_stamp_) {
        resetAllStateLocked();
        time_reset = true;
      }

      if (has_wheel_stamp_) {
        const double dt = (stamp - last_wheel_stamp_).seconds();
        if (dt <= kEpsilon) {
          // 同时间戳或乱序帧不能做分母，直接丢弃，避免 NaN 进入 EKF。
          invalid_dt = true;
          publish = false;
        } else {
          const double wheel_ax = (wheel_vx - last_wheel_vx_) / dt;
          if (has_imu_) {
            // wheel_ax 是编码器速度差分得到的“轮上理论加速度”，与 IMU 机体加速度做残差。
            accel_residual = std::abs(wheel_ax - smoothed_imu_ax_);
            yaw_residual = std::abs(wheel_wz - smoothed_imu_wz_);

            const bool cmd_has_large_accel_intent =
              has_cmd_stamp_ && std::abs(cmd_ax_) > cmd_accel_small_threshold_;
            const bool wheel_follows_cmd_accel_intent =
              cmd_has_large_accel_intent && wheel_ax * cmd_ax_ > 0.0;

            linear_slip =
              accel_residual > wheel_accel_residual_threshold_ &&
              !wheel_follows_cmd_accel_intent;
            yaw_slip = yaw_residual > wheel_yaw_residual_threshold_;

            // 异常越严重，协方差按指数放大；不硬切断，交给 EKF 自然降权。
            if (linear_slip) {
              x_cov = dynamicCovariance(
                wheel_base_cov_x_, accel_residual, wheel_accel_residual_threshold_);
            }
            if (yaw_slip) {
              yaw_cov = dynamicCovariance(
                wheel_base_cov_yaw_, yaw_residual, wheel_yaw_residual_threshold_);
            }
          }
        }
      }

      // 即使当前帧异常，也更新最近速度；下一帧差分仍基于最新物理读数。
      last_wheel_vx_ = wheel_vx;
      last_wheel_wz_ = wheel_wz;
      last_wheel_stamp_ = stamp;
      has_wheel_stamp_ = true;
    }

    if (time_reset) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500,
        "Wheel odom timestamp moved backwards; odom_sanitizer histories were reset.");
    }
    if (invalid_dt) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500,
        "Wheel odom dt <= 0; frame dropped to avoid division by zero.");
    }
    if (!publish) {
      return;
    }

    // 轮速计主要影响平动 x 与 yaw；y/z/roll/pitch 通常不应由轮速强约束。
    applyCovariance(out.pose.covariance, covIndex(0, 0), x_cov);
    applyCovariance(out.twist.covariance, covIndex(0, 0), x_cov);
    applyCovariance(out.pose.covariance, covIndex(5, 5), yaw_cov);
    applyCovariance(out.twist.covariance, covIndex(5, 5), yaw_cov);

    if (linear_slip) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500,
        "Wheel linear slip suspected: residual=%.3f threshold=%.3f cov_x=%.3f",
        accel_residual, wheel_accel_residual_threshold_, x_cov);
    }
    if (yaw_slip) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500,
        "Wheel yaw slip suspected: residual=%.3f threshold=%.3f cov_yaw=%.3f",
        yaw_residual, wheel_yaw_residual_threshold_, yaw_cov);
    }

    wheel_pub_->publish(out);
  }

  void voCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    auto out = *msg;
    const auto stamp = stampOrNow(msg->header.stamp);
    const double raw_vo_vx = msg->twist.twist.linear.x;
    const double current_z = msg->pose.pose.position.z;

    if (!allFinite({raw_vo_vx, current_z})) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "VO odom contains non-finite linear.x/pose.z; frame dropped.");
      return;
    }

    // VO 的处理重点是：速度假死、速度单点毛刺，以及 Z/姿态不合理跳变。
    bool publish = true;
    bool time_reset = false;
    bool invalid_dt = false;
    bool vo_freeze = false;
    bool vo_velocity_spike = false;
    bool vo_z_jump = false;
    double freeze_residual = 0.0;
    double velocity_spike_residual = 0.0;
    double z_jump_residual = 0.0;
    double x_cov = vo_base_cov_x_;
    double z_cov = vo_base_cov_z_;
    double orientation_cov = vo_base_cov_orientation_;
    double filtered_vo_vx = raw_vo_vx;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);

      // VO 重启或 rosbag 倒放时，清掉中值窗口和 z 历史，避免跨段误报。
      if (has_vo_stamp_ && stamp < last_vo_stamp_) {
        resetAllStateLocked();
        time_reset = true;
      }

      if (has_vo_stamp_) {
        const double dt = (stamp - last_vo_stamp_).seconds();
        if (dt <= kEpsilon) {
          // VO 时间戳不递增时，既不能用于跳变判断，也不应推入中值窗口。
          invalid_dt = true;
          publish = false;
        }
      }

      if (publish) {
        // 对 VO vx 做滑动窗口中值滤波，优先消除单帧误匹配速度尖峰。
        pushVoVelocityLocked(raw_vo_vx);
        filtered_vo_vx = medianVoVelocityLocked();
        out.twist.twist.linear.x = filtered_vo_vx;

        if (vo_vx_window_.size() >= vo_median_window_size_) {
          velocity_spike_residual = std::abs(raw_vo_vx - filtered_vo_vx);
          vo_velocity_spike = velocity_spike_residual > vo_velocity_spike_threshold_;
        }

        if (has_cmd_stamp_ && has_wheel_stamp_) {
          // “高重复纹理假死”：导航和轮速都显示前进，但 VO 锁死在接近 0。
          vo_freeze =
            std::abs(last_cmd_vx_) > vo_cmd_active_threshold_ &&
            std::abs(last_wheel_vx_) > vo_wheel_moving_threshold_ &&
            std::abs(filtered_vo_vx) < vo_deadlock_velocity_threshold_;

          if (vo_freeze) {
            const double cmd_gap = std::max(0.0, std::abs(last_cmd_vx_) - std::abs(filtered_vo_vx));
            const double wheel_gap =
              std::max(0.0, std::abs(last_wheel_vx_) - std::abs(filtered_vo_vx));
            freeze_residual = std::max(cmd_gap, wheel_gap);
          }
        }

        if (has_vo_pose_z_ && imu_attitude_stable_) {
          // 管道地面/姿态稳定时，VO 的 z 大跳通常来自错误匹配，不应强喂给 EKF。
          z_jump_residual = std::abs(current_z - last_vo_pose_z_);
          vo_z_jump = z_jump_residual > vo_z_jump_threshold_;
        }

        double x_residual = 0.0;
        double x_threshold = vo_freeze_residual_threshold_;
        if (vo_freeze) {
          x_residual = freeze_residual;
          x_threshold = vo_freeze_residual_threshold_;
        }
        if (vo_velocity_spike && velocity_spike_residual > x_residual) {
          x_residual = velocity_spike_residual;
          x_threshold = vo_velocity_spike_threshold_;
        }
        if (vo_freeze || vo_velocity_spike) {
          x_cov = dynamicCovariance(vo_base_cov_x_, x_residual, x_threshold);
        }

        if (vo_z_jump) {
          // z 跳变同时提高姿态方差，因为错误视觉几何常伴随姿态估计污染。
          z_cov = dynamicCovariance(vo_base_cov_z_, z_jump_residual, vo_z_jump_threshold_);
          orientation_cov = dynamicCovariance(
            vo_base_cov_orientation_, z_jump_residual, vo_z_jump_threshold_);
        }

        last_vo_pose_z_ = current_z;
        has_vo_pose_z_ = true;
        last_vo_stamp_ = stamp;
        has_vo_stamp_ = true;
      }
    }

    if (time_reset) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500,
        "VO timestamp moved backwards; odom_sanitizer histories were reset.");
    }
    if (invalid_dt) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500,
        "VO dt <= 0; frame dropped to avoid division by zero and stale median state.");
    }
    if (!publish) {
      return;
    }

    // VO 可信度主要通过 x、z 和姿态协方差表达；vx 使用滤波后的速度继续输出。
    applyCovariance(out.pose.covariance, covIndex(0, 0), x_cov);
    applyCovariance(out.twist.covariance, covIndex(0, 0), x_cov);
    applyCovariance(out.pose.covariance, covIndex(2, 2), z_cov);
    applyCovariance(out.pose.covariance, covIndex(3, 3), orientation_cov);
    applyCovariance(out.pose.covariance, covIndex(4, 4), orientation_cov);
    applyCovariance(out.pose.covariance, covIndex(5, 5), orientation_cov);
    applyCovariance(out.twist.covariance, covIndex(3, 3), orientation_cov);
    applyCovariance(out.twist.covariance, covIndex(4, 4), orientation_cov);
    applyCovariance(out.twist.covariance, covIndex(5, 5), orientation_cov);

    if (vo_freeze) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500,
        "VO velocity freeze suspected: residual=%.3f cmd=%.3f wheel=%.3f vo_filtered=%.3f cov_x=%.3f",
        freeze_residual, last_cmd_vx_, last_wheel_vx_, filtered_vo_vx, x_cov);
    }
    if (vo_velocity_spike) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500,
        "VO velocity spike suppressed by median filter: residual=%.3f cov_x=%.3f",
        velocity_spike_residual, x_cov);
    }
    if (vo_z_jump) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 500,
        "VO Z jump suspected while IMU roll/pitch stable: dz=%.3f cov_z=%.3f cov_orientation=%.3f",
        z_jump_residual, z_cov, orientation_cov);
    }

    vo_pub_->publish(out);
  }

  void updateRollPitchLocked(const sensor_msgs::msg::Imu & msg)
  {
    // 从 IMU 四元数解出 roll/pitch，只用于“姿态是否稳定”的辅助判据。
    const double x = msg.orientation.x;
    const double y = msg.orientation.y;
    const double z = msg.orientation.z;
    const double w = msg.orientation.w;

    const double sinr_cosp = 2.0 * (w * x + y * z);
    const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    imu_roll_ = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = 2.0 * (w * y - z * x);
    if (std::abs(sinp) >= 1.0) {
      imu_pitch_ = std::copysign(M_PI / 2.0, sinp);
    } else {
      imu_pitch_ = std::asin(sinp);
    }

    imu_attitude_stable_ =
      std::abs(imu_roll_) < imu_stable_angle_threshold_ &&
      std::abs(imu_pitch_) < imu_stable_angle_threshold_;
  }

  void pushVoVelocityLocked(double vx)
  {
    vo_vx_window_.push_back(vx);

    // 滑窗必须严格限长，长期运行时不能让 deque 随消息数增长。
    while (vo_vx_window_.size() > vo_median_window_size_) {
      vo_vx_window_.pop_front();
    }
  }

  double medianVoVelocityLocked() const
  {
    if (vo_vx_window_.empty()) {
      return 0.0;
    }

    std::vector<double> values(vo_vx_window_.begin(), vo_vx_window_.end());
    std::sort(values.begin(), values.end());
    const std::size_t mid = values.size() / 2U;
    if (values.size() % 2U == 0U) {
      return 0.5 * (values[mid - 1U] + values[mid]);
    }
    return values[mid];
  }

  double dynamicCovariance(double base_cov, double residual, double threshold) const
  {
    const double safe_base = std::max(std::abs(base_cov), kEpsilon);
    const double safe_threshold = std::max(std::abs(threshold), kEpsilon);
    const double ratio = std::max(0.0, residual) / safe_threshold;
    const double exponent = covariance_gamma_ * ratio * ratio;

    // exp(60) 已远超 EKF 可用范围，提前饱和，避免 Inf 进入矩阵求逆。
    if (exponent > 60.0) {
      return max_dynamic_covariance_;
    }

    const double cov = safe_base * std::exp(exponent);
    if (!std::isfinite(cov) || cov > max_dynamic_covariance_) {
      return max_dynamic_covariance_;
    }
    return cov;
  }

  template<typename CovarianceArray>
  void applyCovariance(CovarianceArray & covariance, std::size_t index, double value) const
  {
    if (index >= covariance.size()) {
      return;
    }
    const double saturated = std::clamp(value, 0.0, max_dynamic_covariance_);

    // 默认只升不降：如果上游传感器已经声明自己很不可信，这里不替它“洗白”。
    if (preserve_larger_input_covariance_ && std::isfinite(covariance[index]) &&
      covariance[index] > saturated)
    {
      return;
    }
    covariance[index] = saturated;
  }

  void resetAllStateLocked()
  {
    // 时间倒流后，跨传感器残差和滑窗都不再有物理意义，必须整体清空。
    has_imu_ = false;
    has_imu_stamp_ = false;
    has_cmd_stamp_ = false;
    has_wheel_stamp_ = false;
    has_vo_stamp_ = false;
    has_vo_pose_z_ = false;
    imu_attitude_stable_ = false;

    smoothed_imu_ax_ = 0.0;
    smoothed_imu_wz_ = 0.0;
    imu_roll_ = 0.0;
    imu_pitch_ = 0.0;
    last_cmd_vx_ = 0.0;
    last_cmd_wz_ = 0.0;
    cmd_ax_ = 0.0;
    last_wheel_vx_ = 0.0;
    last_wheel_wz_ = 0.0;
    last_vo_pose_z_ = 0.0;
    vo_vx_window_.clear();
  }

  std::string imu_topic_;
  std::string wheel_raw_topic_;
  std::string vo_raw_topic_;
  std::string cmd_vel_topic_;
  std::string wheel_healthy_topic_;
  std::string vo_healthy_topic_;

  // ---------------- 参数缓存：启动时读取，运行中保持稳定 ----------------
  int queue_depth_{50};

  // IMU 与轮速计质检参数。
  double imu_alpha_{0.15};
  double wheel_accel_residual_threshold_{1.5};
  double wheel_yaw_residual_threshold_{0.2};
  double cmd_accel_small_threshold_{0.5};

  // VO 质检参数。
  double vo_cmd_active_threshold_{0.2};
  double vo_wheel_moving_threshold_{0.15};
  double vo_deadlock_velocity_threshold_{0.05};
  double vo_freeze_residual_threshold_{0.15};
  double vo_velocity_spike_threshold_{0.3};
  double vo_z_jump_threshold_{0.1};
  double imu_stable_angle_threshold_{0.05};
  std::size_t vo_median_window_size_{5};

  // 协方差映射与饱和参数。
  double covariance_gamma_{2.0};
  double max_dynamic_covariance_{500.0};
  bool preserve_larger_input_covariance_{true};
  double wheel_base_cov_x_{0.02};
  double wheel_base_cov_yaw_{0.02};
  double vo_base_cov_x_{0.02};
  double vo_base_cov_z_{0.05};
  double vo_base_cov_orientation_{0.05};

  // ---------------- 共享运行状态：所有 callback 访问前必须持锁 ----------------
  std::mutex state_mutex_;

  // 历史有效标志，避免第一帧参与差分。
  bool has_imu_{false};
  bool has_imu_stamp_{false};
  bool has_cmd_stamp_{false};
  bool has_wheel_stamp_{false};
  bool has_vo_stamp_{false};
  bool has_vo_pose_z_{false};
  bool imu_attitude_stable_{false};

  // 上一帧时间戳，用于 dt 合法性检查和时间倒流检测。
  rclcpp::Time last_imu_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_cmd_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_wheel_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_vo_stamp_{0, 0, RCL_ROS_TIME};

  // IMU 滤波结果与最近控制/里程计状态。
  double smoothed_imu_ax_{0.0};
  double smoothed_imu_wz_{0.0};
  double imu_roll_{0.0};
  double imu_pitch_{0.0};
  double last_cmd_vx_{0.0};
  double last_cmd_wz_{0.0};
  double cmd_ax_{0.0};
  double last_wheel_vx_{0.0};
  double last_wheel_wz_{0.0};
  double last_vo_pose_z_{0.0};

  // VO 速度中值滤波窗口；容量由 vo_median_window_size_ 严格限制。
  std::deque<double> vo_vx_window_;

  // ROS I/O 句柄。
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr vo_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr wheel_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr vo_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;
  auto node = std::make_shared<OdomSanitizerNode>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
