#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "obstacle_dect_msgs/msg/obstacle_info.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int8.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <fstream>  // 需包含头文件

struct obstacle_data
{
    bool is_left = true;
    float pipe_width = 1.2f;
    float sides_distance = 0.0f;
    bool is_forward = true;
    uint8_t move_counter = 10;
    bool clean_status = false;
    bool arm_clean_status = true;
};


using namespace std;

class CenterAlignControllerMecanum : public rclcpp::Node
{
public:
    CenterAlignControllerMecanum();
    ~CenterAlignControllerMecanum();
    void operation_mode_callback(const std_msgs::msg::Int32::SharedPtr operation_mode);
    void speed_gear_callback(const std_msgs::msg::Int32::SharedPtr speed_gear);
    void obs_callback(const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg);
    void armMoveStateCallback(const std_msgs::msg::Int8::SharedPtr _data);
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr _msg);
    void control_timer_callback();
    void armCleanStatusCallback(const std_msgs::msg::Bool::SharedPtr _data);
    double ekfFilter(double z);


private:
    double center_threshold_=0., forward_speed_=0., angular_gain_=0., front_stop_distance_=0., angle_threshold_=0., sides_stop_distance_=0.;
    float angle_vel_scale_=0., sides_threshold_=0., sides_distances_=0., rad_k_scale_=0., speed_gear_scale_=0.;
    rclcpp::Subscription<obstacle_dect_msgs::msg::ObstacleInfo>::SharedPtr sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr line_patrol_mode_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr setMotor_Posmode_pub_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr arm_move_state_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr operation_mode_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr cmd_speed_gear_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_clean_status_sub_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    bool debug_=false, arm_clean_status_=false;
    string operation_mode_topic_, speed_gear_topic_, pub_line_patrol_mode_topic_;
    string y_safe_dist_topic_, arm_clean_status_topic_, car_running_status_topic_;
    float y_safe_dist_=0., rotation_angle_=0.;
    int32_t line_patrol_mode_, speed_gear_=0.;
    float left_error_=0., error_=0., right_error_=0.;
    uint8_t frequency_=0;
    uint8_t is_line_patrol_=0;
    uint8_t arm_move_state_=0;
    uint8_t car_move_state_=0;
    uint8_t move_counter_=0;
    std_msgs::msg::Int32 line_patrol_mode_data_;
    std_msgs::msg::Bool car_running_status_;
    bool init_arm_status_=false;
    bool car_stop_state_=false;
    float linear_y_=0.;
    obstacle_data obstacle_data_;
    enum class Phase { LEFT, RIGHT, FOWARD, NORMAL };

    // ---- IMU 纠偏相关参数 ----
    double g_ = 9.81;                 // 重力加速度
    double kp_tilt_x_ = 0.8;          // 姿态(俯仰) -> X纠偏比例
    double kp_x_ = 0.4;               // X位移 -> X纠偏比例
    double kd_x_ = 0.1;               // X速度 -> X纠偏微分
    double x_leak_ = 0.01;           // X积分泄放
    double vx_leak_ = 0.02;           // Vx泄放
    double imu_dt_ = 0.01;            // 处理周期(秒)，与timer频率一致50Hz
    double max_correction_x_ = 0.15;  // X纠偏限幅 (m/s)
    int imu_correction_sign_ = -1;    // 纠偏方向的符号(底盘坐标系差异时可置为+1或-1)

    // ---- IMU 订阅与状态 ----
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    bool have_imu_ = false;
    double x_est_ = 0.0;  // 世界系X估计（积分）
    double vx_est_ = 0.0; // 世界系X速度估计
    double correction_x_ = 0.0; // 实时X纠偏速度（叠加到cmd.linear.x）
    
    bool init_imu=false;
    double last_ax_=0.0f;
    rclcpp::Time last_stamp_{};
    double imu_vx_ = 0.0; 
    double imu_x_ = 0.0;

    Phase avoidance_phase_ = Phase::NORMAL;
    std::ofstream imu_csv_file_;
};
