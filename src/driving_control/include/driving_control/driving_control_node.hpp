#ifndef DRIVING_CONTROL__DRIVING_CONTROL_NODE_HPP
#define DRIVING_CONTROL__DRIVING_CONTROL_NODE_HPP

#include "driving_control/driving_control_common.hpp"
#include "driving_control/operation_mode_module.hpp"
#include "driving_control/driving_action_module.hpp"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "obstacle_dect_msgs/msg/obstacle_info.hpp"
#include "obstacle_dect_msgs/msg/robot_control.hpp"
#include "obstacle_dect_msgs/msg/arm_clean_update.hpp"
#include "obstacle_dect_msgs/msg/turn_info.hpp"
#include "obstacle_dect_msgs/msg/arm_clean_info.hpp"
#include "obstacle_dect_msgs/msg/local_obstacles_info.hpp"
#include "obstacle_dect_msgs/msg/car_clean_info.hpp"
#include "obstacle_dect_msgs/msg/avoidance_decision.hpp"
#include "obstacle_dect_msgs/msg/branch_info.hpp"
#include "std_msgs/msg/int8.hpp"
#include "std_srvs/srv/empty.hpp"

namespace driving_control {

/** 统一驾驶控制节点：仅负责 main、订阅/发布与按 mode 调度三模块，单一 cmd_vel 出口 */
class DrivingControlNode : public rclcpp::Node {
public:
    explicit DrivingControlNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~DrivingControlNode() override;

private:
    void setupSubscriptions();
    void setupPublishers();
    void controlTimerCallback();
    void drivingControlTimer();      // 使用新Turn方法的控制定时器

    void robotControlCallback(const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg);
    void armCleanUpdateCallback(const obstacle_dect_msgs::msg::ArmCleanUpdate::SharedPtr msg);
    void obstacleInfoCallback(const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg);
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void speedGearCallback(const std_msgs::msg::Int32::SharedPtr msg);
    void sbusVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void ySafeDistCallback(const std_msgs::msg::Float64::SharedPtr msg);
    void armCleanStatusCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void armCleanInfoCallback(const obstacle_dect_msgs::msg::ArmCleanInfo::SharedPtr msg);
    void localObstaclesCallback(const obstacle_dect_msgs::msg::LocalObstaclesInfo::SharedPtr msg);
    void avoidanceDecisionCallback(const obstacle_dect_msgs::msg::AvoidanceDecision::SharedPtr msg);
    void sidesDistanceCallback(const std_msgs::msg::Int32::SharedPtr msg);
    void odomCallback(const std_msgs::msg::Float64::SharedPtr msg);
    void externalOperationModeCallback(const std_msgs::msg::Int32::SharedPtr msg);
    void cmdLinePatrolEnableModeCallback(const std_msgs::msg::Bool::SharedPtr msg);
    void branchInfoCallback(const obstacle_dect_msgs::msg::BranchInfo::SharedPtr msg);

    /** 手动模式航向保持：当角速度命令接近 0 且线速度足够时，用 IMU 当前 yaw 做 PID 修正 angular_z */
    void applyYawHold(double linear_x, double linear_y, double& angular_z);

    /** 设置并发布清洁车信息 */
    void setAndPublishCarCleanInfo(bool car_init_state, bool car_move_turn, int8_t car_move_mode, bool car_move_status);

    /** 执行行驶状态机逻辑（mode 0/1-3/5 的处理） */
    void executeOperationModeLogic(int32_t mode, bool go_back);

    SharedState state_;
    ObstacleInfo obstacle_info_;
    AvoidanceDecisionInfo avoidance_decision_info_;
    RobotControlInfo robot_control_info_;
    ArmCleanInfo arm_clean_info_;
    ImuInfo imu_info_;
    OdomInfo odom_info_;
    SbusVelInfo sbus_vel_info_;

    rclcpp::TimerBase::SharedPtr control_timer_;
    int control_frequency_hz_ = 50;

    OperationModeModule operation_mode_module_;
    DrivingActionModule driving_action_module_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr operation_mode_pub_;
    rclcpp::Publisher<obstacle_dect_msgs::msg::TurnInfo>::SharedPtr turn_info_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr line_patrol_mode_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr current_yaw_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr motor_brake_mode_pub_;
    rclcpp::Publisher<obstacle_dect_msgs::msg::CarCleanInfo>::SharedPtr car_clean_info_pub_;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr turn_in_place_srv_;

    rclcpp::Subscription<obstacle_dect_msgs::msg::RobotControl>::SharedPtr robot_control_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::ArmCleanUpdate>::SharedPtr arm_clean_update_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::ObstacleInfo>::SharedPtr obstacle_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr speed_gear_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sbus_vel_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr y_safe_dist_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_clean_status_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::ArmCleanInfo>::SharedPtr arm_clean_info_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::LocalObstaclesInfo>::SharedPtr local_obstacles_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::AvoidanceDecision>::SharedPtr avoidance_decision_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sides_distance_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr external_operation_mode_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr cmd_line_patrol_enable_mode_sub_;
    rclcpp::Subscription<obstacle_dect_msgs::msg::BranchInfo>::SharedPtr branch_info_sub_;

    // Rtabmap 重置服务客户端
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_map_client_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr rtabmap_odom_client_;

    // IMU 偏航角健康检查
    std::vector<double> current_yaw_vector_;
    
    // 手动模式航向保持 PID 参数与状态
    double yaw_kp_{4.0};
    double yaw_ki_{0.002};
    double yaw_kd_{0.08};
    double yaw_cmd_deadband_{0.005};
    double min_hold_speed_{0.05};
    double max_yaw_rate_{1.0};
    double yaw_i_limit_{0.5};
    double yaw_target_{0.0};
    bool yaw_target_valid_{false};
    double yaw_err_int_{0.0};
    double last_yaw_err_{0.0};
    rclcpp::Time last_pid_time_;
    
    // IMU 数据质量保护
    double last_valid_yaw_{0.0};
    rclcpp::Time yaw_hold_start_time_;
    double max_yaw_jump_{0.5};  // 最大允许的航向跳变（rad），约 28.6 度
    double imu_stable_time_{2.0};  // IMU 稳定等待时间（秒）
    
    int32_t operation_mode_{0};
    // 手动调头状态跟踪
    int32_t last_operation_mode_{0};  // 上一次的 operation_mode
    bool manual_uturn_triggered_{false};  // 手动调头是否已触发
    
    // 初始化对齐状态跟踪
    bool car_need_init_{false};
    /** 车辆初始化状态：true=车辆已完成初始对齐，false=需要初始对齐 */
    bool car_state_init_ = true;
    /** 调头请求标志：true=需要调头，false=正常行驶 */
    bool received_turn_ = false;
    /** 调头计数器：记录已完成的调头次数（用于交替调头方向） */
    int8_t turn_counter_ = 0;
    /** 上一次调头时的巡线模式，用于检测模式变化时重置 turn_counter_，-1 表示从未调头 */
    int32_t last_turn_line_patrol_mode_ = -1;
    /** 巡线模式：0=停止，1-3=不同速度档位的巡线模式，5=调头模式 */
    int32_t line_patrol_mode = 0;
    // 刹车状态跟踪
    bool is_braken_{false};  // 是否已刹车

    // 清洁车信息（原来在 center_alignment_module_ 中）
    obstacle_dect_msgs::msg::CarCleanInfo car_clean_info_;
    // 调头前摆臂是否归位
    bool flag_arm_restore_init_ = false;
    // 分支检测信息
    obstacle_dect_msgs::msg::BranchInfo last_branch_info_;
};

}  // namespace driving_control

#endif  // DRIVING_CONTROL__DRIVING_CONTROL_NODE_HPP
