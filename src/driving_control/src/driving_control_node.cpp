/**
 * @file driving_control_node.cpp
 * @brief 统一驾驶控制节点：唯一 main 入口，仅负责订阅/发布与按 operation_mode 调度三模块，单一 cmd_vel 出口。
 * 具体逻辑在 operation_mode_module / turn_in_place_module / center_alignment_module 中实现。
 */
 #include "driving_control/driving_control_node.hpp"
 #include <tf2/LinearMath/Quaternion.h>
 #include <tf2/LinearMath/Matrix3x3.h>
 #include <cmath>
 #include <limits>
 #include <fstream>
 #include <chrono>
 
namespace driving_control {

/** IMU 四元数转航向角 (yaw, rad) */
static double quaternionToYaw(double x, double y, double z, double w) {
    tf2::Quaternion q(x, y, z, w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    return yaw;
}

DrivingControlNode::DrivingControlNode(const rclcpp::NodeOptions& options)
    : Node("driving_control_node", options) {
    // ---------- 参数声明（可被 yaml 覆盖）----------
    declare_parameter("control_frequency", 50);
    declare_parameter("target_angle", M_PI);
    declare_parameter("angular_speed", 0.5);
    declare_parameter("max_time", 15.0);
    declare_parameter("angle_threshold", 12.0);
    declare_parameter("forward_speed_turn", 0.1);
    declare_parameter("linear_y", 0.1);
    declare_parameter("sides_threshold_turn", 0.03);
    declare_parameter("center_threshold", 0.05);
    declare_parameter("angle_threshold_center", 5.0);
    declare_parameter("sides_distances", 0.3);
    declare_parameter("forward_speed", 0.02);
    declare_parameter("angular_gain", 0.15);
    declare_parameter("front_stop_distance", 0.5);
    declare_parameter("rotation_angle", 35.0);
    declare_parameter("angle_vel_scale", 0.4);
    declare_parameter("rad_k_scale", 0.6);
    declare_parameter("speed_gear_scale", 0.8);
    declare_parameter("min_backward_distance", 0.3);
    declare_parameter("backward_speed", 0.1);
    declare_parameter("lateral_speed", 0.1);
    declare_parameter("lateral_tolerance", 0.025);
    declare_parameter("yaw_kp", 4.0);
    declare_parameter("yaw_ki", 0.002);
    declare_parameter("yaw_kd", 0.08);
    declare_parameter("yaw_cmd_deadband", 0.005);
    declare_parameter("min_hold_speed", 0.05);
    declare_parameter("max_yaw_rate", 1.0);
    declare_parameter("yaw_i_limit", 0.5);
    declare_parameter("max_yaw_jump", 0.5);
    declare_parameter("imu_stable_time", 2.0);
    declare_parameter("local_througth_stop_width", 0.38);
    declare_parameter("local_avoid_wall_dist", 0.22);

    get_parameter("control_frequency", control_frequency_hz_);


    // ---------- 行驶动作模块参数（新增）----------
    DrivingActionParams da_params;
    get_parameter("angle_threshold", da_params.angle_threshold);
    get_parameter("angular_gain", da_params.angular_gain);
    get_parameter("angle_vel_scale", da_params.angle_vel_scale);
    get_parameter("front_stop_distance", da_params.front_stop_distance);
    get_parameter("min_backward_distance", da_params.min_backward_distance);
    get_parameter("backward_speed", da_params.backward_speed);
    get_parameter("sides_distances", da_params.sides_distances);
    get_parameter("lateral_speed", da_params.lateral_speed);
    get_parameter("lateral_tolerance", da_params.lateral_tolerance);
    get_parameter("local_througth_stop_width", da_params.local_througth_stop_width);
    get_parameter("local_avoid_wall_dist", da_params.local_avoid_wall_dist);
    get_parameter("forward_speed", da_params.forward_speed);

    driving_action_module_ = DrivingActionModule(da_params);

    // TODO: 以下参数获取将被废弃，待其他代码迁移完成后删除
    // ---------- 手动模式航向保持 PID 参数 ----------
    get_parameter("yaw_ki", yaw_ki_);
    get_parameter("yaw_kd", yaw_kd_);
    get_parameter("yaw_cmd_deadband", yaw_cmd_deadband_);
    get_parameter("min_hold_speed", min_hold_speed_);
    get_parameter("max_yaw_rate", max_yaw_rate_);
    get_parameter("yaw_i_limit", yaw_i_limit_);
    get_parameter("max_yaw_jump", max_yaw_jump_);
    get_parameter("imu_stable_time", imu_stable_time_);
    
    // 初始化航向保持启动时间
    yaw_hold_start_time_ = now();

    // setupPublishers();
    // setupSubscriptions();
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", qos);  // 唯一速度出口
    operation_mode_pub_ = create_publisher<std_msgs::msg::Int32>("/output/sbus/operation_mode", qos);
    turn_info_pub_ = create_publisher<obstacle_dect_msgs::msg::TurnInfo>("turn_info", qos); // 摆臂使用
    line_patrol_mode_pub_ = create_publisher<std_msgs::msg::Int32>("output/sbus/pub_line_patrol_mode", qos); // 巡线模式
    current_yaw_pub_ = create_publisher<std_msgs::msg::Float64>("/current_yaw", qos);
    motor_brake_mode_pub_ = create_publisher<std_msgs::msg::Bool>("motor_brake_mode", qos);
    car_clean_info_pub_ = create_publisher<obstacle_dect_msgs::msg::CarCleanInfo>("car_clean_info", qos);

    robot_control_sub_ = create_subscription<obstacle_dect_msgs::msg::RobotControl>(
        "/robot/control/robot_control", qos, std::bind(&DrivingControlNode::robotControlCallback, this, std::placeholders::_1));
    arm_clean_update_sub_ = create_subscription<obstacle_dect_msgs::msg::ArmCleanUpdate>(
        "/arm_clean_update", qos, std::bind(&DrivingControlNode::armCleanUpdateCallback, this, std::placeholders::_1));
    // 障碍与转向状态
    obstacle_info_sub_ = create_subscription<obstacle_dect_msgs::msg::ObstacleInfo>(
        "/sidesObsMinDist", qos, std::bind(&DrivingControlNode::obstacleInfoCallback, this, std::placeholders::_1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", qos, std::bind(&DrivingControlNode::imuCallback, this, std::placeholders::_1));
    // 对中/麦轮与里程
    speed_gear_sub_ = create_subscription<std_msgs::msg::Int32>(
        "output/sbus/cmd_speed_gear", qos, std::bind(&DrivingControlNode::speedGearCallback, this, std::placeholders::_1));
    sbus_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "output/sbus/cmd_vel", qos, std::bind(&DrivingControlNode::sbusVelCallback, this, std::placeholders::_1));
    y_safe_dist_sub_ = create_subscription<std_msgs::msg::Float64>(
        "/map/y_safe_dist", qos, std::bind(&DrivingControlNode::ySafeDistCallback, this, std::placeholders::_1));
    arm_clean_status_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/arm_clean_status", qos, std::bind(&DrivingControlNode::armCleanStatusCallback, this, std::placeholders::_1));
    arm_clean_info_sub_ = create_subscription<obstacle_dect_msgs::msg::ArmCleanInfo>(
        "arm_clean_info", qos, std::bind(&DrivingControlNode::armCleanInfoCallback, this, std::placeholders::_1));
    local_obstacles_sub_ = create_subscription<obstacle_dect_msgs::msg::LocalObstaclesInfo>(
        "map/local_obstacles_info", qos, std::bind(&DrivingControlNode::localObstaclesCallback, this, std::placeholders::_1));
    avoidance_decision_sub_ = create_subscription<obstacle_dect_msgs::msg::AvoidanceDecision>(
        "/avoidance/decision", qos, std::bind(&DrivingControlNode::avoidanceDecisionCallback, this, std::placeholders::_1));
    sides_distance_sub_ = create_subscription<std_msgs::msg::Int32>(
        "sides_distance", qos, std::bind(&DrivingControlNode::sidesDistanceCallback, this, std::placeholders::_1));
    external_operation_mode_sub_ = create_subscription<std_msgs::msg::Int32>(
        "/robot/control/operation_mode", qos, std::bind(&DrivingControlNode::externalOperationModeCallback, this, std::placeholders::_1));
    cmd_line_patrol_enable_mode_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/output/sbus/cmd_line_patrol_enable_mode", qos, std::bind(&DrivingControlNode::cmdLinePatrolEnableModeCallback, this, std::placeholders::_1));
    branch_info_sub_ = create_subscription<obstacle_dect_msgs::msg::BranchInfo>(
        "/branch/info", qos, std::bind(&DrivingControlNode::branchInfoCallback, this, std::placeholders::_1));

    odom_sub_ = create_subscription<std_msgs::msg::Float64>(
        "/wheel_absolute_odom", qos, std::bind(&DrivingControlNode::odomCallback, this, std::placeholders::_1));
    // Rtabmap 重置服务客户端
    rtabmap_map_client_ = create_client<std_srvs::srv::Empty>("rtabmap/reset");
    rtabmap_odom_client_ = create_client<std_srvs::srv::Empty>("reset_odom");


    // 定时器：按 control_frequency 执行调度循环（算 mode → 按 mode 调模块 → 发 cmd_vel）
    control_timer_ = create_wall_timer(
        std::chrono::milliseconds(1000 / control_frequency_hz_),
        std::bind(&DrivingControlNode::controlTimerCallback, this));

    //RCLCPP_INFO(get_logger(), "DrivingControlNode started (dispatch only, single cmd_vel).");
}

DrivingControlNode::~DrivingControlNode() {
    geometry_msgs::msg::Twist cmd;
    cmd_vel_pub_->publish(cmd);  // 析构时发零速，避免电机继续动
}


/** 任务与清洁区域、自动/手动、pause 等，写入 SharedState 供 operation_mode 模块使用 */
void DrivingControlNode::robotControlCallback(const obstacle_dect_msgs::msg::RobotControl::SharedPtr msg) {
    //RCLCPP_INFO(get_logger(), "[robotControlCallback] Received: debug=%s, auto_mode=%s, pause=%s, re_measurement=%s",
                // msg->debug ? "true" : "false",
                // msg->auto_mode ? "true" : "false", 
                // msg->pause ? "true" : "false",
                // msg->re_measurement ? "true" : "false");
    
    for (size_t i = 0; i < std::min(msg->clean_area.data.size(), size_t(4)); i++) {
        robot_control_info_.clean_area[i] = msg->clean_area.data[i];
    }
    
    robot_control_info_.robot_control_init = true;
    robot_control_info_.auto_mode = msg->auto_mode;
    robot_control_info_.debug = msg->debug;
    robot_control_info_.re_measurement = msg->re_measurement;
    robot_control_info_.pause = msg->pause;
    robot_control_info_.go_back = msg->go_back;
    if(msg->forward_speed < 0.1)
    {
        robot_control_info_.forward_speed = msg->forward_speed;
        driving_action_module_.UpdateForwardSpeed(robot_control_info_.forward_speed);
    }
    
    // 计算清洁区域是否为空
    robot_control_info_.clean_area_empty = true;
    for (size_t i = 0; i < 4; i++) {
        if (robot_control_info_.clean_area[i] != 9) {
            robot_control_info_.clean_area_empty = false;
            break;
        }
    }

    
    
    // 当收到新的 re_measurement 指令时，重置初始化对齐状态
    if (msg->re_measurement) {
        
        car_state_init_ = false;
        RCLCPP_INFO(get_logger(), "[robotControlCallback] Re-measurement requested, resetting init alignment state");

        setAndPublishCarCleanInfo(car_state_init_, false, operation_mode_, false);
        odom_info_.start_distance = odom_info_.current_distance;
        car_need_init_ = true;
        turn_counter_ = 0;
        received_turn_ = false;
        last_turn_line_patrol_mode_ = -1;
    }
    
    //RCLCPP_INFO(get_logger(), "[robotControlCallback] State updated: clean_area_empty=%s, car_state_init=%s",
                // state_.clean_area_empty ? "true" : "false",
                // car_state_init_ ? "true" : "false");
}

/** 管道类型、臂初始化完成标志 */
void DrivingControlNode::armCleanUpdateCallback(const obstacle_dect_msgs::msg::ArmCleanUpdate::SharedPtr msg) {
    if (robot_control_info_.debug) return;
    arm_clean_info_.pipeline_type = msg->pipe_type;
    arm_clean_info_.arm_init_finish = msg->arm_init_finish;
}

/** 左右前障碍距离与角度，供对中与转向模块使用 */
void DrivingControlNode::obstacleInfoCallback(const obstacle_dect_msgs::msg::ObstacleInfo::SharedPtr msg) {
    obstacle_info_.left_obs_min_dist = msg->left_obs_min_dist;
    obstacle_info_.right_obs_min_dist = msg->right_obs_min_dist;
    obstacle_info_.front_obs_min_dist = msg->front_obs_min_dist;
    obstacle_info_.front_stop_min_dist = msg->front_stop_min_dist;
    obstacle_info_.left_angle_k = msg->left_angle_k;
    obstacle_info_.right_angle_k = msg->right_angle_k;
    
}

/** 当前航向角写入 state_，并发布 /current_yaw（度），同时检查 IMU 健康状态 */
void DrivingControlNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    imu_info_.current_yaw = quaternionToYaw(
        msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
    imu_info_.current_pose_received = true;
    
    // 发布当前偏航角（度）
    std_msgs::msg::Float64 yaw_msg;
    double yaw_deg = imu_info_.current_yaw * 180.0 / M_PI;
    yaw_msg.data = (yaw_deg >= 0) ? yaw_deg : (yaw_deg + 360.0);
    current_yaw_pub_->publish(yaw_msg);
    
    // IMU 偏航角健康检查：收集 5 个样本，检查变化范围
    if (current_yaw_vector_.size() < 5) {
        current_yaw_vector_.push_back(imu_info_.current_yaw);
    } else {
        double min_yaw = std::numeric_limits<double>::infinity();
        double max_yaw = -std::numeric_limits<double>::infinity();
        for (double yaw : current_yaw_vector_) {
            if (std::isfinite(yaw)) {
                min_yaw = std::min(min_yaw, yaw);
                max_yaw = std::max(max_yaw, yaw);
            }
        }
        // 如果最大最小差值小于 0.01 rad（约 0.57°），则认为偏航角异常（IMU 可能卡住）
        imu_info_.yaw_health = ((max_yaw - min_yaw) >= 0.01);
        current_yaw_vector_.clear();
        
        RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 1000,
            "IMU health check: yaw_health=%s, range=%.4f rad", 
            state_.yaw_health ? "OK" : "FAIL", max_yaw - min_yaw);
    }
}

/** 档位，对中模块用于前向速度缩放 */
void DrivingControlNode::speedGearCallback(const std_msgs::msg::Int32::SharedPtr msg) {
    robot_control_info_.speed_gear = msg->data;
}

/** 手动 sbus 速度，供 mode==0 时仲裁后发布为 cmd_vel */
/** 手动 sbus 速度，mode==0 时直接处理并发布 cmd_vel */
void DrivingControlNode::sbusVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    

    // 只在 mode==0 且非自动模式时处理手动速度
    if (operation_mode_ > 0) return;
    if (!robot_control_info_.debug && robot_control_info_.auto_mode) return;
    
    // todo: 还需要增加一个条件 /output/sbus/cmd_line_patrol_enable_mode 的结果 必须是false时，才能走这里的逻辑
    if (robot_control_info_.cmd_line_patrol_enable_mode) return;
    
    
    

    if (is_braken_) {
        // 解开刹车
        motor_brake_mode_pub_->publish(driving_action_module_.Brake(false));

        is_braken_ = false;
    }

    
    // 根据档位缩放速度（与旧版本一致：先取反 y 和 z，再缩放）
    double linear_x = 0.0, linear_y = 0.0, angular_z = 0.0;
    switch (robot_control_info_.speed_gear) {
        case 1: 
            linear_x = msg->linear.x * 0.2;
            linear_y = -msg->linear.y * 0.2;
            angular_z = -msg->angular.z * 0.3;
            break;
        case 2: 
            linear_x = msg->linear.x * 0.4;
            linear_y = -msg->linear.y * 0.4;
            angular_z = -msg->angular.z * 0.6;
            break;
        case 3: 
            linear_x = msg->linear.x * 0.8;
            linear_y = -msg->linear.y * 0.8;
            angular_z = -msg->angular.z * 1.0;
            break;
        default: 
            linear_x = msg->linear.x * 0.2;
            linear_y = -msg->linear.y * 0.2;
            angular_z = -msg->angular.z * 0.3;
            break;
    }
    
    // 应用航向保持（对应旧版本的 apply_yaw_pid）
    applyYawHold(linear_x, linear_y, angular_z);
    
    // 发布 cmd_vel（y 和 z 已经在上面取反过了，这里直接使用）
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = linear_x;
    cmd.linear.y = linear_y;
    cmd.angular.z = angular_z;
    cmd_vel_pub_->publish(cmd);
}

/** 对中用的 y 向安全距离 */
void DrivingControlNode::ySafeDistCallback(const std_msgs::msg::Float64::SharedPtr msg) {
    obstacle_info_.y_safe_dist = msg->data;
}

/** 臂清洁是否完成（预留） */
void DrivingControlNode::armCleanStatusCallback(const std_msgs::msg::Bool::SharedPtr msg) {
    arm_clean_info_.arm_clean_status = msg->data;
}

/** 臂清洁区域与状态（预留，麦轮对中逻辑未并入时可用） */
void DrivingControlNode::armCleanInfoCallback(const obstacle_dect_msgs::msg::ArmCleanInfo::SharedPtr msg) {
    arm_clean_info_.arm_clean_area = msg->arm_clean_area;
    arm_clean_info_.arm_running_state = msg->arm_running_state;
    arm_clean_info_.clean_single_area = msg->clean_single_area;
    arm_clean_info_.is_arm_facing_forward = msg->is_arm_facing_forward;
    arm_clean_info_.rotation_counts = msg->rotation_counts;
    arm_clean_info_.arm_restore_init = msg->arm_restore_init;

    if (msg->arm_restore_init) {
        flag_arm_restore_init_ = true;
    }
}

/** 局部障碍宽度等（预留） */
void DrivingControlNode::localObstaclesCallback(const obstacle_dect_msgs::msg::LocalObstaclesInfo::SharedPtr msg) {
    obstacle_info_.local_obstacle_x = msg->min_distance_pt.x;
    obstacle_info_.local_obstacle_y = msg->min_distance_pt.y;
    obstacle_info_.obstacle_width = msg->obstacle_width;
    obstacle_info_.local_througth_width = msg->local_througth_width;
    obstacle_info_.local_avoiding = msg->local_avoiding;
}

/** 
* 避障决策回调（来自统一避障节点 map_obstacle_unified）
* 
* 功能：接收避障决策消息，更新避障决策信息结构体
* 
* 说明：
* - 统一避障节点始终运行并输出决策，不依赖 operation_mode
* - driving_control 根据自己的模式（auto_mode）决定是否采纳避障决策
* - 保留 LocalObstaclesInfo 订阅以保持向后兼容
*/
void DrivingControlNode::avoidanceDecisionCallback(const obstacle_dect_msgs::msg::AvoidanceDecision::SharedPtr msg) {
    avoidance_decision_info_.obstacle_detected = msg->obstacle_detected;
    avoidance_decision_info_.avoidance_active = msg->avoidance_active;
    avoidance_decision_info_.stop_required = msg->stop_required;
    avoidance_decision_info_.uturn_required = msg->uturn_required;
    avoidance_decision_info_.obstacle_side = msg->obstacle_side;
    avoidance_decision_info_.recommended_direction = msg->recommended_direction;
    avoidance_decision_info_.obstacle_x = msg->obstacle_x;
    avoidance_decision_info_.obstacle_y = msg->obstacle_y;
    avoidance_decision_info_.obstacle_width = msg->obstacle_width;
    avoidance_decision_info_.left_passable_width = msg->left_passable_width;
    avoidance_decision_info_.right_passable_width = msg->right_passable_width;
    avoidance_decision_info_.left_passable = msg->left_passable;
    avoidance_decision_info_.right_passable = msg->right_passable;
    avoidance_decision_info_.obstacle_distance = msg->obstacle_distance;
    avoidance_decision_info_.decision_received = true;
    
    // 详细日志：记录所有避障决策信息
    RCLCPP_INFO(get_logger(),
        "[DrivingControl][Callback] 接收避障决策: detected=%s, active=%s, stop=%s, uturn=%s",
        msg->obstacle_detected ? "true" : "false",
        msg->avoidance_active ? "true" : "false",
        msg->stop_required ? "true" : "false",
        msg->uturn_required ? "true" : "false");
    
    RCLCPP_INFO(get_logger(),
        "[DrivingControl][Callback] 障碍物信息: side=%d(0=UNKNOWN,1=LEFT,2=RIGHT,3=MIXED,4=MIDDLE), direction=%d(0=NONE,1=LEFT,2=RIGHT,3=UTURN)",
        msg->obstacle_side, msg->recommended_direction);
    
    RCLCPP_INFO(get_logger(),
        "[DrivingControl][Callback] 障碍物位置: x=%.3f, y=%.3f, width=%.3f, distance=%.3f",
        msg->obstacle_x, msg->obstacle_y, msg->obstacle_width, msg->obstacle_distance);
    
    RCLCPP_INFO(get_logger(),
        "[DrivingControl][Callback] 通行能力: left_pass=%s(%.3fm), right_pass=%s(%.3fm)",
        msg->left_passable ? "true" : "false", msg->left_passable_width,
        msg->right_passable ? "true" : "false", msg->right_passable_width);
}

/** 两侧距离（预留） */
void DrivingControlNode::sidesDistanceCallback(const std_msgs::msg::Int32::SharedPtr msg) {
    obstacle_info_.sides_distances = msg->data / 100.0f;
}

/** 麦克纳姆轮里程计回调（来自 /wheel_absolute_odom） */
void DrivingControlNode::odomCallback(const std_msgs::msg::Float64::SharedPtr msg) {
    // 首次接收里程计数据时初始化 start_distance
    // static bool first_odom_received = false;
    // if (!first_odom_received) {
    //     odom_info_.start_distance = msg->data;
    //     first_odom_received = true;
        
    // }
    
    // re_measurement 时重置 start_distance
    // if (robot_control_info_.re_measurement) {
    //     RCLCPP_INFO(get_logger(), "first robot_control_info_.re_measurement: %s", robot_control_info_.re_measurement?"true":"false");
    //     odom_info_.start_distance = odom_info_.current_distance;
    // }

    odom_info_.current_distance = msg->data;
}

/** 外部 operation_mode（来自 robot_control，debug 模式下使用） */
void DrivingControlNode::externalOperationModeCallback(const std_msgs::msg::Int32::SharedPtr msg) {
    if(robot_control_info_.auto_mode) return;
    robot_control_info_.external_operation_mode = msg->data;
    robot_control_info_.external_operation_mode_received = true; 
}

/** 巡线使能模式（来自 /output/sbus/cmd_line_patrol_enable_mode） */
void DrivingControlNode::cmdLinePatrolEnableModeCallback(const std_msgs::msg::Bool::SharedPtr msg) {
    robot_control_info_.cmd_line_patrol_enable_mode = msg->data;
}

/** 分支检测信息（来自 /branch/info） */
void DrivingControlNode::branchInfoCallback(const obstacle_dect_msgs::msg::BranchInfo::SharedPtr msg) {
    last_branch_info_ = *msg;
}

static double normalizeAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

void DrivingControlNode::applyYawHold(double linear_x, double linear_y, double& angular_z) {
    // 保护 1：检查 IMU 数据是否接收
    if (!imu_info_.current_pose_received) {
        yaw_target_valid_ = false;
        yaw_err_int_ = 0.0;
        last_yaw_err_ = 0.0;
        yaw_hold_start_time_ = now();
        return;
    }
    
    // 保护 2：检查 current_yaw 是否有效（不是 NaN 或 Inf）
    if (!std::isfinite(imu_info_.current_yaw)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, 
            "Invalid current_yaw detected: %.3f, skipping yaw hold", imu_info_.current_yaw);
        yaw_target_valid_ = false;
        yaw_err_int_ = 0.0;
        last_yaw_err_ = 0.0;
        return;
    }
    
    // 保护 3：启动后等待 IMU 稳定
    if ((now() - yaw_hold_start_time_).seconds() < imu_stable_time_) {
        yaw_target_valid_ = false;
        yaw_err_int_ = 0.0;
        last_yaw_err_ = 0.0;
        last_valid_yaw_ = imu_info_.current_yaw;
        return;
    }
    
    double v = std::hypot(linear_x, linear_y);
    if (std::fabs(angular_z) < yaw_cmd_deadband_ && v > min_hold_speed_) {
        if (!yaw_target_valid_) {
            // 首次激活航向保持
            yaw_target_ = imu_info_.current_yaw;
            yaw_err_int_ = 0.0;
            last_yaw_err_ = 0.0;
            last_pid_time_ = now();
            yaw_target_valid_ = true;
            last_valid_yaw_ = imu_info_.current_yaw;
            //RCLCPP_INFO(get_logger(), "Yaw hold activated: target=%.3f deg", yaw_target_ * 180.0 / M_PI);
        }
        
        // 保护 4：检查航向跳变（可能是 IMU 数据异常）
        double yaw_change = std::fabs(normalizeAngle(imu_info_.current_yaw - last_valid_yaw_));
        if (yaw_change > max_yaw_jump_) {
            RCLCPP_WARN(get_logger(), 
                "Yaw jump detected: %.3f deg (%.3f -> %.3f), resetting yaw hold", 
                yaw_change * 180.0 / M_PI,
                last_valid_yaw_ * 180.0 / M_PI,
                imu_info_.current_yaw * 180.0 / M_PI);
            yaw_target_valid_ = false;
            yaw_err_int_ = 0.0;
            last_yaw_err_ = 0.0;
            return;
        }
        last_valid_yaw_ = imu_info_.current_yaw;
        
        auto now_time = now();
        double dt = (now_time - last_pid_time_).seconds();
        if (dt <= 0.0) dt = 1.0 / static_cast<double>(control_frequency_hz_);
        last_pid_time_ = now_time;

        double err = normalizeAngle(yaw_target_ - imu_info_.current_yaw);
        
        // 保护 5：限制最大误差（防止异常大的误差导致剧烈转向）
        const double max_err = M_PI / 6.0;  // 30 度
        if (std::fabs(err) > max_err) {
            RCLCPP_WARN(get_logger(), 
                "Large yaw error detected: %.3f deg, clamping to %.3f deg", 
                err * 180.0 / M_PI, max_err * 180.0 / M_PI);
            err = (err > 0) ? max_err : -max_err;
        }
        
        yaw_err_int_ += err * dt;
        if (yaw_err_int_ > yaw_i_limit_) yaw_err_int_ = yaw_i_limit_;
        if (yaw_err_int_ < -yaw_i_limit_) yaw_err_int_ = -yaw_i_limit_;

        double d_err = (err - last_yaw_err_) / dt;
        last_yaw_err_ = err;
        double u = yaw_kp_ * err + yaw_ki_ * yaw_err_int_ + yaw_kd_ * d_err;
        if (u > max_yaw_rate_) u = max_yaw_rate_;
        if (u < -max_yaw_rate_) u = -max_yaw_rate_;
        angular_z = u;
        
        // 调试日志（可选，用于诊断）
        RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 500,
            "Yaw hold: target=%.2f, current=%.2f, err=%.2f, u=%.2f", 
            yaw_target_ * 180.0 / M_PI, imu_info_.current_yaw * 180.0 / M_PI,
            err * 180.0 / M_PI, u);
    } else {
        yaw_target_valid_ = false;
        yaw_err_int_ = 0.0;
        last_yaw_err_ = 0.0;
    }
}

void DrivingControlNode::setAndPublishCarCleanInfo(bool car_init_state, bool car_move_turn, int8_t car_move_mode, bool car_move_status) {
    // 直接设置清洁车信息
    car_clean_info_.car_init_state = car_init_state;
    car_clean_info_.car_move_turn = car_move_turn;
    car_clean_info_.car_move_mode = car_move_mode;
    car_clean_info_.car_move_status = car_move_status;
    
    // 发布清洁车信息
    car_clean_info_pub_->publish(car_clean_info_);
    
    //RCLCPP_INFO(get_logger(), "Published CarCleanInfo: init=%s, turn=%s, mode=%d, status=%s",
                // car_init_state ? "true" : "false",
                // car_move_turn ? "true" : "false", 
                // car_move_mode,
                // car_move_status ? "true" : "false");
}

/** 执行行驶状态机逻辑（mode 1-3 的处理） */
void DrivingControlNode::executeOperationModeLogic(int32_t mode, bool go_back) {
    geometry_msgs::msg::Twist zero_cmd;  // 零速度命令
    
    // opeation_mode = 0时：
    if (mode == 0) {
        
        received_turn_ = false;
        car_need_init_ = false;
        // if is_braken = false:
        if (!is_braken_) {
            // 执行刹车
            motor_brake_mode_pub_->publish(driving_action_module_.Brake(true));
            is_braken_ = true;
        }
        
    }
    // 1 <= operation_mode <= 3:
    else if (mode >= 1 && mode <= 3) {
        bool car_move_status = false;
        
        // if arm_clean_info_.arm_running_state = true: # 摆臂已经移动到位置
        if (arm_clean_info_.arm_running_state) {
            // if is_braken = true:
            if (is_braken_) {
                // 解开刹车
                
                motor_brake_mode_pub_->publish(driving_action_module_.Brake(false));

                is_braken_ = false;
            }
            
            // result = 执行巡线逻辑（传入避障决策信息）
            DrivingResult result = driving_action_module_.Driving(
                obstacle_info_,
                arm_clean_info_,
                robot_control_info_.pause,
                robot_control_info_.auto_mode,
                mode,
                go_back);
            car_move_status = result.car_move_status;
            
            // if result.received_turn = true:
            if (result.reciver_turn) {
                // received_turn_ = true  // 触发调头
                received_turn_ = true;
            }
            
            // pub result.cmd
            cmd_vel_pub_->publish(result.cmd);
        }
        // else:
        else {
            // if is_braken = false:
            if (!is_braken_) {
                // pub zero_cmd
                cmd_vel_pub_->publish(zero_cmd);
                // 执行刹车
                
                motor_brake_mode_pub_->publish(driving_action_module_.Brake(true));
                is_braken_ = true;
            }
        }
        
        
        setAndPublishCarCleanInfo(false, received_turn_, mode, car_move_status);
    }
}


/**
* 新的驾驶控制定时器回调（使用新的Turn方法）
* 
* 功能：统一的驾驶控制逻辑，使用 DrivingActionModule::Turn 方法处理调头
* 调用频率：由 control_frequency_hz_ 决定（默认 50Hz）
*/
void DrivingControlNode::controlTimerCallback() {
    // 执行 operation_mode_module_.update() 方法，获取最新的operation_mode 值
    OperationModeResult mode_result = operation_mode_module_.update(
        robot_control_info_,
        operation_mode_,
        arm_clean_info_,
        received_turn_,
        turn_counter_,
        odom_info_,
        obstacle_info_
    );
    operation_mode_ = mode_result.operation_mode;
    line_patrol_mode = mode_result.line_patrol_mode;

    std_msgs::msg::Int32 mode_msg;
    mode_msg.data = operation_mode_;
    operation_mode_pub_->publish(mode_msg);
    
    int32_t mode = operation_mode_;
    geometry_msgs::msg::Twist zero_cmd;  // 零速度命令
    
    // 初始化 turn_result（用于所有模式）
    TurnResult turn_result;
    turn_result.result = false;
    turn_result.start_yaw = driving_action_module_.GetStartYaw();  // 使用保存的值
    turn_result.status = 0;

    // mode == 0

    // if (mode == 0) {
    //     received_turn_ = false;
    //     car_need_init_ = false;
    //     turn_counter_ = 0;

    // }
    if(!robot_control_info_.auto_mode && mode==0)
    {
        received_turn_ = false;
        car_need_init_ = false;
    }

    // ==================== 调头模式 (mode == 5) ====================
    if (mode == 5) {
        // 手动模式下的防抖逻辑：如果已经在调头中，不重复触发
        if (!robot_control_info_.auto_mode) {
            // 如果 received_turn_ 已经为 true，说明正在调头中，跳过重复触发
            if (!received_turn_) {
                flag_arm_restore_init_ = true;
                received_turn_ = true;
                RCLCPP_INFO(get_logger(), "[Turn] 手动模式触发调头, turn_counter_=%d", turn_counter_);
            } else {
                RCLCPP_DEBUG(get_logger(), "[Turn] 手动模式调头进行中，忽略重复触发");
            }
        }


        // RCLCPP_INFO(get_logger(), "[robotControlCallback] Received: debug=%s, auto_mode=%s, pause=%s, re_measurement=%s",
        //     msg->debug ? "true" : "false",
        //     msg->auto_mode ? "true" : "false", 
        //     msg->pause ? "true" : "false",
        //     msg->re_measurement ? "true" : "false");
        // 使用新的Turn方法执行调头
        turn_result = driving_action_module_.Turn(
            obstacle_info_,
            imu_info_,
            arm_clean_info_,
            line_patrol_mode,  // 传入调头前的巡线模式
            robot_control_info_.auto_mode,
            turn_counter_
        );

        if (flag_arm_restore_init_) { // 表示车辆已经初始收到了摆臂归位的通知
            // 解开刹车
            if(is_braken_){
                motor_brake_mode_pub_->publish(driving_action_module_.Brake(false));
                is_braken_ = false;
            }



            // 发布速度命令
            cmd_vel_pub_->publish(turn_result.cmd);
        }

        // 处理调头完成
        if (turn_result.result && turn_result.status == 5) {
                // 模式变化时重置计数器（-1 表示首次，直接递增），否则递增
                if (!robot_control_info_.auto_mode && last_turn_line_patrol_mode_ != -1 && line_patrol_mode != last_turn_line_patrol_mode_) {
                    turn_counter_ = 0;
                } else {
                    turn_counter_++;
                } 
                last_turn_line_patrol_mode_ = line_patrol_mode;
                RCLCPP_INFO(get_logger(), "[Turn] 调头成功, turn_counter_=%d, line_patrol_mode=%d", turn_counter_, line_patrol_mode);

            received_turn_ = false;
            
            // 重置 Rtabmap
            auto request = std::make_shared<std_srvs::srv::Empty::Request>();
            if (rtabmap_map_client_->service_is_ready()) {
                rtabmap_map_client_->async_send_request(request);
            }
            if (rtabmap_odom_client_->service_is_ready()) {
                rtabmap_odom_client_->async_send_request(request);
            }
        }
        // // 处理调头失败（超时或卡住）
        // else if (!turn_result.result && (turn_result.status == 2 || turn_result.status == 3)) {
        //     received_turn_ = false;
                        
        //     RCLCPP_WARN(get_logger(), "Turn failed with status: %d (2=timeout, 3=stuck)", turn_result.status);
            
        // }

        setAndPublishCarCleanInfo(false, true, mode, false);

        // 在 mode == 5 时，发布完整的调头信息后直接返回
        // turn_info 会在函数末尾统一发布
    }
    else {
        // 更新上一次的 operation_mode
        last_operation_mode_ = operation_mode_;

        // ==================== Debug 模式 ====================
        if (robot_control_info_.debug) {
            if (robot_control_info_.cmd_line_patrol_enable_mode) {
                executeOperationModeLogic(mode, robot_control_info_.go_back);
            }
        }
        
        // ==================== 正常模式 ====================
        else {
            // 手动模式
            if (!robot_control_info_.auto_mode) {
                // 由 sbusVelCallback 处理
                received_turn_ = false;
                car_need_init_ = false;

            }
            // 自动模式
            else {
                RCLCPP_INFO(get_logger(), "[Init] , car_need_init_: %s", car_need_init_ ? "true": "false");

                // 机械臂未初始化
                if (!arm_clean_info_.arm_init_finish && !robot_control_info_.go_back && !robot_control_info_.pause) {
                    if (!car_need_init_) {
                        if (!is_braken_) {
                            motor_brake_mode_pub_->publish(driving_action_module_.Brake(true));
                            is_braken_ = true;
                        }
                    }
                    else {
                        // 解开刹车
                        motor_brake_mode_pub_->publish(driving_action_module_.Brake(false));
                        is_braken_ = false;
                        
                        // 初始化对齐
                        DrivingInitResult init = driving_action_module_.DrivingInit(obstacle_info_);
                        if (!init.result) {
                            if (!car_state_init_) {
                                setAndPublishCarCleanInfo(car_state_init_, false, mode, false);
                                cmd_vel_pub_->publish(init.cmd);
                            }
                        } else {
                            cmd_vel_pub_->publish(zero_cmd);
                            car_state_init_ = true;
                            setAndPublishCarCleanInfo(car_state_init_, false, mode, false);

                            if (arm_clean_info_.arm_init_finish) {
                                car_need_init_ = false;
                                car_state_init_ = false;
                                setAndPublishCarCleanInfo(car_state_init_, false, mode, false);
                            }
                        }
                    }
                }
                // 机械臂已初始化
                else {
                    executeOperationModeLogic(mode, robot_control_info_.go_back);
                }
            }
        }
    }

    // ==================== 实时发布调头信息（所有模式） ====================
    obstacle_dect_msgs::msg::TurnInfo turn_info;
    turn_info.start_yaw = turn_result.start_yaw;
    turn_info.is_turning = turn_result.status == 4 ? true : false;
    turn_info.turn_counter = turn_counter_;
    turn_info.line_patrol_mode = line_patrol_mode;
    turn_info.received_turn = received_turn_;
    turn_info_pub_->publish(turn_info);
}

}  // namespace driving_control

// ---------- 唯一 main：创建并 spin 统一驾驶控制节点 ----------
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<driving_control::DrivingControlNode>());
    rclcpp::shutdown();
    return 0;
}
 