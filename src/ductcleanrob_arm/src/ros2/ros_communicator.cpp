#include "ros2/ros_communicator.hpp"

namespace ros2_comm {

    RosCommunicator::RosCommunicator(rclcpp::Node* node, 
                                     std::shared_ptr<core::SystemContext> sys_ctx,
                                     std::shared_ptr<core::ArmStateManager> arm_ctx)
        : node_(node), sys_ctx_(sys_ctx), arm_ctx_(arm_ctx) 
    {
        // 区分 QoS：传感器用最新，指令用可靠
        auto sensor_qos = rclcpp::SensorDataQoS();
        auto reliable_qos = rclcpp::QoS(10); 

        // 1. SBUS / 遥控指令订阅
        auto_mode_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/sbus/arm_mode", reliable_qos, std::bind(&RosCommunicator::autoModeCallback, this, std::placeholders::_1));
        hollow_motor_left_cmd_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/sbus/hollow_motor_left", reliable_qos, std::bind(&RosCommunicator::hollow_motor_left_cmd_callback, this, std::placeholders::_1));
        hollow_motor_right_cmd_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/sbus/hollow_motor_right", reliable_qos, std::bind(&RosCommunicator::hollow_motor_right_cmd_callback, this, std::placeholders::_1));
        arm_yaw_cmd_sub_ = node_->create_subscription<std_msgs::msg::Float32>(
            "/sbus/gimbal_yaw", reliable_qos, std::bind(&RosCommunicator::arm_yaw_cmd_callback, this, std::placeholders::_1));
        arm_pitch_cmd_sub_ = node_->create_subscription<std_msgs::msg::Float32>(
            "/sbus/gimbal_pitch", reliable_qos, std::bind(&RosCommunicator::arm_pitch_cmd_callback, this, std::placeholders::_1));

        // 2. 环境感知订阅
        rader_ranging_sub_ = node_->create_subscription<obstacle_dect_msgs::msg::ObstacleInfo>(
            "/sidesObsMinDist", sensor_qos, std::bind(&RosCommunicator::rader_ranging_callback, this, std::placeholders::_1));
        local_obstacle_avoidance_sub_ = node_->create_subscription<obstacle_dect_msgs::msg::LocalObstaclesInfo>(
            "/map/local_obstacles_info", sensor_qos, std::bind(&RosCommunicator::local_obstacle_avoidance_callback, this, std::placeholders::_1));

        // 3. 底盘与任务指令订阅
        car_operation_mode_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
            "/output/sbus/operation_mode", reliable_qos, std::bind(&RosCommunicator::car_operation_mode_callback, this, std::placeholders::_1));
        arm_speed_gear_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
            "/output/sbus/cmd_speed_gear", reliable_qos, std::bind(&RosCommunicator::arm_speed_gear_callback, this, std::placeholders::_1));
        rotation_counts_cmd_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/output/sbus/cmd_rotation_counts", reliable_qos, std::bind(&RosCommunicator::rotation_counts_cmd_callback, this, std::placeholders::_1));
        cmd_roller_brush_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/output/sbus/cmd_fan", reliable_qos, std::bind(&RosCommunicator::cmd_roller_brush_callback, this, std::placeholders::_1));
        // 已经废弃无用的巡线模式指令，相关逻辑也已剔除
        // cmd_line_patrol_mode_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
        //     "/output/sbus/cmd_line_patrol_mode", reliable_qos, std::bind(&RosCommunicator::line_patrol_mode_cmd_callback, this, std::placeholders::_1));
        turn_info_sub_ = node_->create_subscription<obstacle_dect_msgs::msg::TurnInfo>(
            "/turn_info", reliable_qos, std::bind(&RosCommunicator::turn_info_callback, this, std::placeholders::_1));
        car_clean_info_sub_ = node_->create_subscription<obstacle_dect_msgs::msg::CarCleanInfo>(
            "/car_clean_info", reliable_qos, std::bind(&RosCommunicator::car_clean_info_callback, this, std::placeholders::_1));

        // 4. 姿态与里程计订阅
        imu_data_current_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
            "/current_yaw", sensor_qos, std::bind(&RosCommunicator::imu_data_current_callback, this, std::placeholders::_1));
        imu_rpy_radian_sub_ = node_->create_subscription<geometry_msgs::msg::Vector3>(
            "/imu/rpy_angles", sensor_qos, std::bind(&RosCommunicator::imu_rpy_data_current_callback, this, std::placeholders::_1));
        rtab_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
            "/mecanum_odometry", sensor_qos, std::bind(&RosCommunicator::rtabmap_odom_callback, this, std::placeholders::_1));

        // 5. UI 面板订阅
        robot_control_ui_sub_ = node_->create_subscription<obstacle_dect_msgs::msg::RobotControl>(
            "/robot/control/robot_control", reliable_qos, std::bind(&RosCommunicator::robot_control_ui_callback, this, std::placeholders::_1));

        // 6. 发布者初始化
        joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("arm_joint_states", reliable_qos);
        arm_pose_pub_ = node_->create_publisher<geometry_msgs::msg::Pose>("arm_end_pose", reliable_qos);
        arm_clean_info_pub_ = node_->create_publisher<obstacle_dect_msgs::msg::ArmCleanInfo>("arm_clean_info", reliable_qos);
        arm_clean_update_pub_ = node_->create_publisher<obstacle_dect_msgs::msg::ArmCleanUpdate>("arm_clean_update", reliable_qos);
        size_width_pub_ = node_->create_publisher<std_msgs::msg::Float32>("pipeline_size_width", reliable_qos);
        size_height_pub_ = node_->create_publisher<std_msgs::msg::Float32>("pipeline_size_height", reliable_qos);
        roller_brush_pub_ = node_->create_publisher<std_msgs::msg::Int8>("roller_brush_motor_control", reliable_qos);
    }

    // =========================================================================
    // 回调函数实现区：包含【首包拦截】与【边沿计算】逻辑
    // =========================================================================

    void RosCommunicator::autoModeCallback(const std_msgs::msg::Bool::ConstSharedPtr msg) {
        auto cmd = sys_ctx_->getCommand();
        if(cmd.ui_debug) cmd.is_auto_mode = msg->data;
        else cmd.is_auto_mode = cmd.ui_auto_mode;
        sys_ctx_->updateCommand(cmd);
    }

    void RosCommunicator::hollow_motor_left_cmd_callback(const std_msgs::msg::Bool::ConstSharedPtr msg) {
        auto cmd = sys_ctx_->getCommand();
        // 🌟 核心防误触：首包拦截
        if (!has_received_hollow_left_) {
            is_hollow_motor_left_cmd_last_ = msg->data;
            has_received_hollow_left_ = true;
            return; // 首次获取只做同步，不产生边沿
        }

        // 正常的边沿逻辑（如果有的话可以在这里做，或者抛给状态机处理）
        cmd.is_hollow_motor_left_cmd = msg->data;
        is_hollow_motor_left_cmd_last_ = msg->data;
        sys_ctx_->updateCommand(cmd);
    }

    void RosCommunicator::hollow_motor_right_cmd_callback(const std_msgs::msg::Bool::ConstSharedPtr msg) {
        auto cmd = sys_ctx_->getCommand();
        // 🌟 核心防误触：首包拦截
        if (!has_received_hollow_right_) {
            is_hollow_motor_right_cmd_last_ = msg->data;
            has_received_hollow_right_ = true;
            return; 
        }

        cmd.is_hollow_motor_right_cmd = msg->data;
        is_hollow_motor_right_cmd_last_ = msg->data;
        sys_ctx_->updateCommand(cmd);
    }

    void RosCommunicator::arm_yaw_cmd_callback(const std_msgs::msg::Float32::ConstSharedPtr msg) {
        auto cmd = sys_ctx_->getCommand();
        cmd.arm_yaw_cmd_kp = -msg->data; 
        sys_ctx_->updateCommand(cmd);
    }

    void RosCommunicator::arm_pitch_cmd_callback(const std_msgs::msg::Float32::ConstSharedPtr msg) {
        auto cmd = sys_ctx_->getCommand();
        cmd.arm_pitch_cmd_kp = msg->data;
        sys_ctx_->updateCommand(cmd);
    }

    void RosCommunicator::rader_ranging_callback(const obstacle_dect_msgs::msg::ObstacleInfo::ConstSharedPtr msg) {
        auto p = sys_ctx_->getPerception();
        p.rader_dis_left = msg->left_obs_min_dist;
        p.rader_dis_right = msg->right_obs_min_dist;
        p.rader_angle_left = msg->left_angle_k;
        p.rader_angle_right = msg->right_angle_k;
        p.rader_dis_left_zero = msg->left_arm_min_dist;
        p.rader_dis_right_zero = msg->right_arm_min_dist;
        sys_ctx_->updatePerception(p);
    }

    void RosCommunicator::local_obstacle_avoidance_callback(const obstacle_dect_msgs::msg::LocalObstaclesInfo::ConstSharedPtr msg) {
        auto p = sys_ctx_->getPerception();
        p.flag_local_obstacle_avoidance = msg->local_avoiding;
        p.local_througth_width = msg->local_througth_width;
        rtab_odom_x_obs_moment_ = msg->rtab_odom_x; // 为Odom计算做准备
        sys_ctx_->updatePerception(p);
    }

    void RosCommunicator::car_operation_mode_callback(const std_msgs::msg::Int32::ConstSharedPtr msg) {
        auto chassis = sys_ctx_->getChassis();
        auto task = sys_ctx_->getTask();
        
        chassis.car_operation_mode = msg->data;
        
        if(car_operation_mode_last_ == 5 && chassis.car_operation_mode != 5){
            task.rotation_counts++;
            RCLCPP_INFO(node_->get_logger(), "Car completed a rotation! Total: %d", task.rotation_counts);
        }
        car_operation_mode_last_ = chassis.car_operation_mode;
        if(task.rotation_counts >= 5) task.rotation_counts = 0;
        
        sys_ctx_->updateChassis(chassis);
        sys_ctx_->updateTask(task);
    }

    void RosCommunicator::arm_speed_gear_callback(const std_msgs::msg::Int32::ConstSharedPtr msg) {
        auto cmd = sys_ctx_->getCommand();
        cmd.arm_speed_gear = msg->data;
        sys_ctx_->updateCommand(cmd);
    }

    void RosCommunicator::rotation_counts_cmd_callback(const std_msgs::msg::Bool::ConstSharedPtr msg) {
        auto task = sys_ctx_->getTask();

        // 🌟 核心防误触：首包拦截 (完美替代超时逻辑)
        if (!has_received_rotation_cmd_) {
            cmd_rotation_counts_last_ = msg->data;
            has_received_rotation_cmd_ = true;
            return; 
        }

        if(cmd_rotation_counts_last_ != msg->data){
            task.rotation_counts++;
        }
        cmd_rotation_counts_last_ = msg->data;
        sys_ctx_->updateTask(task);
    }

    void RosCommunicator::cmd_roller_brush_callback(const std_msgs::msg::Bool::ConstSharedPtr msg) {
        auto cmd = sys_ctx_->getCommand();
        cmd.cmd_fan_roller_brush_motor_control = msg->data;
        sys_ctx_->updateCommand(cmd);
    }

    void RosCommunicator::line_patrol_mode_cmd_callback(const std_msgs::msg::Int32::ConstSharedPtr msg) {
        auto cmd = sys_ctx_->getCommand();
        auto task = sys_ctx_->getTask();
        
        cmd.cmd_line_patrol_mode = msg->data;
        if(cmd.cmd_line_patrol_mode == 1 || cmd.cmd_line_patrol_mode == 3){
            if(task.rotation_counts >= 4) task.rotation_counts = 0;
        }
        sys_ctx_->updateCommand(cmd);
        sys_ctx_->updateTask(task);
    }

    void RosCommunicator::turn_info_callback(const obstacle_dect_msgs::msg::TurnInfo::ConstSharedPtr msg) {
        auto chassis = sys_ctx_->getChassis();
        auto task = sys_ctx_->getTask();

        chassis.start_yaw = msg->start_yaw;
        chassis.is_turning = msg->is_turning;
        chassis.flag_end_turning = msg->received_turn;

        // // 🌟 核心防误触：首包拦截
        // if (!has_received_turn_info_) {
        //     is_turning_last_ = msg->is_turning;
        //     has_received_turn_info_ = true;
        //     sys_ctx_->updateChassis(chassis);
        //     return; 
        // }

        if(chassis.is_turning && !is_turning_last_){
            task.init_rad_arm = arm_ctx_->getActualJoint(0).pos; // M1
            task.imu_data_last = chassis.start_yaw;
            task.cumulative_imu_delta = 0.0f;
            task.last_safe_val = 0.0f;
            RCLCPP_INFO(node_->get_logger(), "The car is U_Turning... Initial angle: %.3f...The start yaw: %.3f", task.init_rad_arm, task.imu_data_last);
        }
        is_turning_last_ = chassis.is_turning;

        sys_ctx_->updateChassis(chassis);
        sys_ctx_->updateTask(task);
    }

    void RosCommunicator::imu_data_current_callback(const std_msgs::msg::Float64::ConstSharedPtr msg) {
        auto chassis = sys_ctx_->getChassis();
        chassis.imu_data_current = msg->data;
        sys_ctx_->updateChassis(chassis);
    }

    void RosCommunicator::imu_rpy_data_current_callback(const geometry_msgs::msg::Vector3::ConstSharedPtr msg) {
        auto chassis = sys_ctx_->getChassis();
        chassis.imu_rpy_rad_roll = msg->x;
        chassis.imu_rpy_rad_pitch = msg->y;
        chassis.imu_rpy_rad_yaw = msg->z;
        sys_ctx_->updateChassis(chassis);
    }

    void RosCommunicator::car_clean_info_callback(const obstacle_dect_msgs::msg::CarCleanInfo::ConstSharedPtr msg) {
        auto chassis = sys_ctx_->getChassis();
        auto task = sys_ctx_->getTask();

        chassis.car_move_status = msg->car_move_status;
        chassis.car_move_area = msg->car_move_mode;
        chassis.car_move_turn = msg->car_move_turn;
        chassis.car_init_state = msg->car_init_state;

        if(car_move_status_last_ && !chassis.car_move_status){
            task.flag_car_move_finish = true;
        }
        car_move_status_last_ = chassis.car_move_status;

        sys_ctx_->updateChassis(chassis);
        sys_ctx_->updateTask(task);
    }

    void RosCommunicator::rtabmap_odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        auto p = sys_ctx_->getPerception();
        if(p.flag_local_obstacle_avoidance){
            p.dis_odom_x_obstacle = std::abs(msg->pose.pose.position.x - rtab_odom_x_obs_moment_);
        } else {
            p.dis_odom_x_obstacle = 0.0f;
        }
        sys_ctx_->updatePerception(p);
    }

    void RosCommunicator::robot_control_ui_callback(const obstacle_dect_msgs::msg::RobotControl::ConstSharedPtr msg) {
        auto cmd = sys_ctx_->getCommand();
        auto task = sys_ctx_->getTask();

        cmd.ui_debug = msg->debug;
        cmd.ui_re_measurement = msg->re_measurement;
        cmd.ui_auto_mode = msg->auto_mode;
        cmd.ui_pause = msg->pause;
        cmd.ui_confirm_remeasurement = msg->query_confirm;
        cmd.ui_clean_area.assign(msg->clean_area.data.begin(), msg->clean_area.data.end());

        cmd.ui_arm_yaw_speed_set = msg->arm_yaw_speed_set;
        cmd.ui_arm_pitch_speed_set = msg->arm_pitch_speed_set;

        cmd.ui_arm_tao_m1_set = msg->tao_m1_set;
        cmd.ui_arm_tao_m2_min = msg->tao_m2_min;
        cmd.ui_arm_tao_m2_max = msg->tao_m2_max;

        if(cmd.ui_auto_mode){
            if(cmd.ui_re_measurement && !ui_re_measurement_last_ && !flag_remeasurement_once_){
                flag_remeasurement_once_ = true;
                task.flag_calculate_size = true;
            }
        } else {
            flag_remeasurement_once_ = false;
        }
        ui_re_measurement_last_ = cmd.ui_re_measurement;

        sys_ctx_->updateCommand(cmd);
        sys_ctx_->updateTask(task);
    }

    // =========================================================
    // 发布通道
    // =========================================================
    // =========================================================
    // 100Hz 极速发布：仅发布底层的真实物理状态
    // =========================================================
    void RosCommunicator::publish_100Hz_states() {
        auto joint_msg = sensor_msgs::msg::JointState();
        joint_msg.header.stamp = node_->now();
        
        // 1. 修复名字：对齐你原代码的 joint1, joint2, joint3
        joint_msg.name = {"joint1", "joint2", "joint3"}; 
        
        // 2. 从数据黑板获取 完整 的三个维度的状态
        auto q = arm_ctx_->getActualPositions();
        auto dq = arm_ctx_->getActualVelocities();
        auto tau = arm_ctx_->getActualTorques();

        // 3. 核心修复：把 M1 和 M2 的弧度转回角度 (中空电机 q[2] 底层解算已经是角度了，直接用)
        float Angle_joint1_calc = q[0] * 180.0f / M_PI;
        float Angle_joint2_calc = q[1] * 180.0f / M_PI;

        // 4. 填入 ROS 消息 (中空电机如果不需要显示速度/力矩，这里填 0.0)
        joint_msg.position = {Angle_joint1_calc, Angle_joint2_calc, q[2]};
        joint_msg.velocity = {dq[0], dq[1], 0.0}; 
        joint_msg.effort =   {tau[0], tau[1], 0.0}; 
        
        // 5. 发布！
        joint_state_pub_->publish(joint_msg);
    }

    // =========================================================
    // 50Hz 降频发布：发布位姿与 UI 更新状态
    // =========================================================
    void RosCommunicator::publish_50Hz_states() {
        auto task = sys_ctx_->getTask();

        // 1. 发布末端位姿 (依赖状态机把算好的 X,Y,Z 填入 SystemContext)
        auto pose_msg = geometry_msgs::msg::Pose();
        pose_msg.position.x = task.end_pose_x;
        pose_msg.position.y = task.end_pose_y;
        pose_msg.position.z = task.end_pose_z;
        // 姿态(四元数)这里默认设为单位四元数，如果有需要可另行添加
        pose_msg.orientation.w = 1.0; 
        arm_pose_pub_->publish(pose_msg);

        // 1. 发给小车的协同指令 (ArmCleanInfo)
        auto arm_info = obstacle_dect_msgs::msg::ArmCleanInfo();
        arm_info.arm_clean_area = task.arm_clean_area_set;
        arm_info.arm_running_state = task.flag_arm_clean_status;
        arm_info.clean_single_area = task.arm_clean_single_side;
        arm_info.is_arm_facing_forward = task.flag_arm_postive;
        arm_info.rotation_counts = task.rotation_counts;
        arm_info.arm_should_move = task.flag_arm_should_move; // 小车听这个指令决定走不走
        arm_info.arm_restore_init = task.arm_restore_init; // 小车听这个指令决定要不要等机械臂复位完成
        arm_clean_info_pub_->publish(arm_info);

        // 2. 发给 UI 的进度更新 (ArmCleanUpdate)
        auto update_msg = obstacle_dect_msgs::msg::ArmCleanUpdate();
        update_msg.pipe_type = task.pipe_type;
        update_msg.task_status = task.task_status;
        // 直接把 vector 赋给 Int8MultiArray 的 data
        update_msg.cleaning_status.data.assign(task.cleaning_status.begin(), task.cleaning_status.end());
        update_msg.arm_init_finish = task.arm_init_finish;
        arm_clean_update_pub_->publish(update_msg);

        // =========================================================
        // 🌟 新增核心：滚刷电机控制 (状态改变时自动发布)
        // =========================================================
        if (task.roller_brush_cmd != last_roller_brush_cmd_) {
            // 1. 打包 Int8 消息
            auto brush_msg = std_msgs::msg::Int8();
            brush_msg.data = task.roller_brush_cmd;
            
            // 2. 发送出去
            roller_brush_pub_->publish(brush_msg);

            // 3. 打印精美日志提示
            std::string mode_str = (task.roller_brush_cmd == 0) ? "【0:关闭】" : 
                                (task.roller_brush_cmd == 1) ? "【1:正转】" : "【2:反转】";
            RCLCPP_INFO(node_->get_logger(), ">>> [硬件指令] 滚刷状态切换 -> %s", mode_str.c_str());

            // 4. 🌟 更新记忆，防止下一帧重复发！
            last_roller_brush_cmd_ = task.roller_brush_cmd;
        }

        // =========================================================
        // 🌟 新增核心：管道尺寸发布 (浮点数防抖拦截)
        // =========================================================
        // 设定一个极小的容差，只有变化超过 10mm 时，才认为尺寸变了
        const float EPSILON = 0.01f;
        
        bool width_changed = std::abs(task.pipeline_width - last_pipeline_width_) > EPSILON;
        bool height_changed = std::abs(task.pipeline_height - last_pipeline_height_) > EPSILON;

        // 只要宽或高有一个发生了实质性改变，就发一帧
        if (width_changed || height_changed) {
            
            auto w_msg = std_msgs::msg::Float32();
            w_msg.data = task.pipeline_width;
            size_width_pub_->publish(w_msg);

            auto h_msg = std_msgs::msg::Float32();
            h_msg.data = task.pipeline_height;
            size_height_pub_->publish(h_msg);

            RCLCPP_INFO(node_->get_logger(), ">>> [环境感知] 管道尺寸更新 -> 宽: %.2f m, 高: %.2f m", 
                        task.pipeline_width, task.pipeline_height);

            // 🌟 更新记忆
            last_pipeline_width_ = task.pipeline_width;
            last_pipeline_height_ = task.pipeline_height;
        }
    }
} // namespace ros2_comm