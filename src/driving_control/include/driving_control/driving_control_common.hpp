#ifndef DRIVING_CONTROL__DRIVING_CONTROL_COMMON_HPP
#define DRIVING_CONTROL__DRIVING_CONTROL_COMMON_HPP

#include <array>
#include <vector>
#include <cstdint>

namespace driving_control {

/** 清洁任务项（用于 operation_mode 清洁区域逻辑） */
struct CleaningTask {
    int idx = 0;
    int value = 0;
};
//避障topic数据
struct ObstacleInfo {
    float left_obs_min_dist = 0.f;
    float right_obs_min_dist = 0.f;
    float front_obs_min_dist = 0.f;
    float front_stop_min_dist = 0.f;
    float left_angle_k = 0.f;
    float right_angle_k = 0.f;
    /** Y 轴安全距离（米），用于横向避障的安全阈值 */
    double y_safe_dist = 0.0;
    /** 局部障碍物 X 坐标（米），在车体坐标系下的障碍物位置 */
    float local_obstacle_x = 0.f;
    
    /** 局部障碍物 Y 坐标（米），在车体坐标系下的障碍物位置 */
    float local_obstacle_y = 0.f;
    
    /** 障碍物宽度（米），用于判断是否可以通过 */
    float obstacle_width = 0.f;
    
    /** 局部通过宽度（米），可通过区域的宽度 */
    float local_througth_width = 0.f;
    
    /** 局部避障标志：true=正在进行局部避障，false=正常行驶 */
    bool local_avoiding = false;
    
    /** 两侧安全距离（米），车身与管道两侧的安全间距，默认 0.3 米 */
    float sides_distances = 0.0f;
};

/** 避障决策信息（来自统一避障节点 map_obstacle_unified） */
struct AvoidanceDecisionInfo {
    /** 是否检测到障碍物 */
    bool obstacle_detected = false;
    
    /** 是否需要激活避障流程 */
    bool avoidance_active = false;
    
    /** 是否需要立即停车 */
    bool stop_required = false;
    
    /** 是否必须调头（左右都无法通过） */
    bool uturn_required = false;
    
    /** 障碍物位于哪一侧（0=未知, 1=左侧, 2=右侧, 3=混合, 4=中间） */
    uint8_t obstacle_side = 0;
    
    /** 推荐的避障方向（0=无, 1=左, 2=右, 3=调头） */
    uint8_t recommended_direction = 0;
    
    /** 障碍物位置（base坐标系） */
    float obstacle_x = 0.f;
    float obstacle_y = 0.f;
    float obstacle_width = 0.f;
    
    /** 左右两侧可通过宽度 */
    float left_passable_width = 0.f;
    float right_passable_width = 0.f;
    
    /** 左右两侧是否可通过 */
    bool left_passable = false;
    bool right_passable = false;
    
    /** 障碍物距离 */
    float obstacle_distance = 0.f;
    
    /** 是否已接收到避障决策消息 */
    bool decision_received = false;
};
//robotcontrol topic数据
struct RobotControlInfo {
    /** 清洁区域数组，4个元素分别代表4个清洁区域的状态（9表示未设置） */
    std::array<uint8_t, 4> clean_area = {9, 9, 9, 9};
    /** 前进速度（米/秒），由 robot_control 节点动态设置 */
    double forward_speed = 0.02;
    /** 机器人控制初始化完成标志（来自 robot_control 节点） */
    bool robot_control_init = false;
    /** 自动模式标志：true=自动模式，false=手动模式（来自 robot_control） */
    bool auto_mode = false;
    /** 调试模式标志：true=调试模式，false=正常模式（用于开发测试） */
    bool debug = false;
    /** 重新测量标志：true=需要重新测量环境，false=正常运行 */
    bool re_measurement = false;
    /** 暂停标志：true=暂停运行，false=正常运行 */
    bool pause = false;
    /** 一键返航：true=根据雷达锁定 operation_mode 后返航 */
    bool go_back = false;
    /** 速度档位：0=停止，1=低速，2=中速，3=高速 */
    int32_t speed_gear = 0;
    /** 清洁区域为空标志：true=没有设置清洁区域，false=已设置清洁区域 */
    bool clean_area_empty = false;
    /** 巡线使能模式（来自 /output/sbus/cmd_line_patrol_enable_mode，debug 模式下使用） */
    bool cmd_line_patrol_enable_mode = false;
    /** 外部操作模式（来自 robot_control 节点，debug 模式下使用） */
    int32_t external_operation_mode = 0;
    /** 外部操作模式接收标志：true=已接收到外部模式，false=未接收 */
    bool external_operation_mode_received = false;
};
//arm_clean_update topic数据
struct ArmCleanInfo {
    /** 管道类型：0=未知，1-N=不同类型的管道（影响清洁策略） */
    int pipeline_type = 0;
    /** 机械臂初始化完成标志：true=机械臂已初始化，false=未初始化 */
    bool arm_init_finish = false;
    /** 机械臂清洁状态：true=正在清洁，false=未清洁 */
    bool arm_clean_status = false;
    /** 机械臂清洁区域编号：0-3 表示不同的清洁区域 */
    int8_t arm_clean_area = 0;
    /** 机械臂运行状态：true=机械臂已移动到位，false=机械臂未就位 */
    bool arm_running_state = false;
    /** 单个清洁区域编号：用于指定当前清洁的单个区域 */
    int8_t clean_single_area = 0;
    /** 机械臂朝向标志：true=机械臂朝前，false=机械臂朝后 */
    bool is_arm_facing_forward = false;
    /** 旋转计数：记录机械臂或车身的旋转次数 */
    int8_t rotation_counts = 0;
    /** 机械臂归位完成标志：true=机械臂已归位，false=机械臂未归位（调头前需要归位） */
    bool arm_restore_init = false;
    // 机械臂是否被卡住
    bool arm_is_stuck = false;
};
//ImuInfo topic数据
struct ImuInfo {
    /** 当前偏航角（弧度），来自 IMU 传感器 */
    double current_yaw = 0.0;
    /** 当前位姿接收标志：true=已接收到 IMU 数据，false=未接收 */
    bool current_pose_received = false;
    /** IMU 偏航角健康状态：true=IMU 数据正常，false=IMU 数据异常（用于降级处理） */
    bool yaw_health = false;
};
//OdomInfo topic数据
struct OdomInfo {
    /** 当前行驶距离（米），用于里程计算 */
    float current_distance = 0.0;
    /** 起始行驶距离（米），用于计算相对行驶距离 */
    float start_distance = 0.0;
};
//SbusVelInfo topic数据
struct SbusVelInfo {
    /** SBUS 手动控制线速度 X（米/秒），来自遥控器的前后速度指令 */
    double sbus_linear_x = 0.0;
    /** SBUS 手动控制线速度 Y（米/秒），来自遥控器的左右速度指令 */
    double sbus_linear_y = 0.0;
    /** SBUS 手动控制角速度 Z（弧度/秒），来自遥控器的旋转速度指令 */
    double sbus_angular_z = 0.0;
};
/** 共享状态：由节点 callback 写入，由 operation_mode / turn_in_place / center_alignment 模块读取 */
struct SharedState {    
    /** 清洁区域数组，4个元素分别代表4个清洁区域的状态（9表示未设置） */
    std::array<uint8_t, 4> clean_area = {9, 9, 9, 9}; //已标注
    
    /** 机器人控制初始化完成标志（来自 robot_control 节点） */
    bool robot_control_init = false;//已标注
    
    /** 自动模式标志：true=自动模式，false=手动模式（来自 robot_control） */
    bool auto_mode = false;//已标注
    
    /** 调试模式标志：true=调试模式，false=正常模式（用于开发测试） */
    bool debug = false;//已标注
    
    /** 重新测量标志：true=需要重新测量环境，false=正常运行 */
    bool re_measurement = false;//已标注
    
    /** 暂停标志：true=暂停运行，false=正常运行 */
    bool pause = false;//已标注
    
    /** 管道类型：0=未知，1-N=不同类型的管道（影响清洁策略） */
    int pipeline_type = 0;//已标注
    
    /** 机械臂初始化完成标志：true=机械臂已初始化，false=未初始化 */
    bool arm_init_finish = false;//已标注
    
    /** 左侧障碍物最小距离（米），来自障碍物检测模块 */
    float left_obs_min_dist = 0.f;//已标注
    
    /** 右侧障碍物最小距离（米），来自障碍物检测模块 */
    float right_obs_min_dist = 0.f;//已标注
    
    /** 前方障碍物最小距离（米），来自障碍物检测模块 */
    float front_obs_min_dist = 0.f;//已标注
    
    /** 前方停止距离阈值（米），用于紧急停车判断 */
    float front_stop_min_dist = 0.f;//已标注
    
    /** 左侧障碍物角度系数（度），用于计算车身与管道的角度偏差 */
    float left_angle_k = 0.f;//已标注
    
    /** 右侧障碍物角度系数（度），用于计算车身与管道的角度偏差 */
    float right_angle_k = 0.f;//已标注
    
    /** 调头请求标志：true=需要调头，false=正常行驶 */
    bool received_turn = false;//已标注
    
    /** 调头计数器：记录已完成的调头次数（用于交替调头方向） */
    int8_t turn_counter = 0;//已标注
    
    /** 巡线模式：0=停止，1-3=不同速度档位的巡线模式，5=调头模式 */
    int32_t line_patrol_mode = 0;//已标注
    
    /** 当前偏航角（弧度），来自 IMU 传感器 */
    double current_yaw = 0.0;//已标注
    
    /** 当前位姿接收标志：true=已接收到 IMU 数据，false=未接收 */
    bool current_pose_received = false;//已标注
    
    /** 速度档位：0=停止，1=低速，2=中速，3=高速 */
    int32_t speed_gear = 0;//已标注
    
    /** Y 轴安全距离（米），用于横向避障的安全阈值 */
    double y_safe_dist = 0.0;//已标注
    
    /** 机械臂清洁状态：true=正在清洁，false=未清洁 */
    bool arm_clean_status = false;//已标注
    
    /** U 型调头请求标志：true=请求调头，false=无请求 */
    bool u_turn_request = false;//待清理
    
    /** 当前行驶距离（米），用于里程计算 */
    double current_distance = 0.0;//已标注
    
    /** 起始行驶距离（米），用于计算相对行驶距离 */
    double start_distance = 0.0;//已标注
    
    /** 机械臂清洁区域编号：0-3 表示不同的清洁区域 */
    int8_t arm_clean_area = 0;//已标注
    
    /** 机械臂运行状态：true=机械臂已移动到位，false=机械臂未就位 */
    bool arm_running_state = false;//已标注
    
    /** 单个清洁区域编号：用于指定当前清洁的单个区域 */
    int8_t clean_single_area = 0;//已标注
    
    /** 机械臂朝向标志：true=机械臂朝前，false=机械臂朝后 */
    bool is_arm_facing_forward = false;//已标注
    
    /** 旋转计数：记录机械臂或车身的旋转次数 */
    int8_t rotation_counts = 0;//已标注
    
    /** 局部障碍物 X 坐标（米），在车体坐标系下的障碍物位置 */
    float local_obstacle_x = 0.f;//已标注
    
    /** 局部障碍物 Y 坐标（米），在车体坐标系下的障碍物位置 */
    float local_obstacle_y = 0.f;//已标注
    
    /** 障碍物宽度（米），用于判断是否可以通过 */
    float obstacle_width = 0.f;//已标注
    
    /** 局部通过宽度（米），可通过区域的宽度 */
    float local_througth_width = 0.f;//已标注
    
    /** 局部避障标志：true=正在进行局部避障，false=正常行驶 */
    bool local_avoiding = false;//已标注
    
    /** 两侧安全距离（米），车身与管道两侧的安全间距，默认 0.3 米 */
    float sides_distances = 0.3f;//已标注
    
    /** 操作模式：0=手动，1-3=自动巡线（不同速度），5=调头 */
    int32_t operation_mode = 0;//待清理
    
    /** 外部操作模式（来自 robot_control 节点，debug 模式下使用） */
    int32_t external_operation_mode = 0;//已标注
    
    /** 外部操作模式接收标志：true=已接收到外部模式，false=未接收 */
    bool external_operation_mode_received = false;//已标注
    
    /** SBUS 手动控制线速度 X（米/秒），来自遥控器的前后速度指令 */
    double sbus_linear_x = 0.0;//已标注
    
    /** SBUS 手动控制线速度 Y（米/秒），来自遥控器的左右速度指令 */
    double sbus_linear_y = 0.0;//已标注
    
    /** SBUS 手动控制角速度 Z（弧度/秒），来自遥控器的旋转速度指令 */
    double sbus_angular_z = 0.0;//已标注
    
    /** IMU 偏航角健康状态：true=IMU 数据正常，false=IMU 数据异常（用于降级处理） */
    bool yaw_health = false;//已标注
    
    /** 车辆初始化状态：true=车辆已完成初始对齐，false=需要初始对齐 */
    bool car_state_init = true;//已标注
    
    /** 清洁区域为空标志：true=没有设置清洁区域，false=已设置清洁区域 */
    bool clean_area_empty = false;//已标注
    
    /** 机械臂归位完成标志：true=机械臂已归位，false=机械臂未归位（调头前需要归位） */
    bool arm_restore_init = false;//已标注
    
    /** 巡线使能模式（来自 /output/sbus/cmd_line_patrol_enable_mode，debug 模式下使用） */
    bool cmd_line_patrol_enable_mode = false;//已标注
};

}  // namespace driving_control

#endif  // DRIVING_CONTROL__DRIVING_CONTROL_COMMON_HPP


