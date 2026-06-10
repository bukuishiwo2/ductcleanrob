#ifndef DRIVING_CONTROL__DRIVING_ACTION_MODULE_HPP
#define DRIVING_CONTROL__DRIVING_ACTION_MODULE_HPP

#include "driving_control/driving_control_common.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"

namespace driving_control {

// 正常行驶配置入参
struct DrivingActionParams {
    double angle_threshold = 5.0;
    double angular_gain = 0.15;
    double angle_vel_scale = 0.4;
    double min_backward_distance = 0.25;  // 最小必须倒退的距离（米）
    double backward_speed = 0.1;  // 倒退速度（米/秒）
    double lateral_speed = 0.1;  // 横向移动速度（米/秒）
    double lateral_tolerance = 0.025;  // 横向位置容差（米）
    double sides_distances = 0.3;  // 两侧安全距离（米）
    double forward_speed = 0.02;  // 正常前进速度（米/秒）
    double front_stop_distance = 0.3;  // 前方停止距离阈值（米）
    double local_througth_stop_width = 0.365;  // 局部避障最小通过宽度（米）
    double local_avoid_wall_dist = 0.22;       // 局部避障靠墙目标距离（米，车边缘距管壁）
    double max_turn_time = 30.0;  // 调头最大超时时间（秒）
    double pipeline_distance_threshold = 2.0;  // 管道内判断距离阈值（米）
};

// 正常行驶返回结构体
struct DrivingResult {
    bool car_move_status = false;        // true: 只有x速度, false: 有y速度(横移)
    geometry_msgs::msg::Twist cmd;  // 运动控制命令
    bool reciver_turn = false;           // 根据障碍物情况返回是否需要调头
};

// 调头返回结构体
struct TurnResult {
    bool result;                     // 调头的返回结果（true=完成, false=进行中或失败）
    double start_yaw;                // 开始调头时记录的偏航角（弧度）
    geometry_msgs::msg::Twist cmd;   // 运动控制命令
    int status;                      // 调头状态（1=预动作, 2=超时, 3=卡住, 4=调头中, 5=成功）
};

// 初始化结果返回结构体
struct DrivingInitResult {
    bool result;                 // 初始化结果
    geometry_msgs::msg::Twist cmd;  // 运动控制命令
};


// 横移方法返回值
struct LateralMoveResult {
    bool result;
    geometry_msgs::msg::Twist cmd;  // 运动控制命令
};

// 车身对齐方法返回值
struct AlignWithPipelineResult {
    bool result;
    geometry_msgs::msg::Twist cmd;  // 运动控制命令
};

// 后退方法返回值
struct MoveBackwardResult {
    bool result;
    geometry_msgs::msg::Twist cmd;  // 运动控制命令
};


/** 纯逻辑：根据 SharedState 计算驾驶动作，无 ROS 依赖 */
class DrivingActionModule {
public:
    DrivingActionModule() = default;

    // 构造函数：接收参数结构体
    explicit DrivingActionModule(const DrivingActionParams& params) : params_(params) {}

    // 定义行驶方法 Driving 方法
    DrivingResult Driving(const ObstacleInfo& obstacle_info,
                         const ArmCleanInfo& arm_clean_info,
                         const bool pause,
                         const bool auto_mode,
                         const int operation_mode,
                         const bool go_back);

    // 定义初始化方法 DrivingInit()
    DrivingInitResult DrivingInit(const ObstacleInfo& obstacle_info);

    // 刹车|解刹车
    std_msgs::msg::Bool Brake(const bool is_brake);

    // 调头方法
    TurnResult Turn(const ObstacleInfo& obstacle_info,
                   const ImuInfo& imu_info,
                   const ArmCleanInfo& arm_clean_info,
                   int last_operation_mode,
                   const bool auto_mode,
                   int8_t turn_counter);

    // 动态更新前进速度（由 robotControlCallback 调用）
    void UpdateForwardSpeed(double speed) { params_.forward_speed = speed; }

    // 重置标志位
    void ResetFlags() {
        align_flag_ = false;
        lateral_flag_ = false;
    }

    // 重置调头状态（调头结束时调用）
    void ResetTurnFlags() {
        start_yaw_ = -999.0;              // 未初始化标记
        start_time_ = -999.0;             // 未初始化标记
        is_pre_move_complete_ = false;    // 重置预动作标志
        target_angle_ = 0.0;              // 重置目标角度
        last_yaw_ = 0.0;                  // 重置上次角度
        stuck_check_time_ = 0.0;          // 重置卡住检测时间
        stuck_count_ = 0;                 // 重置卡住计数器
        // turn_counter_ 和 last_turn_operation_mode_ 由 Turn() 内部管理，不在此重置
    }

    // 获取当前调头开始的偏航角
    double GetStartYaw() const {
        return start_yaw_;
    }

private:
    // 参数结构体成员变量
    DrivingActionParams params_;
    
    // 状态标志位
    bool align_flag_ = false;           // 角度对齐完成标志
    bool lateral_flag_ = false;         // 横移到位完成标志
    bool local_avoid_lateral_flag_ = false;  // 局部避障横移完成标志
    int local_avoid_direction_ = 0;     // 局部避障方向锁（0=未锁定, 1=向左, -1=向右），进入避障时锁定一次
    
    // 调头相关成员变量
    double start_yaw_ = -999.0;         // 记录开始调头时的偏航角（-999.0表示未初始化）
    double start_time_ = -999.0;        // 记录开始调头的时间（-999.0表示未初始化）
    bool is_pre_move_complete_ = false; // 预动作完成标志
    double target_angle_ = 0.0;         // 目标角度（180度转向后的目标角度）
    double last_yaw_ = 0.0;             // 上一次检测时的偏航角（用于检测是否卡住）
    double stuck_check_time_ = 0.0;     // 上一次卡住检测的时间
    int stuck_count_ = 0;               // 卡住计数器

    // 定义 横向移动 方法（direction: 1=靠左, 2=居中, 3=靠右）
    LateralMoveResult LateralMove(const ObstacleInfo& obstacle_info, int direction);

    // 定义 纠正车身和管道保持平行的方法
    // operation_mode: 1 使用左侧角度数据，3 使用右侧角度数据，2 使用左右平均值
    AlignWithPipelineResult AlignWithPipeline(const ObstacleInfo& obstacle_info, int operation_mode = 1);

    // 定义 后退方法（一般是遇到障碍物后无法在前行，只能调头时，在掉头前 需要确认前方距离是否能够调头，不能掉头则需要后退一些）
    MoveBackwardResult MoveBackward(const ObstacleInfo& obstacle_info);
};

}  // namespace driving_control

#endif  // DRIVING_CONTROL__DRIVING_ACTION_MODULE_HPP