#pragma once

/**
 * @file branch_detector_node.hpp
 * @brief 管道分支识别节点（与控制层完全解耦）
 *
 * 职责：
 *   - 仅消费 obstacle_perception_node 输出的 ObstacleInfo（含分支带【原始射线数据】：
 *     每侧两个数组 alphas / perp_dists，未做任何阈值判定）
 *   - 内部完成：动态侧距基线估计（M 子带修剪均值 + EMA）→ 单射线 open/close 判定
 *               → F/M/R 三档比例统计 → max_arc → 状态机驱动 → 发布 BranchInfo
 *   - 始终对左右两侧并行运行同一套状态机
 *   - 状态机在事件期间【冻结】动态基线，避免分支开口本身把基线带跑
 *   - 订阅 operation_mode：仅 1/2/3（左/中/右巡线）时计算，其他模式暂停
 *   - 输出 /branch/info（BranchInfo），仅暴露 detected + side 两个高电平结论
 *
 * 不订阅栅格地图、TF、rtabmap odom；不发布 cmd_vel；不修改避障决策。
 *
 * 内部状态机（每侧独立，仅做去抖 + 滞回）：
 *   NONE → ENTERING → CROSSING → EXITING → NONE
 *   外部不可见，对消费方只看到 detected/side 跳变。
 */

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"
#include "obstacle_dect_msgs/msg/obstacle_info.hpp"
#include "obstacle_dect_msgs/msg/branch_info.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace obstacle_dect {

class BranchDetectorNode : public rclcpp::Node {
public:
    explicit BranchDetectorNode(
        const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    using ObstacleInfo = obstacle_dect_msgs::msg::ObstacleInfo;
    using BranchInfo   = obstacle_dect_msgs::msg::BranchInfo;
    
    

    

    // ── 内部状态机枚举（不暴露到 BranchInfo.msg）────────────────────
    enum SideState : uint8_t {
        ST_NONE     = 0,  ///< 空闲：未认定分支事件
        ST_ENTERING = 1,  ///< 前子带开口已确认，等待 M 子带横穿特征
        ST_CROSSING = 2,  ///< 正在开口内横穿
        ST_EXITING  = 3,  ///< M 收束、R 仍开，等待完全离开
    };

    /**
     * 单帧从原始数据算出的"开阔率快照"——既给状态机用，也给日志/调试用。
     */
    struct SideOpenSummary {
        // 0~1 的开阔率：F/M/R 三档子带"开口射线 / 总射线"/
        float front_open_ratio = 0.f;
        float mid_open_ratio   = 0.f;
        float rear_open_ratio  = 0.f;

        // 整带最长一段连续 open 射线的角度跨度（°）
        float max_arc_deg      = 0.f;

        // 用于日志的原始计数（uint16_t 完全够用：90° / 0.25° = 360 也才 < 2^16）
        uint16_t front_open    = 0;
        uint16_t front_valid   = 0;
        uint16_t mid_open      = 0;
        uint16_t mid_valid     = 0;
        uint16_t rear_open     = 0;
        uint16_t rear_valid    = 0;

        // 本帧用于判定的阈值（米）= dist_factor * baseline，已 clamp 到 [min,max]
        // 写出来纯粹是方便日志比对，不参与下一步逻辑
        float threshold_m      = 0.f;

        // 本帧 baseline 是否被"冻结"（事件期间为 true）
        bool baseline_frozen   = false;
    };

    // ── 单侧通道：左右各一份独立状态 ───────────────────────────────
    struct SideChannel {
        SideState state = ST_NONE;

        int   enter_persist       = 0;  // 累计满足"进入条件"的连续帧数
        int   mid_persist         = 0;  // 累计满足"crossing 条件"的连续帧数
        int   exiting_persist     = 0;  // 累计满足"exiting 条件"的连续帧数
        int   exit_persist        = 0;  // 累计满足"退出条件"的连续帧数
        int   lost_entry_persist  = 0;  // 累计处于 ENTERING 状态但失去"进入条件"的连续帧数

        float entry_distance      = 0.f;
        float estimated_width_deg = 0.f;

        // ── 动态基线状态 ──────────────────────────────────────────
        // baseline_dist     : 当前估计的"侧墙垂直距离"，米。判定开口时用
        //                     thr = clamp(dist_factor * baseline_dist, min, max)。
        // baseline_inited   : 是否已经吃到第一帧 M 子带数据；冷启动用 default。
        // baseline_frozen   : 状态机进入事件后置 true，evaluate 不再更新 baseline；
        //                     回到 NONE 立即清掉。冻结的几何动机：分支开口扫到
        //                     M 子带时如果继续学，baseline 会被开口"拉远"，
        //                     之后就再也判不出"前侧子带变开"了。
        float baseline_dist   = 0.30f;
        bool  baseline_inited = false;
        bool  baseline_frozen = false;
    };

    // ── ROS 接口 ─────────────────────────────────────────────────────
    /** 声明全部 ROS 参数（含默认值），详见 branch_detector_params.yaml */
    void declareParams();
    /** 从参数服务器加载配置到成员变量 */
    void loadParams();
    /** 创建订阅、发布与 evaluate 定时器 */
    void setupInterfaces();

    /** 缓存最新 ObstacleInfo（含分支带原始射线） */
    void obstacleInfoCallback(const ObstacleInfo::SharedPtr msg);
    /** 缓存沿管程里程，用于 traveled_distance */
    void odomCallback(const std_msgs::msg::Float64::SharedPtr msg);
    /** 处理 operation_mode 切换：复位状态机 / 基线 / 启动延时 */
    void operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg);

    /** 定时器主循环：开阔率计算 → 状态机 → 发布 BranchInfo */
    void evaluate();

    /** @return true 当 operation_mode 为 1/2/3（巡线清扫） */
    bool isBranchDetectionEnabled() const;

    /**
     * 退出巡线模式 / 调头 / 巡线侧切换时，将左右通道状态机复位到 NONE。
     * @param reset_baseline  true = 同时清除 baseline_inited，
     *                        让下一帧重新学习侧距（调头场景必须传 true）。
     */
    void resetSideChannels(bool reset_baseline = false);

    /** 非巡线模式：发布 detected=false 的 BranchInfo */
    void publishSuppressedBranchInfo();

    /** 进入巡线模式后重新计时，延时结束才开始处理第一帧 */
    void armTransitionDelay();

    /** 是否仍在模式切换后的启动延时窗口内 */
    bool isInTransitionDelay() const;

    // ── 单帧原始数据 → 开阔率快照（含基线更新） ────────────────────
    /**
     * 对单侧分支带的 (alpha, perp_dist) 数组做完整处理：
     *   ① 如果 baseline 没冻结，从 M 子带数据更新 baseline_dist（修剪均值 + EMA）
     *   ② 用 thr = clamp(dist_factor * baseline_dist, min, max) 做单射线开/合判定
     *   ③ 按 alpha 把射线归到 F/M/R 三档，分别统计 open/valid 计数
     *   ④ 顺序遍历 alpha（数组本身已是单调）跟踪最长连续开口段，得 max_arc_deg
     *
     * @param ch          要更新基线状态的左/右通道
     * @param alphas      该侧每条射线的 alpha（°），按雷达扫描原序
     * @param perp_dists  该侧每条射线 perp = r*cos(alpha)（米，inf=无回波）
     * @param[out] out    本帧得到的开阔率快照
     */
    void computeSideSummary(SideChannel& ch,
                            const std::vector<float>& alphas,
                            const std::vector<float>& perp_dists,
                            SideOpenSummary& out);

    // ── 状态机辅助 ───────────────────────────────────────────────────
    /** 单侧帧级评估：根据本帧三档比值与守门条件更新 ch.state 与计数器 */
    void updateSideChannel(SideChannel& ch,
                           const SideOpenSummary& s,
                           float opposite_obs_min_dist);

    // ── 参数（来自 YAML）─────────────────────────────────────────────
    int    frequency_                = 10;
    // 分支带几何（F/M/R 角宽，单位 °；M 半角 = mid_span / 2）
    double branch_front_span_deg_    = 35.0;   // F 子带角宽（alpha > +mid_half）
    double branch_mid_span_deg_      = 20.0;   // M 子带角宽（|alpha| <= mid_half）
    double branch_rear_span_deg_     = 35.0;   // R 子带角宽（alpha < -mid_half）
    double branch_mid_half_deg_      = 10.0;   // 由 mid_span/2 推导，供 F/M/R 划分

    // 动态基线
    double dist_factor_              = 1.6;    // open 阈值倍数：thr = factor * baseline
    double dist_min_                 = 0.50;   // 阈值下限（m）
    double dist_max_                 = 1.20;   // 阈值上限（m）
    double baseline_ema_alpha_       = 0.20;   // EMA 平滑系数（0~1，越大越跟手）
    double baseline_trim_ratio_      = 0.20;   // 修剪均值的 trim 比例（0~0.49）
    int    baseline_min_samples_     = 5;      // M 子带至少这么多有限样本才更新

    // 状态机阈值
    double enter_front_open_ratio_   = 0.60;
    double enter_min_arc_deg_        = 25.0;
    int    enter_persist_frames_     = 3;
    double crossing_mid_open_ratio_  = 0.40;
    double exiting_mid_close_ratio_  = 0.20;
    double exit_rear_close_ratio_    = 0.20;
    int    exit_persist_frames_      = 5;
    double max_entering_dist_        = 0.6;    // 进入状态最大累计移动距离（米），超限自动复位
    double max_crossing_dist_        = 1.5;    // 横穿状态最大累计移动距离（米），超限自动复位

    // 守门
    bool   require_opposite_wall_    = true;
    double opposite_wall_max_        = 0.80;

    // 模式切换延时启动
    double transition_delay_sec_     = 1.5;

    // Topic
    std::string obstacle_info_topic_  = "/sidesObsMinDist";
    std::string odom_topic_           = "/wheel_absolute_odom";
    std::string branch_info_topic_       = "/branch/info";
    std::string operation_mode_topic_    = "/output/sbus/operation_mode";

    // ── 订阅/发布/定时器 ─────────────────────────────────────────────
    rclcpp::Subscription<ObstacleInfo>::SharedPtr           obstacle_info_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr   operation_mode_sub_;
    rclcpp::Publisher<BranchInfo>::SharedPtr                branch_info_pub_;
    rclcpp::TimerBase::SharedPtr                            timer_;

    // ── 运行时缓存 ───────────────────────────────────────────
    ObstacleInfo last_obstacle_info_{};
    bool         have_obstacle_info_ = false;
    double       current_distance_   = 0.0;
    bool         have_odom_              = false;

    int32_t      operation_mode_         = 0;
    int32_t      last_operation_mode_    = 0;
    bool         have_operation_mode_    = false;
    rclcpp::Time transition_start_time_;
    bool         transition_delay_armed_ = false;

    SideChannel  left_;
    SideChannel  right_;

    // 上一帧发布的 detected/side，仅用于"变化时打日志"，不影响协议
    bool   last_pub_detected_ = false;
    int8_t last_pub_side_     = 0;

    /** 本周期组装的 BranchInfo，各成员函数可读写后由定时器发布 */
    BranchInfo branch_info_out_{};
};

}  // namespace obstacle_dect
