/**
 * @file branch_detector_node.cpp
 * @brief 管道分支识别节点
 *
 * ═══════════════════════════════════════════════════════════════════════════
 *  ★ 写给第一次读这段代码的同学：先看业务，再看代码 ★
 * ═══════════════════════════════════════════════════════════════════════════
 *
 * 【1. 这个节点要解决什么问题？】
 *
 *   想象机器人在一根圆形的下水管里前进，并且贴着【左墙】走（这叫"左巡线"）。
 *   走着走着，左侧的墙突然消失了——这有两种可能：
 *
 *     (a) 真的遇到了一个【分支管道】（T 字路口、十字路口的开口）
 *         我们【希望机器人继续直行】，跨过这个开口，而不是掉头钻进去。
 *
 *     (b) 雷达瞬间抖一下、被反光物体打偏几个射线
 *         我们【不应该报警】，否则机器人会乱动。
 *
 *   这两种现象怎么区分？答案是【时间维度】：
 *     - 真分支：先看到"前部开口"→然后"中部开口"→然后"后部开口"→全合上
 *     - 雷达噪声：只是单帧抖一下，没有这种持续的"扫过"过程
 *
 * 【2. 整体数据流（B 方案：感知层只搬数据，判定全在本节点）】
 *
 *   雷达
 *     │ /scan
 *     ▼
 *   感知层（obstacle_perception_node）
 *     ─ 把分支带每条射线的 (alpha, perp_dist) 收集到两个数组
 *     ─ alpha = "相对正侧偏前为正"的角度差
 *     ─ perp_dist = r * cos(alpha)，即射线投影到"墙的法线方向"的长度
 *     ─ 不做开/合判定、不算 baseline
 *     │ /sidesObsMinDist (ObstacleInfo)
 *     ▼
 *   ★ 本节点（branch_detector_node）★
 *     ① 用 M 子带的 perp_dist 估计"侧墙到车的实际距离"baseline（动态自适应）
 *     ② 算单侧阈值 thr = clamp(factor * baseline, min, max)
 *     ③ 每条射线判定 open = (perp_dist > thr)
 *     ④ 把开/合射线分到 F/M/R 三档，再压成 0~1 的开阔率
 *     ⑤ 喂状态机判定有没有真分支
 *     ⑥ 进入事件后冻结 baseline，避免分支开口本身把基线带跑
 *     │ /branch/info
 *     ▼
 *   控制层（driving_control_node）
 *     ─ 收到"有分支 + 在哪一侧"后，再结合自己当前是巡左墙还是巡右墙，
 *       决定要不要保持直行（跨越分支）。
 *
 * 【3. 为什么要做"动态基线"？】
 *
 *   如果阈值是写死的（比如固定 0.30m × 1.6 = 0.48m）：
 *     - 机器人贴着 0.30m 走时正常
 *     - 一旦机器人横向漂移到离墙 0.45m，所有射线 perp 都接近 0.45m，
 *       很可能被错判成"开口"——明明只是漂了一点。
 *
 *   动态基线的做法：
 *     ① 取 M 子带（正侧 ±10° 这一段）所有有限的 perp_dist
 *     ② 排序，丢掉两端各 20% 的极端值（防止偶尔的反光/异常射线污染）
 *     ③ 剩下的取均值，作为本帧"墙的法线距离观测值"
 *     ④ 用 EMA 平滑：baseline_new = α·obs + (1-α)·baseline_old
 *
 *   这样无论机器人离墙是 0.30m 还是 0.45m，baseline 都跟着调整，
 *   只要没出现"远超 baseline"的射线，就不会误判成开口。
 *
 * 【4. 为什么要"冻结"基线？】
 *
 *   一旦真分支扫到 M 子带（CROSSING 状态），M 子带的 perp_dist 会有一大半
 *   是 inf 或者很远——这时如果继续更新 baseline，baseline 会被"分支开口"
 *   拉得很远（比如从 0.30m 跳到 0.80m），等分支走完想回到 NONE 时，
 *   "前侧子带变开"的对比就失效了（因为 baseline 已经被开口扯远）。
 *
 *   解决：状态机一旦进入事件（state != NONE），就把 baseline_frozen 置 true，
 *   evaluate() 看到 frozen 就跳过 baseline 更新。回到 NONE 立刻解冻。
 *
 * 【5. F、M、R 三档子带是什么意思？】
 *
 *               车头方向 ▲
 *                        │
 *                   ┌────┼────┐
 *                   │  F │  F │   ← F (Front)：侧前方
 *                   │    │    │
 *               M ──┤ 车 ├── M    ← M (Middle)：正侧方
 *                   │    │    │
 *                   │  R │  R │   ← R (Rear)：侧后方
 *                   └────┼────┘
 *                        │
 *               车尾方向 ▼
 *
 *   分支由前往后扫过：F → F+M → M → M+R → R → 全合
 *
 * 【6. 状态机的 4 个状态（每侧一份，左右对称）】
 *
 *      ┌──────────┐  F 子带打开 持续 N 帧  ┌────────────┐
 *      │   NONE   │ ─────────────────────► │  ENTERING  │
 *      └────┬─────┘                        └─────┬──────┘
 *           ▲                                    │ M 子带也打开 持续 2 帧
 *           │                                    ▼
 *           │                              ┌────────────┐
 *           │                              │  CROSSING  │
 *           │                              └─────┬──────┘
 *           │                                    │ M 关闭 + R 仍开 持续 2 帧
 *           │                                    ▼
 *           │                              ┌────────────┐
 *           │     R 也关闭 持续 K 帧        │  EXITING   │
 *           └──────────────────────────────┤            │
 *                                          └────────────┘
 *
 * 【7. 设计上的几个重要决定】
 *
 *   决定 1：永远监视左右两侧；仅 operation_mode∈{1,2,3} 时跑状态机
 *   决定 2：4 个状态对外不可见，只暴露 detected + side
 *   决定 3：单线程定时器驱动，订阅回调只缓存
 *   决定 4：基线/判定全在本节点（B 方案），感知层只搬运 (alpha, perp)
 *   决定 5：进入事件即冻结基线，回到 NONE 才解冻
 *   决定 6：不做"前方畅通"和"距离兜底"——状态机只靠几何信号自然进出
 *
 * ═══════════════════════════════════════════════════════════════════════════
 *  代码结构
 * ═══════════════════════════════════════════════════════════════════════════
 *
 *   §1  构造函数
 *   §2  declareParams / loadParams
 *   §3  setupInterfaces
 *   §4  obstacleInfoCallback / odomCallback（仅缓存）
 *   §5  computeSideSummary：原始数据 → 开阔率快照（含基线动态更新）
 *   §6  updateSideChannel：单侧状态机评估
 *   §7  evaluate：定时器主循环
 *   §8  main
 */

 #include "obstacle_dect/branch_detector_node.hpp"

 #include <algorithm>   // std::nth_element, std::sort, std::clamp
 #include <chrono>      // std::chrono::milliseconds
 #include <cmath>       // std::isfinite
 #include <vector>
 
 namespace obstacle_dect {
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  §1  构造函数
 // ─────────────────────────────────────────────────────────────────────────────
 
 /**
  * 节点构造：加载参数、建立订阅/发布/定时器，并启动首次模式切换延时窗口。
  */
 BranchDetectorNode::BranchDetectorNode(const rclcpp::NodeOptions& options)
     : Node("branch_detector_node", options)
 {
     declareParams();
    loadParams();

    setupInterfaces();

    armTransitionDelay();

    const char * opp_wall_str;
     if (require_opposite_wall_) {
         opp_wall_str = "required";
     } else {
         opp_wall_str = "ignored";
     }
 
    RCLCPP_INFO(get_logger(),
        "BranchDetectorNode started (always watch both sides). "
        "freq=%dHz, transition_delay=%.2fs, branch_F/M/R=%.0f/%.0f/%.0f°, baseline:ema=%.2f trim=%.2f minN=%d, "
        "thr=clamp(%.2fxbase, %.2f~%.2f), enter:F>%.2f&arc>%.1f° persist=%d, "
        "crossing:M>%.2f, exiting:M<%.2f, exit:R<%.2f persist=%d, "
        "opposite_wall=%s(<%.2fm)",
        frequency_,
        transition_delay_sec_,
        branch_front_span_deg_, branch_mid_span_deg_, branch_rear_span_deg_,
        baseline_ema_alpha_, baseline_trim_ratio_,
         baseline_min_samples_,
         dist_factor_, dist_min_, dist_max_,
         enter_front_open_ratio_, enter_min_arc_deg_, enter_persist_frames_,
         crossing_mid_open_ratio_,
         exiting_mid_close_ratio_,
         exit_rear_close_ratio_, exit_persist_frames_,
         opp_wall_str, opposite_wall_max_);
 }
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  §2  declareParams / loadParams
 // ─────────────────────────────────────────────────────────────────────────────
 
 /**
  * 把所有参数 declare 一次（含默认值）。yaml 里覆盖的值会在 loadParams() 里生效。
  *
  * ── 节点控制 ──
  *   frequency : 状态机评估 Hz（与雷达帧率同阶量级）
  *   transition_delay_sec : 进入巡线模式后，延时 N 秒再开始处理第一帧
  *
  * ── 分支带几何 ──
  *   branch_front_span_deg / branch_mid_span_deg / branch_rear_span_deg :
  *       F/M/R 三档角宽（°）；M 半角 = mid_span/2，|alpha|<=半角为 M，否则分到 F/R
  *
  * ── 动态基线 ──
  *   dist_factor             : 阈值倍数：thr = factor * baseline
  *   dist_min / dist_max     : 阈值上下限（防极端基线把阈值带飞）
  *   baseline_ema_alpha      : EMA 平滑系数（越大越跟手，0.1~0.3 较稳）
  *   baseline_trim_ratio     : 排序后两端各砍掉的比例（0.20 = 各砍 20%）
  *   baseline_min_samples    : M 子带至少这么多有限样本才允许更新基线
  *
  * ── 状态机阈值（与之前一致）──
  *   enter_front_open_ratio  : 进入 ENTERING 要求 F 子带 open/valid 的比例阈值
  *   enter_min_arc_deg       : 整带最长连续开口角度跨度阈值
  *   enter_persist_frames    : ENTERING 进入需要的连续满足帧数
  *   crossing_mid_open_ratio : ENTERING → CROSSING 的 M 子带阈值
  *   exiting_mid_close_ratio : CROSSING → EXITING 的 M 子带回落阈值
  *   exit_rear_close_ratio   : EXITING → NONE 的 R 子带回落阈值
  *   exit_persist_frames     : EXITING → NONE 的连续满足帧数
  *   max_entering_dist       : ENTERING 阶段最大行驶距离（m），预留里程兜底
  *   max_crossing_dist       : CROSSING 阶段最大行驶距离（m），预留里程兜底
  *
  * ── 守门 ──
  *   require_opposite_wall   : 是否要求对侧仍能看到墙
  *   opposite_wall_max       : 对侧 obs_min_dist 必须 < 此值
  *
  * ── Topic ──
  */
 void BranchDetectorNode::declareParams()
 {
     // ── 节点控制 ──
     declare_parameter("frequency", 10);
     declare_parameter("transition_delay_sec", 1.5);

     // ── F/M/R 分支带子带角宽（°）──
     declare_parameter("branch_front_span_deg", 35.0);
     declare_parameter("branch_mid_span_deg",   20.0);
     declare_parameter("branch_rear_span_deg",  35.0);

     // ── 动态基线与 open 阈值 ──
     declare_parameter("dist_factor",          1.6);
     declare_parameter("dist_min",             0.50);
    declare_parameter("dist_max",             1.20);
    declare_parameter("baseline_ema_alpha",   0.20);
     declare_parameter("baseline_trim_ratio",  0.20);
     declare_parameter("baseline_min_samples", 5);

     // ── 状态机几何 / 里程阈值 ──
     declare_parameter("enter_front_open_ratio", 0.60);
     declare_parameter("enter_min_arc_deg",      25.0);
     declare_parameter("enter_persist_frames",   3);
 
     declare_parameter("crossing_mid_open_ratio", 0.40);
     declare_parameter("exiting_mid_close_ratio", 0.20);
     declare_parameter("exit_rear_close_ratio", 0.20);
     declare_parameter("exit_persist_frames",   5);
     declare_parameter("max_entering_dist",     0.6);
     declare_parameter("max_crossing_dist",     1.5);

     // ── 守门与 Topic ──
     declare_parameter("require_opposite_wall", true);
     declare_parameter("opposite_wall_max",     0.80);
 
     declare_parameter("obstacle_info_topic",  std::string("/sidesObsMinDist"));
     declare_parameter("odom_topic",           std::string("/wheel_absolute_odom"));
    declare_parameter("branch_info_topic",       std::string("/branch/info"));
    declare_parameter("operation_mode_topic",    std::string("/output/sbus/operation_mode"));
    // declare_parameter("operation_mode_topic",    std::string("/robot/control/operation_mode"));
}
 
 /**
  * 从 ROS 参数服务器读取 yaml 配置到成员变量。
  * branch_mid_half_deg_ 由 branch_mid_span_deg_ / 2 自动推导，供 F/M/R 划分使用。
  */
 void BranchDetectorNode::loadParams()
 {
     // 节点控制
     get_parameter("frequency", frequency_);
     get_parameter("transition_delay_sec", transition_delay_sec_);

     // F/M/R 角宽 → 推导 M 半角
     get_parameter("branch_front_span_deg", branch_front_span_deg_);
     get_parameter("branch_mid_span_deg",   branch_mid_span_deg_);
     get_parameter("branch_rear_span_deg",  branch_rear_span_deg_);
     branch_mid_half_deg_ = branch_mid_span_deg_ * 0.5;

     // 动态基线
     get_parameter("dist_factor",          dist_factor_);
     get_parameter("dist_min",             dist_min_);
    get_parameter("dist_max",             dist_max_);
    get_parameter("baseline_ema_alpha",   baseline_ema_alpha_);
     get_parameter("baseline_trim_ratio",  baseline_trim_ratio_);
     get_parameter("baseline_min_samples", baseline_min_samples_);

     // 状态机阈值
     get_parameter("enter_front_open_ratio", enter_front_open_ratio_);
     get_parameter("enter_min_arc_deg",      enter_min_arc_deg_);
     get_parameter("enter_persist_frames",   enter_persist_frames_);
 
     get_parameter("crossing_mid_open_ratio", crossing_mid_open_ratio_);
     get_parameter("exiting_mid_close_ratio", exiting_mid_close_ratio_);
 
     get_parameter("exit_rear_close_ratio", exit_rear_close_ratio_);
     get_parameter("exit_persist_frames",   exit_persist_frames_);
     get_parameter("max_entering_dist",     max_entering_dist_);
     get_parameter("max_crossing_dist",     max_crossing_dist_);

     // 守门与 Topic
     get_parameter("require_opposite_wall", require_opposite_wall_);
     get_parameter("opposite_wall_max",     opposite_wall_max_);
 
     get_parameter("obstacle_info_topic",  obstacle_info_topic_);
     get_parameter("odom_topic",           odom_topic_);
     get_parameter("branch_info_topic",    branch_info_topic_);
     get_parameter("operation_mode_topic",  operation_mode_topic_);
}
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  §3  setupInterfaces
 // ─────────────────────────────────────────────────────────────────────────────
 
 /**
  * 创建 ROS 接口：订阅 ObstacleInfo / 里程计 / operation_mode，
  * 发布 BranchInfo，并以 frequency_ 注册 evaluate() 定时器。
  */
 void BranchDetectorNode::setupInterfaces()
 {
     rclcpp::QoS qos(rclcpp::KeepLast(10));

     // 感知层输出的侧向障碍 + 分支带原始 (alpha, perp_dist)
     obstacle_info_sub_ = create_subscription<ObstacleInfo>(
         obstacle_info_topic_,
         qos,
         std::bind(&BranchDetectorNode::obstacleInfoCallback,
                   this,
                   std::placeholders::_1));

     // 沿管道累计里程，计算分支事件内 traveled_distance
     odom_sub_ = create_subscription<std_msgs::msg::Float64>(
         odom_topic_,
         qos,
         std::bind(&BranchDetectorNode::odomCallback,
                   this,
                   std::placeholders::_1));

    // 1=左巡线 2=中 3=右；非 1/2/3 时抑制检测
    operation_mode_sub_ = create_subscription<std_msgs::msg::Int32>(
        operation_mode_topic_,
        qos,
        std::bind(&BranchDetectorNode::operationModeCallback,
                  this,
                  std::placeholders::_1));

     // 分支结论：detected + side + 调试用开阔率
     branch_info_pub_ = create_publisher<BranchInfo>(branch_info_topic_, qos);

     // 定时驱动 evaluate()，默认 10Hz
     int period_ms = 1000 / std::max(1, frequency_);
     if (period_ms < 10) {
         period_ms = 10;
     }
 
     timer_ = create_wall_timer(
         std::chrono::milliseconds(period_ms),
         std::bind(&BranchDetectorNode::evaluate, this));
 }
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  §4  订阅回调（只缓存）
 // ─────────────────────────────────────────────────────────────────────────────
 
 /**
  * 感知结果回调：仅缓存最新一帧 ObstacleInfo（含分支带 alphas / perp_dists），
  * 不做判定；由 evaluate() 定时器统一处理。
  */
 void BranchDetectorNode::obstacleInfoCallback(const ObstacleInfo::SharedPtr msg)
 {
     last_obstacle_info_ = *msg;       // 整体拷贝（数组也会复制，每帧 < 1KB）
     have_obstacle_info_ = true;
 }
 
 /**
  * 里程计回调：缓存沿管程累计距离，用于分支事件中计算 traveled_distance。
  */
 void BranchDetectorNode::odomCallback(const std_msgs::msg::Float64::SharedPtr msg)
 {
     current_distance_ = msg->data;
     have_odom_        = true;
 }
 
/**
 * 当前 operation_mode 是否允许跑分支检测。
 *
 * @return true  仅当 mode 为 1/2/3（左/中/右巡线清扫）
 * @return false mode=0 手动/待机，或 4/5 调头等
 */
bool BranchDetectorNode::isBranchDetectionEnabled() const
{
    return operation_mode_ >= 1 && operation_mode_ <= 3;
}

/**
 * operation_mode 切换回调：根据进入/退出巡线或切换巡线侧，
 * 复位状态机、可选重置基线，并启动/取消 transition_delay。
 */
void BranchDetectorNode::operationModeCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
    const int32_t mode_now = msg->data;
    const bool was_enabled = isBranchDetectionEnabled();

    operation_mode_      = mode_now;
    have_operation_mode_ = true;

    const bool enabled_now = isBranchDetectionEnabled();
    // ── 退出巡线：暂停检测，清状态机 + 基线 ──
    if (was_enabled && !enabled_now) {
        // 进入调头（mode=5）或手动（mode=0）：
        // reset_baseline=true，清除 baseline_inited，
        // 避免调头旋转期间 M 子带采到无效数据污染基线。
        resetSideChannels(/*reset_baseline=*/true);
        transition_delay_armed_ = false;
        RCLCPP_INFO(get_logger(),
            "[Branch] operation_mode %d -> %d, pause detection (state machine + baseline reset)",
            last_operation_mode_, mode_now);
    // ── 进入巡线：复位后启动 transition_delay ──
    } else if (!was_enabled && enabled_now) {
        // 调头 / 手动结束，恢复巡线：
        // reset_baseline=true，让 transition_delay 后的第一帧重新初始化侧距基线。
        resetSideChannels(/*reset_baseline=*/true);
        armTransitionDelay();
        RCLCPP_INFO(get_logger(),
            "[Branch] operation_mode %d -> %d, resume detection "
            "(baseline reset, wait %.2fs before first frame)",
            last_operation_mode_, mode_now, transition_delay_sec_);
    // ── 巡线侧切换（1↔2↔3）：左右物理意义变化，同样重置基线并延时 ──
    } else if (was_enabled && enabled_now && last_operation_mode_ != mode_now) {
        // 巡线侧切换（如 1<->3）：左右物理意义对调，旧基线同样不可信。
        resetSideChannels(/*reset_baseline=*/true);
        armTransitionDelay();
        RCLCPP_INFO(get_logger(),
            "[Branch] operation_mode %d -> %d, patrol mode changed "
            "(baseline reset, wait %.2fs before first frame)",
            last_operation_mode_, mode_now, transition_delay_sec_);
    }

    last_operation_mode_ = mode_now;
}

/**
 * 启动「模式切换后的等待窗口」计时。
 *
 * 调用时机：从非巡线进入 1/2/3，或在 1/2/3 之间切换巡线侧时（见 operationModeCallback）。
 * 在 transition_delay_sec_ 内，evaluate() 只发布抑制消息，不跑基线/状态机，
 * 避免刚切模式时雷达姿态未稳、第一帧就把侧距学偏。
 */
void BranchDetectorNode::armTransitionDelay()
{
    transition_start_time_ = now();
    // delay<=0 表示不等待，等价于立即允许处理第一帧
    transition_delay_armed_ = (transition_delay_sec_ > 0.0);
}

/**
 * 当前是否仍处于启动延时窗口内。
 *
 * @return true  → 尚未满 transition_delay_sec_，evaluate 应跳过正常检测
 * @return false → 未武装延时、或延时已结束、或参数为 0，可处理第一帧
 */
bool BranchDetectorNode::isInTransitionDelay() const
{
    if (!transition_delay_armed_ || transition_delay_sec_ <= 0.0) {
        return false;
    }
    return (now() - transition_start_time_).seconds() < transition_delay_sec_;
}

/**
 * 将左右通道状态机复位到 ST_NONE，并清零各持久计数。
 *
 * @param reset_baseline  true：同时清除 baseline_inited（调头/切巡线侧/恢复巡线），
 *                        下一帧用 M 子带修剪均值重新初始化侧距；
 *                        false：仅复位状态机，保留已学到的 baseline_dist（暂停检测时不用）。
 */
void BranchDetectorNode::resetSideChannels(bool reset_baseline)
{
    auto reset_one = [reset_baseline](SideChannel& ch) {
        ch.state               = ST_NONE;
        ch.enter_persist       = 0;   // 进入条件连续帧计数
        ch.mid_persist         = 0;   // 横穿条件连续帧计数
        ch.exiting_persist     = 0;   // 离开迹象连续帧计数
        ch.exit_persist        = 0;   // 完全离开连续帧计数
        ch.lost_entry_persist  = 0;   // ENTERING 时丢失进入条件的连续帧（预留）
        ch.entry_distance      = 0.f;
        ch.estimated_width_deg = 0.f;
        ch.baseline_frozen     = false;
        if (reset_baseline) {
            // 调头（mode=5）或巡线侧切换时必须重置基线：
            //   ① 调头过程中机器人旋转，M 子带大量射线打到正前/正后方，
            //      perp_dist 完全不代表"侧墙距离"，继续使用旧 baseline
            //      会导致调头结束后阈值偏低 → 误判分支开口。
            //   ② 左右巡线切换后，"本侧"和"对侧"物理意义对调，
            //      旧 baseline 同样不可信。
            // 清除 inited 后，computeSideSummary 在下一帧遇到足够的
            // M 子带样本时会直接用修剪均值初始化，而非 EMA 渐进更新。
            ch.baseline_inited = false;
            // baseline_dist 保留默认值 (0.30m) 作为冷启动兜底，不清零。
        }
    };
    reset_one(left_);
    reset_one(right_);
}

/**
 * 发布「抑制」版 BranchInfo：detected=false，side=NONE，开阔率等调试字段全清零。
 *
 * 用于非巡线模式、启动延时期间，避免控制层读到上一帧的分支结论或半成品特征。
 */
void BranchDetectorNode::publishSuppressedBranchInfo()
{
    branch_info_out_.header.stamp    = now();
    branch_info_out_.header.frame_id = "base_link";

    // ── 核心结论：全部置为「未检测到分支」 ──
    branch_info_out_.detected        = false;              // 无活跃分支事件
    branch_info_out_.side            = BranchInfo::SIDE_NONE;  // 0=无侧
    branch_info_out_.estimated_width_deg = 0.0f;           // 开口角宽（度），未触发时不记录
    branch_info_out_.traveled_distance   = 0.0f;           // 进入分支后的行驶距离（m）

    // ── 左右侧 F/M/R 开阔率与角跨度：抑制期清零，不携带上一帧特征 ──
    branch_info_out_.left_front_open_ratio  = 0.0f;        // 左前子带 open/valid
    branch_info_out_.left_mid_open_ratio    = 0.0f;        // 左中子带 open/valid
    branch_info_out_.left_rear_open_ratio   = 0.0f;        // 左后子带 open/valid
    branch_info_out_.left_max_arc_deg       = 0.0f;        // 左侧最长连续开口角跨度（°）
    branch_info_out_.right_front_open_ratio = 0.0f;        // 右前子带 open/valid
    branch_info_out_.right_mid_open_ratio   = 0.0f;        // 右中子带 open/valid
    branch_info_out_.right_rear_open_ratio  = 0.0f;        // 右后子带 open/valid
    branch_info_out_.right_max_arc_deg      = 0.0f;        // 右侧最长连续开口角跨度（°）

    branch_info_pub_->publish(branch_info_out_);
}
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  §5  computeSideSummary：原始数据 → 开阔率快照
 // ─────────────────────────────────────────────────────────────────────────────
 
 /**
  * 单侧分支带处理（左右各跑一份相同逻辑）。
  *
  * 输入：alphas / perp_dists（长度相同，按雷达扫描原序）
  * 输出：本帧的 SideOpenSummary
  *
  * 处理步骤：
  *   ① 收集 M 子带（|alpha| <= mid_half）的有限 perp_dist 样本
  *   ② 如果未冻结且样本数充足，做修剪均值 → EMA 更新 ch.baseline_dist
  *   ③ 计算阈值 thr = clamp(factor * baseline, min, max)
  *   ④ 顺序遍历每条射线：
  *        - 按 alpha 与 mid_half 比较，决定射线归 F / M / R
  *        - 用 perp_dist 与 thr 比较，决定射线 open / 合
  *        - 累加各档计数；同时跟踪整带的"最长连续 open 段"
  *   ⑤ 把 6 个计数压成 3 个 0~1 比率写到 out
  *
  * 设计要点：
  *   - 数组里 alpha 是单调的（左侧递减、右侧递增），不需要排序，跟踪
  *     "最长连续段"时只看相邻射线即可。
  *   - inf 的 perp_dist 一律算 open（远超任何阈值，自然大于 thr）。
  *   - 冻结期间不再更新 baseline_dist，但仍然用现有 baseline 做判定。
  */
 void BranchDetectorNode::computeSideSummary(SideChannel& ch,  // 本侧通道状态（含基线距离与冻结标志）
                                             const std::vector<float>& alphas,  // 各射线在分支带内的角度（与 perp 一一对应）
                                             const std::vector<float>& perp_dists,  // 各射线到侧向障碍的垂直距离
                                             SideOpenSummary& out)  // 输出：本帧开阔率快照与阈值等
 {
     out = SideOpenSummary{};  // 默认构造输出，各计数字段归零，避免残留上一帧统计
     out.baseline_frozen = ch.baseline_frozen;  // 把通道内「基线是否冻结」复制到快照，便于外部读取
 
     const size_t N = alphas.size();  // 射线条数（以 alpha 向量长度为准）
     if (N == 0 || perp_dists.size() != N) {  // 无扫描数据，或与垂直距离数组长度不一致
         out.threshold_m = static_cast<float>(std::clamp(  // 仍输出一帧可用的横向距离阈值（米）
             dist_factor_ * static_cast<double>(ch.baseline_dist),  // 基线乘以距离因子得到原始阈值
             dist_min_, dist_max_));  // 再限制在参数配置的最小、最大距离之间
         return;  // 无法做分带统计，提前返回
     }
 
     // ── ① 收集 M 子带的有限 perp_dist 作为基线观测样本 ────────────────
     std::vector<float> mid_samples;  // 存放「中间子带」内有效距离的临时缓冲
     mid_samples.reserve(N);  // 预分配容量，避免循环中反复扩容
 
     const float mid_half = static_cast<float>(branch_mid_half_deg_);  // 中间子带半角（度），来自 ROS 参数
    for (size_t i = 0; i < N; ++i) {  // 按雷达原序逐条射线处理
        const float a = alphas[i];  // 当前射线的 alpha 角
        if (std::fabs(a) <= mid_half) {  // 落在中间子带（|alpha| 不超过半宽）
            const float p = perp_dists[i];  // 该射线对应的垂直距离
            if (std::isfinite(p) && p > 0.0f) {  // 排除 inf/nan 与非正数，只采可信有限距离
                mid_samples.push_back(p);  // 记入用于基线估计的样本集
            }
        }
    }

    // ── ② 在未冻结、样本数够的情况下，更新 baseline_dist ─────────────
    if (!ch.baseline_frozen &&  // 未处于事件冻结期，才允许基线随环境漂移
        static_cast<int>(mid_samples.size()) >= baseline_min_samples_)  // 样本量达到配置的最小条数
    {
        std::sort(mid_samples.begin(), mid_samples.end());  // 升序排序，便于两端修剪

        const size_t M = mid_samples.size();  // 排序后样本个数
        size_t lo = static_cast<size_t>(M * baseline_trim_ratio_);  // 从下端丢弃的比例换算成起始下标
        size_t hi = M - lo;  // 从上端对称丢弃，得到保留区间上界（开区间用 hi）
        if (hi <= lo) {  // 样本太少或 trim 过大，导致有效区间为空或退化
            lo = 0;  // 回退为全保留区间左端
            hi = M;  // 右端取到末尾，避免除零或空区间
        }

        double sum = 0.0;  // 保留区间内距离之和（双精度累加）
        for (size_t i = lo; i < hi; ++i) {  // 仅对修剪后的中间段求和
            sum += static_cast<double>(mid_samples[i]);  // 累加第 i 个样本
        }
        const double trimmed_mean = sum / static_cast<double>(hi - lo);  // 修剪均值 = 和 / 保留个数

        if (!ch.baseline_inited) {  // 首帧或从未成功初始化过基线
            ch.baseline_dist  = static_cast<float>(trimmed_mean);  // 直接用修剪均值作为初始基线
            ch.baseline_inited = true;  // 标记基线已初始化，之后走 EMA
        } else {
            const double prev   = static_cast<double>(ch.baseline_dist);  // 上一帧基线（双精度）
            const double a_ema  = baseline_ema_alpha_;  // EMA 平滑系数（新观测权重）
            const double smooth = a_ema * trimmed_mean + (1.0 - a_ema) * prev;  // 指数滑动平均更新
            ch.baseline_dist    = static_cast<float>(smooth);  // 写回通道状态中的基线距离
        }
    }
    // 否则：baseline 保持不变（冻结期间，或样本不足时）

    // ── ③ 算本帧用的阈值 thr ──────────────────────────────────────────
     const double base_d = static_cast<double>(ch.baseline_dist);  // 当前基线转为 double 参与 clamp
     const double thr_d  = std::clamp(dist_factor_ * base_d, dist_min_, dist_max_);  // 因子缩放后再限幅
     const float  thr    = static_cast<float>(thr_d);  // 阈值转 float，与射线距离同类型比较
     out.threshold_m     = thr;  // 写入输出快照，供状态机与其它模块使用
 
     // ── ④ 单射线分档 + open 判定 + 最长连续段跟踪 ─────────────────────
     //
     // "最长连续段"实现说明：
     //   遍历相邻 (alpha[i-1], alpha[i])，若两条都 open 就把
     //   |alpha[i] - alpha[i-1]| 累加到当前 run_arc，并取本侧 max；
     //   若有任一条不 open 就把 run_arc 清零。这样不需要存"段起点"
     //   也能算出最长开口跨度。
     float run_arc = 0.0f;  // 当前连续「开口」射线在角度轴上累计的跨度（度）
     float max_arc = 0.0f;  // 遍历过程中见到的最大连续跨度
     bool  prev_open = false;  // 上一条射线是否判定为 open
     float prev_alpha = 0.0f;  // 上一条射线的 alpha，用于与当前条求角差
 
     for (size_t i = 0; i < N; ++i) {  // 再次逐射线：分档计数 + 连续段
         const float a = alphas[i];  // 当前射线角度
         const float p = perp_dists[i];  // 当前射线垂直距离
 
         const bool is_open = !std::isfinite(p) || (p > thr);  // 无有效回波或距离大于阈值视为「开阔」
 
         const float abs_a = std::fabs(a);  // 用绝对角与 mid_half 比较做子带划分
         if (abs_a <= mid_half) {  // 中间子带 M
             ++out.mid_valid;  // 中间子带有效射线计数 +1
             if (is_open) ++out.mid_open;  // 若开阔，中间子带开阔计数 +1
         } else if (a > mid_half) {  // 前方子带 F（alpha 偏大一侧）
             ++out.front_valid;  // 前子带有效计数 +1
             if (is_open) ++out.front_open;  // 前子带开阔计数 +1
         } else {  // a < -mid_half，后方子带 R
             ++out.rear_valid;  // 后子带有效计数 +1
             if (is_open) ++out.rear_open;  // 后子带开阔计数 +1
         }
 
         if (is_open) {  // 当前条为 open，尝试延长或新开一段 run
             if (prev_open) {  // 与上一条同为 open，属于同一段连续开口
                 run_arc += std::fabs(a - prev_alpha);  // 累加相邻两射线之间的角度间隔
                 if (run_arc > max_arc) max_arc = run_arc;  // 更新全局最长跨度
             } else {  // 本段的第一条 open，run 从 0 开始计
                 run_arc = 0.0f;  // 单点段在「角跨度」意义上长度为 0
                 if (run_arc > max_arc) max_arc = run_arc;  // 与 max 比较（保持逻辑对称，此处不增 max）
             }
         } else {  // 当前条非 open，连续段被打断
             run_arc = 0.0f;  // 清零当前 run，等待下一段 open 再累积
         }
 
         prev_open  = is_open;  // 为下一轮迭代保存本条的 open 标志
         prev_alpha = a;  // 保存本条 alpha 供下一条算角差
     }
 
     out.max_arc_deg = max_arc;  // 输出本侧观测到的最长连续开阔角跨度（度）
 
     // ── ⑤ 把计数压成比率 ────────────────────────────────────────────
     auto safe_ratio = [](uint16_t open, uint16_t valid) -> float {  // 局部函数：开阔数 / 有效数，防除零
         if (valid == 0) return 0.0f;  // 无有效射线时比率定义为 0
         return static_cast<float>(open) / static_cast<float>(valid);  // 转为 float 做除法
     };
     out.front_open_ratio = safe_ratio(out.front_open, out.front_valid);  // 前子带开阔比例 ∈ [0,1]
     out.mid_open_ratio   = safe_ratio(out.mid_open,   out.mid_valid);  // 中间子带开阔比例
     out.rear_open_ratio  = safe_ratio(out.rear_open,   out.rear_valid);  // 后子带开阔比例
 }
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  §6  updateSideChannel：单侧状态机评估
 // ─────────────────────────────────────────────────────────────────────────────
 
 /**
  * 单侧通道帧级评估：几何信号 + 持久计数驱动状态机。
  *
  * 状态流转：NONE → ENTERING → CROSSING → EXITING → NONE
  *   - NONE→ENTERING：F 开阔 + max_arc 够大 + 对侧有墙，连续 enter_persist_frames 帧
  *   - ENTERING→CROSSING：M 子带开阔，连续 2 帧
  *   - CROSSING→EXITING：M 收束且 R 仍开，连续 2 帧
  *   - EXITING→NONE：M/R 均收束，连续 exit_persist_frames 帧
  *
  * 守门：仅「对侧仍能看到墙」（可关）；不要求前方畅通——L 形弯时前方本就有墙。
  * 进入事件后 baseline_frozen=true，回到 NONE 立即解冻。
  *
  * @param ch                    本侧通道状态
  * @param s                     本帧开阔率快照（computeSideSummary 输出）
  * @param opposite_obs_min_dist 对侧最近障碍距离（m），用于 gate_pass
  */
 void BranchDetectorNode::updateSideChannel(SideChannel& ch,  // 本侧通道：状态、持久计数、事件记录等
                                            const SideOpenSummary& s,  // 本帧由 computeSideSummary 得到的开阔率快照
                                            float opposite_obs_min_dist)  // 对侧障碍最近距离（米），用于「对侧有墙」守门
 {
     bool gate_pass;  // 是否通过「对侧仍有墙」守门（决定是否允许从空闲进入探测）
     if (!require_opposite_wall_) {  // 参数关闭「必须对侧有墙」时
         gate_pass = true;  // 不检查对侧，守门恒通过
     } else if (opposite_obs_min_dist > 0.05f &&  // 对侧有有效读数且大于噪声下限（米）
                opposite_obs_min_dist < static_cast<float>(opposite_wall_max_)) {  // 且足够近，认为对侧仍有墙
         gate_pass = true;  // 满足几何条件，允许分支入口逻辑
     } else {
         gate_pass = false;  // 对侧过远或无效，禁止新一次「进入分支」判定链
     }
 
     const bool entry_signal_now =  // 本帧是否满足「开始进入分支带」的瞬时几何条件
         gate_pass &&  // 先过守门
         (s.front_open_ratio >= static_cast<float>(enter_front_open_ratio_)) &&  // 前方子带足够开阔
         (s.max_arc_deg      >= static_cast<float>(enter_min_arc_deg_));  // 连续开阔角跨度达到进入阈值（度）
 
     const bool crossing_signal_now =  // 是否表现为「正在横穿」开口（中间带很开）
         (s.mid_open_ratio >= static_cast<float>(crossing_mid_open_ratio_));
 
     const bool exiting_signal_now =  // 是否出现「准备离开开口」的中间带收束 + 后方仍较开
         (s.mid_open_ratio  <  static_cast<float>(exiting_mid_close_ratio_)) &&  // 中间子带开阔比例已低于退出中阈值
         (s.rear_open_ratio >= static_cast<float>(crossing_mid_open_ratio_));  // 后方仍保持较高开阔（像尾部还在口内）
 
     const bool exit_signal_now =  // 是否满足「完全离开分支」：中带闭、后带也收
         (s.mid_open_ratio  < static_cast<float>(exiting_mid_close_ratio_)) &&  // 中间仍判定为「闭合」一侧
         (s.rear_open_ratio < static_cast<float>(exit_rear_close_ratio_));  // 后方开阔比例也低于离开阈值
 
     if (entry_signal_now) ++ch.enter_persist;  // 进入条件连续满足则累加持久帧计数
     else                  ch.enter_persist = 0;  // 任一帧不满足则清零，抗抖
 
     switch (ch.state) {  // 按当前单侧状态分支
         case ST_NONE: {  // 空闲：未认定在分支事件中
             if (ch.enter_persist >= enter_persist_frames_) {  // 进入信号已连续足够多帧
                 ch.state               = ST_ENTERING;  // 转入「正在进入」
                 ch.entry_distance      = static_cast<float>(current_distance_);  // 记录触发时沿管程位置
                 ch.estimated_width_deg = s.max_arc_deg;  // 用本帧最大开阔角弧估计分支开口宽度
                 ch.mid_persist         = 0;  // 后续横穿计数从零开始
                 ch.exiting_persist     = 0;  // 退出相关计数清零
                 ch.exit_persist        = 0;
 
                 ch.baseline_frozen = true;  // 进入事件后冻结基线，避免开口把基线拉远导致阈值失真
             }
             break;  // 结束 ST_NONE 分支
         }
 
         case ST_ENTERING: {  // 已进入口部，等待横穿特征稳定
             if (crossing_signal_now) ++ch.mid_persist;  // 横穿信号为真则累加
             else                     ch.mid_persist = 0;  // 否则清零
             if (ch.mid_persist >= 2) {  // 连续 2 帧横穿特征成立
                 ch.state           = ST_CROSSING;  // 认为已在开口内横穿
                 ch.exiting_persist = 0;  // 为 ST_CROSSING / ST_EXITING 准备干净计数
                 ch.exit_persist    = 0;
             }
             break;
         }
 
         case ST_CROSSING: {  // 在分支开口内移动
             if (exiting_signal_now) ++ch.exiting_persist;  // 出现离开口迹象则累加
             else                    ch.exiting_persist = 0;  // 否则清零
             if (ch.exiting_persist >= 2) {  // 连续 2 帧满足「正在离开」几何
                 ch.state        = ST_EXITING;  // 转入离开阶段
                 ch.exit_persist = 0;  // 最终退出确认计数从零开始
             }
             break;
         }
 
         case ST_EXITING: {  // 正在离开分支区域
             if (exit_signal_now) ++ch.exit_persist;  // 强退出条件满足则累加
             else                 ch.exit_persist = 0;  // 否则清零
             if (ch.exit_persist >= exit_persist_frames_) {  // 连续多帧确认已完全离开
                 ch.state           = ST_NONE;  // 回到空闲，可再次检测新分支
                 ch.enter_persist   = 0;  // 所有持久计数复位
                 ch.mid_persist     = 0;
                 ch.exiting_persist = 0;
                 ch.exit_persist    = 0;
 
                 ch.baseline_frozen = false;  // 事件结束解冻基线，恢复随环境更新
             }
             break;
         }
     }
 }
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  §7  evaluate：定时器主循环
 // ─────────────────────────────────────────────────────────────────────────────
 
/**
 * 定时器主循环（默认 10Hz）：分支检测流水线入口。
 *
 * 流程：
 *   ① 无 ObstacleInfo → 直接返回（不发布）
 *   ② 非巡线 / 未收到 mode → publishSuppressedBranchInfo
 *   ③ 模式切换延时中 → publishSuppressedBranchInfo
 *   ④ computeSideSummary（左右）→ updateSideChannel（左右）
 *   ⑤ 拼装 detected/side、里程、调试字段 → 发布 /branch/info
 *   ⑥ detected 或 side 变化时打 INFO 日志
 */
void BranchDetectorNode::evaluate()
{
    // ── ① 等待第一帧雷达数据 ─────────────────────────────────────────
    if (!have_obstacle_info_) {
        return;
    }

    // ── ①b 非巡线模式（operation_mode 非 1/2/3）：不跑基线/状态机 ───
    if (!have_operation_mode_ || !isBranchDetectionEnabled()) {
        publishSuppressedBranchInfo();
        return;
    }

    // ── ①c 模式切换后的启动延时：延时结束前不处理第一帧 ─────────────
    if (isInTransitionDelay()) {
        publishSuppressedBranchInfo();
        return;
    }
    // transition_delay 刚结束的"第一帧"：兜底确保 baseline_inited 已清除，
    // 让 computeSideSummary 用修剪均值直接初始化，而非 EMA 渐进更新。
    // （正常路径下 resetSideChannels(true) 已经清过；此处防止极端时序竞态。）
    if (transition_delay_armed_) {
        left_.baseline_inited  = false;
        right_.baseline_inited = false;
    }
    transition_delay_armed_ = false;

    const ObstacleInfo & oi = last_obstacle_info_;

    // ── ② 单侧原始数据 → 开阔率快照（含基线动态更新） ──────────────
     SideOpenSummary L_sum, R_sum;
     computeSideSummary(left_,  oi.branch_left_alphas,  oi.branch_left_perp_dists,  L_sum);
     computeSideSummary(right_, oi.branch_right_alphas, oi.branch_right_perp_dists, R_sum);
 
     // ── ③ 左右两侧各跑一次状态机 ────────────────────────────────────
     //
     // 注意"对侧距离"参数怎么传：
     //   评估【左侧】分支时，对侧 = 右侧 → 传 oi.right_obs_min_dist
     //   评估【右侧】分支时，对侧 = 左侧 → 传 oi.left_obs_min_dist
     updateSideChannel(left_,  L_sum, static_cast<float>(oi.right_obs_min_dist));
     updateSideChannel(right_, R_sum, static_cast<float>(oi.left_obs_min_dist));
 
    // ── ④ 拼装两侧综合结论：detected + side ─────────────────────────
    bool left_active  = (left_.state  != ST_NONE);
    bool right_active = (right_.state != ST_NONE);

    branch_info_out_.header.stamp    = now();
    branch_info_out_.header.frame_id = "base_link";
    branch_info_out_.detected        = (left_active || right_active);

    if (left_active && right_active) {
        branch_info_out_.side = BranchInfo::SIDE_BOTH;
    } else if (left_active) {
        branch_info_out_.side = BranchInfo::SIDE_LEFT;
    } else if (right_active) {
        branch_info_out_.side = BranchInfo::SIDE_RIGHT;
    } else {
        branch_info_out_.side = BranchInfo::SIDE_NONE;
    }

     // ── ⑤ 给"有事件"的帧填快照信息 ──────────────────────────────────
     if (branch_info_out_.detected) {
         SideChannel * primary;
         if (left_active && right_active) {
             if (left_.entry_distance <= right_.entry_distance) {
                 primary = &left_;
             } else {
                 primary = &right_;
             }
         } else if (left_active) {
             primary = &left_;
         } else {
             primary = &right_;
         }
 
         branch_info_out_.estimated_width_deg = primary->estimated_width_deg;
 
         if (have_odom_) {
             float now_dist   = static_cast<float>(current_distance_);
             float entry_dist = primary->entry_distance;
             branch_info_out_.traveled_distance = now_dist - entry_dist;
         } else {
             branch_info_out_.traveled_distance = 0.0f;
         }
     } else {
         branch_info_out_.estimated_width_deg = 0.0f;
         branch_info_out_.traveled_distance   = 0.0f;
     }
 
     // ── ⑥ 把原始特征也塞进消息（rosbag 离线分析用）──────────────────
     branch_info_out_.left_front_open_ratio  = L_sum.front_open_ratio;
     branch_info_out_.left_mid_open_ratio    = L_sum.mid_open_ratio;
     branch_info_out_.left_rear_open_ratio   = L_sum.rear_open_ratio;
     branch_info_out_.left_max_arc_deg       = L_sum.max_arc_deg;
     branch_info_out_.right_front_open_ratio = R_sum.front_open_ratio;
     branch_info_out_.right_mid_open_ratio   = R_sum.mid_open_ratio;
     branch_info_out_.right_rear_open_ratio  = R_sum.rear_open_ratio;
     branch_info_out_.right_max_arc_deg      = R_sum.max_arc_deg;
 
     // ── ⑦ 发布消息 ──────────────────────────────────────────────────
     branch_info_pub_->publish(branch_info_out_);
 
     // ── ⑧ 只在 detected/side 发生变化时打日志（避免刷屏）────────────
     bool changed_detected = (branch_info_out_.detected != last_pub_detected_);
     bool changed_side     = (branch_info_out_.side     != last_pub_side_);
     bool changed = (changed_detected || changed_side);
 
     if (changed) {
         const char * prev_side_name = "?";
         if (last_pub_side_ == BranchInfo::SIDE_LEFT)       prev_side_name = "LEFT";
         else if (last_pub_side_ == BranchInfo::SIDE_NONE)  prev_side_name = "NONE";
         else if (last_pub_side_ == BranchInfo::SIDE_RIGHT) prev_side_name = "RIGHT";
         else if (last_pub_side_ == BranchInfo::SIDE_BOTH)  prev_side_name = "BOTH";
 
         const char * cur_side_name = "?";
         if (branch_info_out_.side == BranchInfo::SIDE_LEFT)       cur_side_name = "LEFT";
         else if (branch_info_out_.side == BranchInfo::SIDE_NONE)  cur_side_name = "NONE";
         else if (branch_info_out_.side == BranchInfo::SIDE_RIGHT) cur_side_name = "RIGHT";
         else if (branch_info_out_.side == BranchInfo::SIDE_BOTH)  cur_side_name = "BOTH";
 
         const char * prev_detected_str = last_pub_detected_ ? "TRUE" : "FALSE";
         const char * cur_detected_str  = branch_info_out_.detected      ? "TRUE" : "FALSE";
 
         RCLCPP_INFO(get_logger(),
             "[Branch] detected %s -> %s, side %s -> %s "
             "(L: F=%.2f M=%.2f R=%.2f arc=%.1f° base=%.2fm thr=%.2fm fr=%d | "
             "R: F=%.2f M=%.2f R=%.2f arc=%.1f° base=%.2fm thr=%.2fm fr=%d) "
             "traveled=%.2fm",
             prev_detected_str, cur_detected_str,
             prev_side_name,    cur_side_name,
             L_sum.front_open_ratio, L_sum.mid_open_ratio, L_sum.rear_open_ratio,
             L_sum.max_arc_deg,
             left_.baseline_dist, L_sum.threshold_m,
             static_cast<int>(L_sum.baseline_frozen),
             R_sum.front_open_ratio, R_sum.mid_open_ratio, R_sum.rear_open_ratio,
             R_sum.max_arc_deg,
             right_.baseline_dist, R_sum.threshold_m,
             static_cast<int>(R_sum.baseline_frozen),
             branch_info_out_.traveled_distance);
 
         last_pub_detected_ = branch_info_out_.detected;
         last_pub_side_     = branch_info_out_.side;
     }
 }
 
 }  // namespace obstacle_dect
 
 // ─────────────────────────────────────────────────────────────────────────────
 //  §8  main
 // ─────────────────────────────────────────────────────────────────────────────
 
 /** 进程入口：初始化 ROS2，spin branch_detector_node。 */
 int main(int argc, char ** argv)
 {
     rclcpp::init(argc, argv);
 
     std::shared_ptr<obstacle_dect::BranchDetectorNode> node =
         std::make_shared<obstacle_dect::BranchDetectorNode>();
 
     rclcpp::spin(node);
 
     rclcpp::shutdown();
     return 0;
 }
 