#pragma once

/**
 * @file obstacle_perception_node.hpp
 * @brief 统一激光雷达障碍物感知节点
 *
 * 本文件包含该节点所需的全部类型定义与类声明：
 *   1. PerceptionSlopeFilter   —— 自适应截止频率斜率滤波器（One Euro Filter 变体）
 *   2. ZoneConfig / ZoneResult —— 角度分区器的配置与输出结构体
 *   3. ScanZoneClassifier      —— 激光雷达扫描点角度分区器（纯 C++，无 ROS 依赖）
 *   4. WallAngleEstimator      —— 管道壁偏转角估计器（纯 C++，无 ROS 依赖）
 *   5. ObstaclePerceptionNode  —— ROS2 节点类声明
 *
 * 话题订阅：
 *   - scan_topic（默认 "/scan"）：激光雷达原始扫描数据
 *
 * 话题发布：
 *   - output_topic（默认 "/obstacle/perception"）：完整感知结果（ObstacleInfo）
 *   - bridge_topic（默认 "/sidesObsMinDist"）：向后兼容桥接，供旧下游使用
 *   - debug 模式额外发布过滤后的三方向雷达数据供 RViz 可视化
 *
 * 主要参数（均支持运行时 ros2 param set 动态修改）：
 *   lidar_type              雷达坐标约定："sllidar"（默认）或 "lslidar"
 *   front_laser_angle       前方检测总角度（°），默认 62.0
 *   front_stop_angle        前方急停总角度（°），默认 20.0
 *   sides_laser_angle       两侧检测总角度（°），默认 20.0
 *   arm_laser_angle         清洗臂检测总角度（°），默认 4.0
 *   front_body_offset       前方本体偏移补偿（m），默认 0.0
 *   sides_body_offset       侧方本体偏移补偿（m），默认 0.0
 *   left_angle_offset       左侧角度标定偏置（°），默认 3.0
 *   right_angle_offset      右侧角度标定偏置（°），默认 3.0
 *   slope_filter_freq       斜率滤波器采样频率（Hz），默认 30.0
 *   slope_filter_min_cutoff / beta / dcutoff  滤波器调节参数
 *   frequency               参数更新定时器频率（Hz），默认 10
 *   enable_bridge           是否发布向后兼容桥接话题，默认 true
 *   debug                   调试模式：发布分区雷达数据，默认 false
 */

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "obstacle_dect_msgs/msg/obstacle_info.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <utility>
#include <vector>
#include <algorithm>

namespace obstacle_dect {

// ═════════════════════════════════════════════════════════════════════════════
//  1. PerceptionSlopeFilter
//     自适应截止频率斜率滤波器（One Euro Filter 变体）
//
//     特性：
//       - 3点中值预滤波：消除单点尖刺，不引入显著延迟
//       - 自适应截止频率：信号变化越剧烈截止频率越高，平稳时截止频率低
//       - Welford 在线方差限幅：超出 spike_sigma × σ 的突变做软限幅
// ═════════════════════════════════════════════════════════════════════════════

class PerceptionSlopeFilter {
public:
    /**
     * @param freq_Hz     采样频率（Hz）
     * @param min_cutoff  基础截止频率，越大越平滑（建议 1.0~2.0）
     * @param beta        自适应强度，越大跟手性越好（建议 0.02~0.3）
     * @param dcutoff     对导数进行低通滤波的截止频率（建议 1.0~2.0）
     * @param spike_sigma 抗尖刺阈值倍数
     */
    explicit PerceptionSlopeFilter(double freq_Hz     = 100.0,
                                   double min_cutoff  = 1.2,
                                   double beta        = 0.08,
                                   double dcutoff     = 1.5,
                                   double spike_sigma = 3.0)
        : fixed_dt_(1.0 / std::max(1e-3, freq_Hz)),
          min_cutoff_(min_cutoff),
          beta_(beta),
          dcutoff_(dcutoff),
          spike_sigma_(spike_sigma) {}

    double filter(double x) {
        const double dt = fixed_dt_;

        // 1) 3点中值预滤波
        double x_med = median3(x);

        // 2) 导数估计 + 低通平滑
        double dx      = inited_ ? (x_med - x_prev_) / dt : 0.0;
        double alpha_d = alphaFromCutoff(dcutoff_, dt);
        dx_hat_        = inited_ ? lerp(dx_hat_, dx, alpha_d) : dx;

        // 3) 自适应截止频率
        const double cutoff = min_cutoff_ + beta_ * std::fabs(dx_hat_);
        const double alpha  = alphaFromCutoff(cutoff, dt);

        // 4) 指数平滑主滤波
        double y = inited_ ? lerp(y_prev_, x_med, alpha) : x_med;

        // 5) 软限幅（基于在线方差估计）
        updateStats(y);
        const double limit = spike_sigma_ * std::sqrt(var_);
        if (inited_ && std::fabs(y - y_prev_) > limit && limit > 0.0) {
            y = y_prev_ + std::copysign(limit, y - y_prev_);
        }

        x_prev_ = x_med;
        y_prev_ = y;
        inited_ = true;
        return y;
    }

    void setParams(double min_cutoff, double beta, double dcutoff) {
        min_cutoff_ = min_cutoff;
        beta_       = beta;
        dcutoff_    = dcutoff;
    }

    void reset() {
        inited_     = false;
        x_prev_     = 0.0;
        y_prev_     = 0.0;
        dx_hat_     = 0.0;
        count_      = 0;
        stat_mean_  = 0.0;
        var_        = 1e-6;
        stat_count_ = 0;
    }

private:
    static double lerp(double y, double x, double a) { return y + a * (x - y); }

    static double alphaFromCutoff(double cutoff, double dt) {
        const double tau = 1.0 / (2.0 * M_PI * std::max(1e-6, cutoff));
        return 1.0 / (1.0 + tau / std::max(1e-6, dt));
    }

    double median3(double x) {
        buf_[2] = buf_[1];
        buf_[1] = buf_[0];
        buf_[0] = x;
        if (count_ < 2) { ++count_; return x; }
        std::array<double, 3> a{buf_[0], buf_[1], buf_[2]};
        std::nth_element(a.begin(), a.begin() + 1, a.end());
        return a[1];
    }

    void updateStats(double y) {
        ++stat_count_;
        double delta  = y - stat_mean_;
        stat_mean_   += delta / stat_count_;
        double delta2 = y - stat_mean_;
        var_         += delta * delta2;
        var_          = 0.98 * var_;
    }

    double fixed_dt_;
    double min_cutoff_;
    double beta_;
    double dcutoff_;
    double spike_sigma_;

    bool   inited_     = false;
    double x_prev_     = 0.0;
    double y_prev_     = 0.0;
    double dx_hat_     = 0.0;
    double buf_[3]     = {0.0, 0.0, 0.0};
    int    count_      = 0;
    double stat_mean_  = 0.0;
    double var_        = 1e-6;
    long   stat_count_ = 0;
};

// ═════════════════════════════════════════════════════════════════════════════
//  2. ZoneConfig / ZoneResult
//     角度分区器的配置与输出结构体
// ═════════════════════════════════════════════════════════════════════════════

/**
 * 分区器参数，全部可由 ROS 参数动态配置。
 *
 * 支持两种雷达坐标约定：
 *   "sllidar"：0°=后方，±180°=前方，+90°=右，-90°=左（范围 ±180°）
 *   "lslidar"：0°/360°=前方，90°=左，270°=右（范围 0~360°）
 */
struct ZoneConfig {
    std::string lidar_type            = "sllidar";
    float front_half_angle            = 31.0f; ///< 前方区半角（frontLaserAngle / 2）
    float front_stop_half_angle       = 10.0f; ///< 急停区半角（更靠近正前方的窄区）
    float sides_half_angle            = 10.0f; ///< 侧方区半角（sidesLaserAngle / 2）
    float arm_half_angle              = 2.0f;  ///< 清洗臂区半角
    float front_body_offset           = 0.0f;  ///< 前方本体偏移补偿（m）
    float sides_body_offset           = 0.0f;  ///< 侧方本体偏移补偿（m）

    // ── 分支识别带（独立于主分区，与窄侧区/臂区允许重叠）────────────
    // 感知层只把这一带的【原始几何数据】(alpha, perp_dist) 搬到 ObstacleInfo，
    // 至于哪条射线算"开口"、动态基线怎么算，全交给 branch_detector_node。
    bool  enable_branch_zone          = true;  ///< 是否启用分支识别带数据采集
    float branch_front_offset_deg     = 45.0f; ///< 分支带从正侧向前扩展角度
    float branch_rear_offset_deg      = 45.0f; ///< 分支带从正侧向后扩展角度
};

/** 单帧分区结果 */
struct ZoneResult {
    // 各区域最近障碍距离（已减去本体偏移，最小截断到 0）
    float front_min_dist      = std::numeric_limits<float>::infinity();
    float front_stop_min_dist = std::numeric_limits<float>::infinity();
    float left_min_dist       = std::numeric_limits<float>::infinity();
    float right_min_dist      = std::numeric_limits<float>::infinity();
    float left_arm_min_dist   = std::numeric_limits<float>::infinity();
    float right_arm_min_dist  = std::numeric_limits<float>::infinity();

    /**
     * 侧方点云笛卡尔坐标（已过滤 inf/nan），供最小二乘拟合使用。
     * 坐标系：x 沿机器人前进方向，y 垂直前进方向。
     * 当管道壁与机器人平行时，拟合直线斜率 k ≈ 0。
     */
    std::vector<std::pair<float, float>> left_points;
    std::vector<std::pair<float, float>> right_points;

    // Debug 用：保留原始 ranges 及对应索引，供 RViz 可视化
    std::vector<float> front_ranges, left_ranges, right_ranges;
    std::vector<int>   front_indices, left_indices, right_indices;

    /**
     * 分支识别带原始数据（按雷达扫描原序排列）：
     *   alphas[i]     : 第 i 条射线的 alpha_signed（°，"前为正"）
     *   perp_dists[i] : r * cos(alpha)（m），即"垂直侧距"
     *                   r 为 inf 时 perp_dist 也为 inf；cos 在 ±45° 内永远 > 0
     *
     * 数组里 alpha 是单调的（左侧递减、右侧递增），detector 可直接顺序遍历。
     */
    std::vector<float> branch_left_alphas;
    std::vector<float> branch_left_perp_dists;
    std::vector<float> branch_right_alphas;
    std::vector<float> branch_right_perp_dists;
};

// ═════════════════════════════════════════════════════════════════════════════
//  3. ScanZoneClassifier
//     激光雷达扫描点角度分区器（纯 C++，无 ROS 依赖）
// ═════════════════════════════════════════════════════════════════════════════

class ScanZoneClassifier {
public:
    explicit ScanZoneClassifier(const ZoneConfig& cfg = ZoneConfig{})
        : cfg_(cfg) {}

    void setConfig(const ZoneConfig& cfg) { cfg_ = cfg; }
    const ZoneConfig& config() const { return cfg_; }

    /**
     * @brief 对一帧扫描数据进行分区并计算最近距离
     * @param ranges          LaserScan::ranges
     * @param angle_min       LaserScan::angle_min（弧度）
     * @param angle_increment LaserScan::angle_increment（弧度）
     */
    ZoneResult classify(const std::vector<float>& ranges,
                        double angle_min,
                        double angle_increment) const {
        ZoneResult result;
        const int N = static_cast<int>(ranges.size());

        for (int i = 0; i < N; ++i) {
            const double angle_deg = (angle_min + i * angle_increment) * (180.0 / M_PI);
            const float  r         = ranges[i];

            bool in_front_stop, in_front, in_right, in_left, in_right_arm, in_left_arm;
            computeZoneMembership(angle_deg,
                                  in_front_stop, in_front,
                                  in_right,      in_left,
                                  in_right_arm,  in_left_arm);

            // 前方急停区（独立检测）
            if (in_front_stop && std::isfinite(r)) {
                result.front_stop_min_dist = std::min(result.front_stop_min_dist, r);
            }
            // 清洗臂区（独立检测，可与侧方区重叠）
            if (in_right_arm && std::isfinite(r)) {
                result.right_arm_min_dist = std::min(result.right_arm_min_dist, r);
            }
            if (in_left_arm && std::isfinite(r)) {
                result.left_arm_min_dist = std::min(result.left_arm_min_dist, r);
            }

            // 分支识别带：只搬运原始 (alpha, perp_dist) 给 detector，不做开/合判定
            if (cfg_.enable_branch_zone) {
                collectBranchRay(angle_deg, r, /*is_left=*/true,
                                 result.branch_left_alphas,
                                 result.branch_left_perp_dists);
                collectBranchRay(angle_deg, r, /*is_left=*/false,
                                 result.branch_right_alphas,
                                 result.branch_right_perp_dists);
            }

            // 主分区（优先级：右侧 > 左侧 > 前方）
            if (in_right) {
                if (std::isfinite(r)) {
                    result.right_min_dist = std::min(result.right_min_dist, r);
                    result.right_points.push_back(toCartesianRight(angle_deg, r));
                }
                result.right_ranges.push_back(r);
                result.right_indices.push_back(i);
            } else if (in_left) {
                if (std::isfinite(r)) {
                    result.left_min_dist = std::min(result.left_min_dist, r);
                    result.left_points.push_back(toCartesianLeft(angle_deg, r));
                }
                result.left_ranges.push_back(r);
                result.left_indices.push_back(i);
            } else if (in_front) {
                if (std::isfinite(r)) {
                    result.front_min_dist = std::min(result.front_min_dist, r);
                }
                result.front_ranges.push_back(r);
                result.front_indices.push_back(i);
            }
        }

        applyBodyOffset(result);
        return result;
    }

private:
    void computeZoneMembership(double a,
                               bool& in_front_stop, bool& in_front,
                               bool& in_right,      bool& in_left,
                               bool& in_right_arm,  bool& in_left_arm) const {
        if (cfg_.lidar_type == "lslidar") {
            const double fh  = cfg_.front_half_angle;
            const double fsh = cfg_.front_stop_half_angle;
            const double sh  = cfg_.sides_half_angle;
            const double ah  = cfg_.arm_half_angle;
            in_front_stop = (a <= fsh)  || (a >= (360.0 - fsh));
            in_front      = (a <= fh)   || (a >= (360.0 - fh));
            in_right      = (a >= (270.0 - sh))  && (a <= (270.0 + sh));
            in_left       = (a >= (90.0  - sh))  && (a <= (90.0  + sh));
            in_right_arm  = (a >= (270.0 - ah))  && (a <= (270.0 + ah));
            in_left_arm   = (a >= (90.0  - ah))  && (a <= (90.0  + ah));
        } else {
            // sllidar（默认）：±180° 为前方
            const double abs_a = std::fabs(a);
            const double fh    = cfg_.front_half_angle;
            const double fsh   = cfg_.front_stop_half_angle;
            const double sh    = cfg_.sides_half_angle;
            const double ah    = cfg_.arm_half_angle;
            in_front_stop = (abs_a >= (180.0 - fsh));
            in_front      = (abs_a >= (180.0 - fh));
            in_right      = (a >= (90.0  - sh))  && (a <= (90.0  + sh));
            in_left       = (a >= (-90.0 - sh))  && (a <= (-90.0 + sh));
            in_right_arm  = (a >= (90.0  - ah))  && (a <= (90.0  + ah));
            in_left_arm   = (a >= (-90.0 - ah))  && (a <= (-90.0 + ah));
        }
    }

    /**
     * 右侧点云转笛卡尔坐标。
     * sllidar 右侧中心 +90°，lslidar 右侧中心 270°。
     */
    std::pair<float, float> toCartesianRight(double angle_deg, float r) const {
        const float rad = (cfg_.lidar_type == "lslidar")
            ? static_cast<float>((angle_deg - 270.0) * M_PI / 180.0)
            : static_cast<float>((angle_deg - 90.0)  * M_PI / 180.0);
        return {r * std::sin(rad), r * std::cos(rad)};
    }

    /**
     * 左侧点云转笛卡尔坐标（镜像对称，使左右使用相同拟合逻辑）。
     * sllidar 左侧中心 -90°，lslidar 左侧中心 90°。
     */
    std::pair<float, float> toCartesianLeft(double angle_deg, float r) const {
        const float rad = (cfg_.lidar_type == "lslidar")
            ? static_cast<float>((90.0   - angle_deg) * M_PI / 180.0)
            : static_cast<float>((-angle_deg - 90.0)  * M_PI / 180.0);
        return {r * std::sin(rad), r * std::cos(rad)};
    }

    void applyBodyOffset(ZoneResult& r) const {
        auto clamp = [](float v, float offset) {
            return std::max(0.0f, v - offset);
        };
        if (cfg_.front_body_offset > 0.0f) {
            r.front_min_dist      = clamp(r.front_min_dist,      cfg_.front_body_offset);
            r.front_stop_min_dist = clamp(r.front_stop_min_dist, cfg_.front_body_offset);
        }
        if (cfg_.sides_body_offset > 0.0f) {
            r.left_min_dist  = clamp(r.left_min_dist,  cfg_.sides_body_offset);
            r.right_min_dist = clamp(r.right_min_dist, cfg_.sides_body_offset);
        }
    }

    // ─────────────────────────────────────────────────────────────────────
    //  分支识别带辅助函数
    //
    //  约定：alpha_signed = "相对正侧方向偏前为正"的角度差（度）。
    //    左侧（sllidar 侧心 -90°，lslidar 侧心 90°）：alpha = side_center - a
    //    右侧（sllidar 侧心 +90°，lslidar 侧心 270°）：alpha = a - side_center
    //  这样不管哪种 lidar 约定，alpha > 0 都代表"该射线偏向前方"。
    // ─────────────────────────────────────────────────────────────────────

    /** 计算指定射线相对侧方向"偏前为正"的有符号角度差（度） */
    double computeBranchAlpha(double angle_deg, bool is_left) const {
        if (cfg_.lidar_type == "lslidar") {
            // lslidar：左 90°，右 270°；左侧 a < 90 偏前，右侧 a > 270 偏前
            return is_left ? (90.0 - angle_deg) : (angle_deg - 270.0);
        }
        // sllidar：左 -90°，右 +90°；左侧 a < -90 偏前，右侧 a > +90 偏前
        return is_left ? (-90.0 - angle_deg) : (angle_deg - 90.0);
    }

    /**
     * 把单条射线投影成 (alpha, perp_dist) 并塞到目标侧的两个数组里。
     *
     * 不在该侧分支带范围内 → 直接返回，不入数组。
     *
     * 为什么用 perp_dist = r * cos(alpha) 而不是直接 r？
     *   因为后续 detector 需要把"管壁的垂直距离"作为基线来动态估计，
     *   而 r 本身随 alpha 变化（同一面墙，越偏离正侧 r 就越大），
     *   先在感知层做一次 cos(alpha) 投影，detector 用一个标量阈值就能比较。
     *
     * inf 处理：r = inf 时 perp_dist 也写入 inf，detector 自己去处理 isfinite。
     */
    void collectBranchRay(double angle_deg,
                          float r,
                          bool is_left,
                          std::vector<float>& alphas,
                          std::vector<float>& perp_dists) const {
        const double alpha   = computeBranchAlpha(angle_deg, is_left);
        const double front_h = cfg_.branch_front_offset_deg;
        const double rear_h  = cfg_.branch_rear_offset_deg;

        if (alpha > front_h || alpha < -rear_h) {
            return;  // 不在该侧分支带内
        }

        const double alpha_rad = alpha * M_PI / 180.0;
        const double cos_a     = std::cos(alpha_rad);  // ±45° 内永远 > 0

        float perp;
        if (std::isfinite(r)) {
            perp = static_cast<float>(static_cast<double>(r) * cos_a);
        } else {
            perp = std::numeric_limits<float>::infinity();
        }

        alphas.push_back(static_cast<float>(alpha));
        perp_dists.push_back(perp);
    }

    ZoneConfig cfg_;
};

// ═════════════════════════════════════════════════════════════════════════════
//  4. WallAngleEstimator
//     管道壁偏转角估计器（纯 C++，无 ROS 依赖）
//
//     输入：侧方点云笛卡尔坐标（由 ScanZoneClassifier 提供）
//     处理：最小二乘直线拟合 → PerceptionSlopeFilter 平滑 → atan 转角度
//     输出：偏转角（°），当管道壁与机器人平行时输出 ≈ 0°
//
//     角度标定偏置由上层节点处理：
//       left_published  = left_offset  - raw_angle  （取反加偏置）
//       right_published = raw_angle + right_offset  （直接加偏置）
// ═════════════════════════════════════════════════════════════════════════════

class WallAngleEstimator {
public:
    explicit WallAngleEstimator(double freq       = 30.0,
                                double min_cutoff = 1.6,
                                double beta       = 0.08,
                                double dcutoff    = 1.8)
        : filter_(freq, min_cutoff, beta, dcutoff) {}

    /**
     * @brief 输入侧方点云，返回平滑后的管道偏转角（度）
     * 点数 < 2 时跳过拟合，向滤波器输入 0.0 保证持续收敛。
     */
    double estimate(const std::vector<std::pair<float, float>>& points) {
        const double raw_k    = (points.size() >= 2) ? fitSlope(points) : 0.0;
        const double smooth_k = filter_.filter(raw_k);
        return std::atan(smooth_k) * (180.0 / M_PI);
    }

    void reset() { filter_.reset(); }

    void setFilterParams(double min_cutoff, double beta, double dcutoff) {
        filter_.setParams(min_cutoff, beta, dcutoff);
    }

private:
    double fitSlope(const std::vector<std::pair<float, float>>& points) const {
        const double N = static_cast<double>(points.size());
        double sum_x = 0.0, sum_y = 0.0, sum_x2 = 0.0, sum_xy = 0.0;

        for (const auto& p : points) {
            const double x = p.first;
            const double y = p.second;
            sum_x  += x;
            sum_y  += y;
            sum_x2 += x * x;
            sum_xy += x * y;
        }

        const double denom = N * sum_x2 - sum_x * sum_x;
        if (std::fabs(denom) < 1e-12) return 0.0;
        return (N * sum_xy - sum_x * sum_y) / denom;
    }

    PerceptionSlopeFilter filter_;
};

// ═════════════════════════════════════════════════════════════════════════════
//  5. ObstaclePerceptionNode
//     ROS2 节点类声明
// ═════════════════════════════════════════════════════════════════════════════

using LaserScan    = sensor_msgs::msg::LaserScan;
using ObstacleInfo = obstacle_dect_msgs::msg::ObstacleInfo;

class ObstaclePerceptionNode : public rclcpp::Node {
public:
    explicit ObstaclePerceptionNode(
        const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    void declareParams();
    void loadParams();
    void setupInterfaces();
    void rebuildClassifier();
    void rebuildEstimators();

    void scanCallback(const LaserScan::SharedPtr msg);
    void updateDynamicParams();
    void publishDebugScans(const LaserScan::SharedPtr& src,
                           const ZoneResult& zones) const;

    // 参数
    std::string lidar_type_;
    std::string scan_topic_;
    std::string output_topic_;
    std::string bridge_topic_;
    std::string dbg_left_topic_;
    std::string dbg_right_topic_;
    std::string dbg_front_topic_;

    double front_laser_angle_  = 62.0;
    double front_stop_angle_   = 20.0;
    double sides_laser_angle_  = 20.0;
    double arm_laser_angle_    = 4.0;
    double front_body_offset_  = 0.0;
    double sides_body_offset_  = 0.0;
    double left_angle_offset_  = 3.0;
    double right_angle_offset_ = 3.0;
    double slope_freq_         = 30.0;
    double slope_min_cutoff_   = 1.6;
    double slope_beta_         = 0.08;
    double slope_dcutoff_      = 1.8;
    int    frequency_          = 10;
    bool   enable_bridge_      = true;
    bool   debug_              = false;

    // 分支识别带参数（感知层只决定"采集多宽的角度范围"，开/合判定移到 detector）
    bool   branch_enable_           = true;
    double branch_front_offset_     = 45.0;
    double branch_rear_offset_      = 45.0;

    // 计算模块
    ScanZoneClassifier classifier_;
    WallAngleEstimator left_estimator_;
    WallAngleEstimator right_estimator_;

    // ROS 接口
    rclcpp::Subscription<LaserScan>::SharedPtr  scan_sub_;
    rclcpp::Publisher<ObstacleInfo>::SharedPtr  obstacle_pub_;
    rclcpp::Publisher<ObstacleInfo>::SharedPtr  bridge_pub_;
    rclcpp::Publisher<LaserScan>::SharedPtr     left_scan_pub_;
    rclcpp::Publisher<LaserScan>::SharedPtr     right_scan_pub_;
    rclcpp::Publisher<LaserScan>::SharedPtr     front_scan_pub_;
    rclcpp::TimerBase::SharedPtr                param_timer_;
};

}  // namespace obstacle_dect
