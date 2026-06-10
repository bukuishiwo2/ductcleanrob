#include <deque>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

// 定义滑动平均滤波器类
class SlopeFilter {
    std::deque<double> window_;
    size_t window_size_;

public:
    SlopeFilter(size_t size) : window_size_(size) {}

    double filter(double new_k) {
        if (window_.size() >= window_size_) {
            window_.pop_front();
        }
        window_.push_back(new_k);

        double sum = 0.0;
        for (double val : window_) {
            sum += val;
        }
        return sum / window_.size();
    }
};

class SlopeFilterUpgrade {
public:
    // freq_Hz: 期望/名义采样频率（与你的 control timer 相同，如 100Hz）
    // min_cutoff: 基础平滑强度，越大越平滑（常用 1.0~2.0）
    // beta: 自适应强度，越大越跟手（常用 0.02~0.3）
    // dcutoff: 对导数的平滑截止频率（常用 1.0~2.0）
    // spike_sigma: 抗尖刺阈值倍数（3.0 表示超出 3σ 的突变按限幅处理）
    explicit SlopeFilterUpgrade(double freq_Hz = 100.0,
                         double min_cutoff = 1.2,
                         double beta = 0.08,
                         double dcutoff = 1.5,
                         double spike_sigma = 3.0)
        : use_fixed_dt_(true),
          fixed_dt_(1.0 / std::max(1e-3, freq_Hz)),
          min_cutoff_(min_cutoff),
          beta_(beta),
          dcutoff_(dcutoff),
          spike_sigma_(spike_sigma) {}

    // 若你的采样周期不是严格恒定，可在每次调用时传入 now（秒）；否则忽略即可。
    double filter(double x, double now_sec = -1.0) {
        const double dt = computeDt(now_sec);

        // --- 1) 3点中值预滤波（抗单点尖刺），不显著引入延迟 ---
        double x_med = median3(x);

        // --- 2) 估计导数，并对导数做一阶低通（抑制噪声） ---
        double dx = inited_ ? (x_med - x_prev_) / dt : 0.0;
        double alpha_d = alphaFromCutoff(dcutoff_, dt);
        dx_hat_ = inited_ ? lerp(dx_hat_, dx, alpha_d) : dx;

        // --- 3) 自适应截止频率：变化越大，截止频率越高（更灵敏） ---
        const double cutoff = min_cutoff_ + beta_ * std::fabs(dx_hat_);
        const double alpha  = alphaFromCutoff(cutoff, dt);

        // --- 4) 主滤波（指数平滑） ---
        double y = inited_ ? lerp(y_prev_, x_med, alpha) : x_med;

        // --- 5) 可选：对极端跳变做温和限幅（基于历史方差估计） ---
        // 估计均值与方差（Welford 法），避免存窗口
        updateStats(y);
        const double limit = spike_sigma_ * std::sqrt(var_);
        if (inited_ && std::fabs(y - y_prev_) > limit && limit > 0.0) {
            // 过大跳变用限幅抑制（不会像硬剪切那样卡顿）
            y = y_prev_ + std::copysign(limit, y - y_prev_);
        }

        // 保存状态
        x_prev_ = x_med;
        y_prev_ = y;
        inited_ = true;
        return y;
    }

    // 可在运行时动态调参（例如动态重设 beta 提高跟手性）
    void setParams(double min_cutoff, double beta, double dcutoff) {
        min_cutoff_ = min_cutoff;
        beta_       = beta;
        dcutoff_    = dcutoff;
    }

    // 若采样周期稳定，保持默认；若不稳定，可关闭固定 dt，让滤波按真实时间自适应
    void useFixedDt(bool on) { use_fixed_dt_ = on; }

    using clock = std::chrono::steady_clock;

private:
    // --- 工具函数 ---
    static double lerp(double y, double x, double a) { return y + a * (x - y); }

    static double alphaFromCutoff(double cutoff, double dt) {
        const double tau = 1.0 / (2.0 * M_PI * std::max(1e-6, cutoff));
        return 1.0 / (1.0 + tau / std::max(1e-6, dt));
    }

    double computeDt(double now_sec) {
        if (use_fixed_dt_) return fixed_dt_;

        clock::time_point now_tp;
        if (now_sec < 0.0) {
            now_tp = clock::now();
        } else {
            // 关键修复：将 double 秒转换为 steady_clock::duration 再构造 time_point
            auto dur = std::chrono::duration<double>(now_sec);
            now_tp   = clock::time_point(std::chrono::duration_cast<clock::duration>(dur));
        }

        double dt = fixed_dt_;
        if (time_inited_) {
            dt = std::chrono::duration<double>(now_tp - last_time_).count();
            if (dt <= 1e-6 || dt > 1.0) dt = fixed_dt_; // 异常保护
        }
        last_time_   = now_tp;
        time_inited_ = true;
        return dt;
    }

    double median3(double x) {
        // 简单的 3 点中值（x、上一点、上上点）
        buf_[2] = buf_[1];
        buf_[1] = buf_[0];
        buf_[0] = x;
        if (count_ < 2) { count_++; return x; }
        std::array<double,3> a{buf_[0], buf_[1], buf_[2]};
        std::nth_element(a.begin(), a.begin()+1, a.end());
        return a[1];
    }

    void updateStats(double y) {
        // Welford 在线方差
        stat_count_++;
        double delta = y - stat_mean_;
        stat_mean_ += delta / stat_count_;
        double delta2 = y - stat_mean_;
        var_ += delta * delta2;
        if (stat_count_ > 1) var_ /= 1.0; // 保持累计形式，简化实现
        // 为避免 var 无界增长，这里可做温和衰减（指数遗忘）
        var_ = 0.98 * var_;
    }

private:
    // 配置
    bool   use_fixed_dt_ = true;
    double fixed_dt_     = 0.01;  // 100Hz
    double min_cutoff_   = 1.2;
    double beta_         = 0.08;
    double dcutoff_      = 1.5;
    double spike_sigma_  = 3.0;

    // 状态
    bool   inited_       = false;
    double x_prev_       = 0.0;
    double y_prev_       = 0.0;
    double dx_hat_       = 0.0;

    // 中值缓冲
    double buf_[3] = {0,0,0};
    int    count_  = 0;

    // 统计量（在线均值/方差）
    double stat_mean_   = 0.0;
    double var_         = 1e-6;
    long   stat_count_  = 0;

    // 时间
    clock::time_point last_time_{};
    bool time_inited_{false};
};