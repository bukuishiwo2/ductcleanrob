float64 front_stop_min_dist # 前方停止距离
float64 front_obs_min_dist  # 前方障碍物探测距离
float64 left_obs_min_dist   # 左侧障碍物探测距离
float64 right_obs_min_dist  # 右侧障碍物探测距离
float64 left_arm_min_dist   # 左侧障碍物探测距离提供给清洗臂
float64 right_arm_min_dist  # 右侧障碍物探测距离提供给清洗臂
float64 left_angle_k        # 左侧管道角度数据
float64 right_angle_k       # 右侧管道角度数据

# ── 分支识别带原始数据（Branch Detection Zone, raw rays）────────────
# 设计目标：感知层只搬运几何数据，不做阈值判定。
#   - 分支带的"开/合"判定 + 动态侧距基线估计 全部交给 branch_detector_node 完成
#   - 这样下游想换判据、想做更复杂的统计，只动 detector 一处即可
#
# 几何约定（左右对称，alpha_signed = "相对正侧方向偏前为正"的角度差，单位：度）：
#   左侧分支带覆盖范围：alpha ∈ [-rear_offset_deg, +front_offset_deg]
#   右侧分支带覆盖范围：alpha ∈ [-rear_offset_deg, +front_offset_deg]
#
#   alpha > 0 → 偏前方（"侧前余光"），alpha = 0 → 正侧，alpha < 0 → 偏后方
#
# 数据语义：
#   *_alphas[i]      : 第 i 条射线的 alpha_signed（°）
#   *_perp_dists[i]  : 第 i 条射线的"垂直侧距"= r * cos(alpha)，单位米
#                      用 perp_dist 而不是 r 是为了让 detector 用一个标量阈值
#                      就能比较所有方向的射线（不必再做 thr/cos(α) 的角度修正）
#                      无回波的射线 perp_dist 为 +inf（NaN 不会出现，cos(±45°) > 0）
#
#   alphas 与 perp_dists 长度相等，按【射线索引】顺序排列（即雷达扫描原序），
#   alpha 在数组里是单调的（左侧递减，右侧递增），detector 可直接顺序遍历
#   计算"最长连续开口角度跨度"（max_arc）。

float32[] branch_left_alphas         # 左侧分支带每条射线的 alpha（°）
float32[] branch_left_perp_dists     # 左侧分支带每条射线的 perp = r*cos(alpha)（m，inf=无回波）
float32[] branch_right_alphas        # 右侧分支带每条射线的 alpha（°）
float32[] branch_right_perp_dists    # 右侧分支带每条射线的 perp = r*cos(alpha)（m，inf=无回波）
