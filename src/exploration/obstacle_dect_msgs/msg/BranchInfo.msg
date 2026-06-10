# BranchInfo.msg - 分支检测结果消息
# 由 branch_detector_node 发布，供导航/决策层消费

std_msgs/Header header

# ── 核心检测结果 ──────────────────────────────────────────────────
bool detected                    # 是否检测到分支（高电平结论）
int8 side                        # 分支位置：SIDE_NONE=0, SIDE_LEFT=1, SIDE_RIGHT=2, SIDE_BOTH=3

# 侧边常量定义
int8 SIDE_NONE=0
int8 SIDE_LEFT=1
int8 SIDE_RIGHT=2
int8 SIDE_BOTH=3

# ── 分支几何信息 ──────────────────────────────────────────────────
float32 traveled_distance        # 检测到分支时的行驶距离（米）
float32 estimated_width_deg      # 估计的分支开口角度（度）

# ── 左侧开阔率统计（0~1）──────────────────────────────────────────
float32 left_front_open_ratio    # 左前子带开阔率
float32 left_mid_open_ratio      # 左中子带开阔率
float32 left_rear_open_ratio     # 左后子带开阔率
float32 left_max_arc_deg         # 左侧最长连续开口角度跨度（度）

# ── 右侧开阔率统计（0~1）──────────────────────────────────────────
float32 right_front_open_ratio   # 右前子带开阔率
float32 right_mid_open_ratio     # 右中子带开阔率
float32 right_rear_open_ratio    # 右后子带开阔率
float32 right_max_arc_deg        # 右侧最长连续开口角度跨度（度）
