# AvoidanceDecision.msg
# 地图避障决策消息 - 第一阶段增强版
# 提供完整的避障决策信息，供 driving_control 直接消费

std_msgs/Header header

# 障碍物检测状态
bool obstacle_detected          # 前方当前是否存在地图侧障碍
bool avoidance_active           # 控制层是否需要进入局部避障流程
bool stop_required              # 是否需要立即停车（预留）
bool uturn_required             # 是否必须掉头（左右都过不去）

# 障碍物位置分类
uint8 SIDE_UNKNOWN = 0
uint8 SIDE_LEFT = 1
uint8 SIDE_RIGHT = 2
uint8 SIDE_MIXED = 3
uint8 SIDE_CENTER = 4
uint8 obstacle_side             # 障碍物主要位于哪一侧

# 推荐避障方向
uint8 DIRECTION_NONE = 0
uint8 DIRECTION_LEFT = 1
uint8 DIRECTION_RIGHT = 2
uint8 DIRECTION_UTURN = 3
uint8 recommended_direction     # 避障模块推荐的动作方向

# 障碍物几何信息（base坐标系）
float32 obstacle_x              # 障碍物 x 坐标
float32 obstacle_y              # 障碍物 y 坐标
float32 obstacle_width          # 障碍物宽度

# 通行能力评估
float32 left_passable_width     # 左侧可通过宽度
float32 right_passable_width    # 右侧可通过宽度
bool left_passable              # 左侧是否可绕行
bool right_passable             # 右侧是否可绕行

# 调试信息
float32 obstacle_distance       # 障碍物距离
builtin_interfaces/Time decision_timestamp  # 决策时间戳
