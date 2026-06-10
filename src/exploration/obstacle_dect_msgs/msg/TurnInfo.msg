float64 start_yaw
bool received_turn # 收到需要确认旋转信息 true， 旋转结束后 false
bool is_turning    # if 在旋转过程中发布 ture， else为false
int8 turn_counter  # 记录旋转次数
int32 line_patrol_mode # 记录上一次巡线模式