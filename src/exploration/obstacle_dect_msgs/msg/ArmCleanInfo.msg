# the info and state of clean arm
std_msgs/Header header
int8 arm_clean_area         # 0:noghing     1:left area     2:middle area   3:right area 
bool arm_running_state      # true:the arm is running       false:the arm is stop 
int8 clean_single_area      # 0:nothing     1:left side     2:floor side    3:right side        4:ground side
bool is_arm_facing_forward  # true:the arm is facing the front of the car      false:the arm facing the rear of the car
int8 rotation_counts        # the counts of the car rotation 
bool arm_should_move        # true:the arm can move         false:the arm can not move
bool arm_restore_init       # true:the arm has restored init    false:the arm has not restored init