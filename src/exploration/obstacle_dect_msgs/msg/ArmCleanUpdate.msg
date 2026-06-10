# the info and state of the arm to communicate with car and the UI
std_msgs/Header header
int8 pipe_type                              # -1:null  1:small pipe  2:middle pipe  3:big pipe
int8 task_status                            # -1:null  1:waiting  2:cleaning  3:pause  4:finish  5:stop
std_msgs/Int8MultiArray cleaning_status     # {9,9,9,9,9}----→{up,down,left,right,status}
bool arm_init_finish                        # whether the arm is initialized      0:not finish  1:finish