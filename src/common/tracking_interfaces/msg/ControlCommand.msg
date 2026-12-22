# Echo the state timestamp and step for correlation. No gear or hardware enable.
std_msgs/Header header
uint64 step
float64 target_velocity
float64 target_steering_angle
uint8 TRACKING=0
uint8 FINISHED=1
uint8 FAULT=2
uint8 status
# Source packet indices in the delay experiment. -1 means no packet yet.
int64 state_step
int64 command_step
