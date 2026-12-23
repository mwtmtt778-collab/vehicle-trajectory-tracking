# Rear axle pose in header.frame_id (m). +z up, yaw positive CCW from frame +x.
# Site trajectories can start at any position and heading in experiment_map.
# stamp is the sample time, not the callback arrival time.
std_msgs/Header header
uint64 step
float64 x
float64 y
float64 z
float64 yaw
float64 longitudinal_velocity
# Use NaN for unavailable optional measurements.
float64 lateral_velocity
float64 yaw_rate
float64 steering_angle
bool localization_valid
bool chassis_valid
