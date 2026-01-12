# Dual arm command message
std_msgs/Header header

# Coordination mode
int32 coordination_mode  # 0=INDEPENDENT, 1=RELATIVE, 2=COOPERATIVE, 3=MIRRORED

# Target poses for each arm
geometry_msgs/Pose left_target_pose
geometry_msgs/Pose right_target_pose

# Target velocities (optional, for velocity control)
geometry_msgs/Twist left_target_velocity
geometry_msgs/Twist right_target_velocity

# Execution parameters
float64 max_velocity
float64 max_acceleration
bool use_velocity_control