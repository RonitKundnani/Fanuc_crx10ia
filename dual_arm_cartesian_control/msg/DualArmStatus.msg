# Dual arm system status
std_msgs/Header header

# Coordination mode
int32 coordination_mode  # 0=INDEPENDENT, 1=RELATIVE, 2=COOPERATIVE, 3=MIRRORED

# Current poses
geometry_msgs/Pose left_arm_pose
geometry_msgs/Pose right_arm_pose
geometry_msgs/Pose relative_pose

# Individual arm status
string left_arm_status   # "idle", "moving", "error", "collision"
string right_arm_status  # "idle", "moving", "error", "collision"

# Coordination status
bool arms_synchronized
float64 synchronization_error
bool collision_detected
string system_mode