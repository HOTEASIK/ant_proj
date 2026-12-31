# AMR -> PC4/PC3 mission & health status summary skeleton
std_msgs/Header header
string robot_id          # e.g., "robot4", "robot5"
string task_id
string state             # e.g., "IDLE", "LOADING", "DELIVERING", "RETURNING", "ERROR", "ESTOPPED"
float32 battery_pct
bool localization_ok
geometry_msgs/PoseStamped current_pose
