# PC3/PC4 -> AMR (/robot4, /robot5) fleet & mission command skeleton
std_msgs/Header header
string robot_id          # e.g., "robot4", "robot5"
string task_id
string command           # e.g., "ASSIGN", "CANCEL", "RESUME", "YIELD", "HOLD"
geometry_msgs/PoseStamped target_pose
builtin_interfaces/Time scheduled_time
