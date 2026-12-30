# [제안] 관제 → AMR: 시각이 붙은 경로 = TIMESTAMP (fleet/plan)
std_msgs/Header header
string robot
string request_id                   # 요청 값을 그대로. 관제가 먼저 보낸 것이면 빈 값
string plan_id
bool ok
string reason                       # ok가 false일 때: GOAL_BLOCKED, NO_PATH, DETOUR_TOO_LONG, NO_MAP
builtin_interfaces/Time start_time
float32 step_s                      # 한 칸의 시간 간격
float32 length_m
float32[] x
float32[] y
float32[] yaw
float32[] v
float32[] w
