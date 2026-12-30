# [제안] AMR → 관제: 경로 요청 (fleet/plan_request)
std_msgs/Header header
string robot
string request_id
geometry_msgs/Pose start            # map 좌표
geometry_msgs/Pose goal
string[] group                      # 함께 움직이는 AMR
bool check_only                     # true면 길이 있는지만 묻는다. 움직일 경로가 아니다
bool has_blocked
geometry_msgs/Point blocked         # 막은 물체의 위치 (map)
float32 blocked_radius              # m
float32 remaining_m                 # 남은 거리. 너무 먼 우회로를 거르는 데 쓴다. 0이면 거르지 않음
