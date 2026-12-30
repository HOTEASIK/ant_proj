# [제안] AMR → 관제: 진행 상황, 5 Hz (fleet/progress)
std_msgs/Header header
string robot
string plan_id
string drive_state                  # 대기, 경로 요청, 출발 대기, 주행 중, 관제 대기, 위치 잃음, 막힘, 경로 이탈, 재시도 대기, 고립, 사람 호출
string reason
geometry_msgs/Point position        # 막힌 위치 (있을 때)
geometry_msgs/Pose pose
float32 e_x
float32 e_y
float32 e_yaw
float32 lag_s
uint8 blocked_count
