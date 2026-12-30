# [제안] tracker → drive.py, 20 Hz. PC 안에서만 쓴다
std_msgs/Header header              # 위치를 잰 시각
string plan_id
float32 t                           # 경로 안에서 지금 있어야 할 시각
float32 e_x                         # 앞뒤 차이 (앞이 +)
float32 e_y                         # 옆 차이 (왼쪽이 +)
float32 e_yaw
bool finished                       # 경로의 끝 시각까지 감
