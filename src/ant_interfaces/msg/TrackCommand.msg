# [제안] drive.py → tracker, 20 Hz. 0.5초 끊기면 tracker가 멈춘다. PC 안에서만 쓴다
string plan_id
bool active                         # false면 속도를 보내지 않는다
float32 ratio                       # 시각이 흐르는 배율. 0 = 멈춤, 1 = 제 속도
