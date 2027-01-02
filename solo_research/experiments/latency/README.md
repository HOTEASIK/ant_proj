# 반응 지연 사후 분석

주행 기록(rosbag)에서 속도 명령이 **어느 구간에서, 언제** 늦었는지 찾는다. 기록은 읽기만 한다.
설계: `docs/superpowers/specs/2027-01-02-robot-latency-design.md`

## 실행
```bash
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 analyze.py ~/bags/M001                                   # 기록 하나 (여러 개도 됨)
/usr/bin/python3 analyze.py --before ~/bags/A1 ~/bags/A2 --after ~/bags/B1 ~/bags/B2   # 설정을 바꾸기 전과 후
/usr/bin/python3 analyze.py ~/bags/M001 --md 결과.md                       # 파일로도 저장
```

### 커널 수치도 보려면
`sysprobe.py`는 주행할 때도 쓰여 `src/ant_solo/mppi/`로 옮겼다. 이 폴더에는 링크가 있다. `drive.py`로 달리면 저절로 켜진다.

rosbag에는 커널 수치가 없다. 주행할 때 PC에서 함께 켜 둔다. 지난 기록에는 쓸 수 없다.
```bash
../../data/record.sh M001 /robot4                                          # 터미널 1
/usr/bin/python3 sysprobe.py ~/bags/M001.jsonl collision_monitor velocity_smoother tracker   # 터미널 2
/usr/bin/python3 analyze.py ~/bags/M001 --sys ~/bags/M001.jsonl            # 주행이 끝난 뒤
```

## 읽는 법
| 구간 | 하는 일 |
|---|---|
| `cmd_vel_nav → cmd_vel_smoothed` | 속도 제한. 20 Hz 타이머라 최대 50 ms를 기다릴 수 있다 |
| `cmd_vel_smoothed → cmd_vel_checked` | 충돌 감시. "충돌 감시와 odom" 줄에서 나간 때만 0에 가까우면 odom을 기다린 것이다 |
| `cmd_vel_checked → cmd_vel` | 정지 잠금. 잠금 노드가 파이에 있으면 Wi-Fi 왕복도 들어간다 |

| 커널 수치 | 크면 의심할 것 |
|---|---|
| 실행 대기 (실행 1회당 평균 ms) | 스케줄러: CPU를 두고 다른 작업과 다툰다 |
| 압박 mem, 페이지 읽기 | 가상 메모리 부족 |
| 압박 io | 디스크 (rosbag 기록 등) |
| UDP 손실, 조각 실패 | 네트워크 받기 버퍼 부족, Wi-Fi 손실 |

느린 순간에 이 값들이 평소와 같으면 커널보다 노드의 주기나 기다림을 먼저 본다.

## 실물 시험: 충돌 방지의 odom 기다림 (`base_shift_correction`)
켜져 있으면 충돌 방지가 "지금" 로봇 위치를 요구해서 다음 odom(20 Hz)이 올 때까지 명령을 붙잡는다 [Nav2 소스].
끄면 기다리지 않지만, 센서를 잰 뒤 로봇이 움직인 만큼을 무시한다.

| | 켬 (기본) | 끔 |
|---|---|---|
| 충돌 방지 구간, 실물 기록 2개 [측정] | 63, 83 ms | 아직 없음 |
| 같은 구간, 이 PC에서 가짜 입력 [측정, 1회] | 63 ms | 0.5 ms |
| 0.30 m/s에서 83 ms 동안 가는 거리 [계산] | 2.5 cm | 0 |
| 0.30 m/s에서 LiDAR 한 주기(135 ms) 동안 생기는 위치 오차 [계산] | 보정함 | 최대 약 4 cm |
| 1.0 rad/s로 돌 때 같은 시간의 방향 오차 [계산] | 보정함 | 최대 약 8도 |

**끄는 쪽이 꼭 안전한 것은 아니다.** 명령은 빨라지지만 장애물을 실제보다 멀리 볼 수 있다. 그래서 지연과 거리를 함께 본다.

### 순서
켬·끔을 번갈아 3쌍 달린다 (켬끔, 끔켬, 켬끔). 같은 출발점, 같은 목표, 같은 상자 자리, 같은 속도로 한다. 사람이 정지 버튼 옆에 있는다.
```bash
# 1) 켜기. 끔일 때만 마지막 값을 false로 (MPPI)
ros2 launch ../mppi_tuning/real/mppi.launch.py map:=<map.yaml> namespace:=robot4 base_shift_correction:=true
#    ant_solo를 쓸 때는 먼저 다시 빌드한다: colcon build --packages-select ant_solo
ros2 launch ant_solo nav2.launch.py db:=<ant.db> namespace:=robot4 base_shift_correction:=true
# 2) 켠 값이 맞는지 확인하고, 그 이름으로 기록한다 (rosbag에는 이 값이 남지 않는다)
ros2 param get /robot4/collision_monitor base_shift_correction
../../data/record.sh shift_on_1 /robot4          # 끔이면 shift_off_1
# 3) 상자 앞에서 가장 가까워진 거리를 줄자로 재서 적는다
# 4) 3쌍이 끝나면 비교한다
/usr/bin/python3 analyze.py --before ~/bags/shift_on_{1,2,3} --after ~/bags/shift_off_{1,2,3}
```

### 판정 (2027-01-02, 결과를 보기 전에 정함 [제안])
끄기로 정하려면 모두 맞아야 한다. 하나라도 어긋나면 켠 채로 둔다.
1. 접촉 0회
2. 충돌 방지 구간의 중앙값이 3쌍 모두 30 ms 이상 줄어듦
3. 상자와의 최소 거리가 켰을 때보다 2 cm 넘게 짧아지지 않음 (3쌍 모두)

## 이것으로 결론 내리면 안 되는 것
- **센서 나이**에는 로봇과 PC의 시계 차이가 들어 있다. 기록끼리 비교하지 않는다.
- **시뮬레이션** 값은 실물 지연의 근거가 아니다. 둘을 섞은 비교는 거절한다. `/clock`이 없으면 실물로 본다.
- 도착 시각은 기록 프로그램이 받은 시각이다. 기록 자체가 밀리면 지연처럼 보인다.
- 장애물이 나타나서 느려지기까지의 시간은 재지 않는다.
- 커널 수치는 켠 기기의 것이고 1초 평균이다. 1초보다 짧은 튐은 묻힐 수 있다.

## 시험
```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q
```
