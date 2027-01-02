# 터미네이터 레이아웃 robot4의 칸마다 쓰는 시작 파일.  terminator -u -l robot4
# 환경을 준비하고 그 칸의 명령을 기록(↑)에 넣는다. 아무것도 자동으로 실행하지 않는다. PANE은 레이아웃이 정한다
source ~/.bashrc
source ~/ant_proj/install/setup.bash
cd ~/ant_proj/solo_research/experiments/mppi_tuning/real

# COMMANDS의 마지막 것이 ↑ 한 번에 나온다. 로봇이 움직이는 명령은 ↑ 한 번에 나오지 않게 앞에 둔다 (6번 칸은 drive.py가 yes를 묻는다)
case "$PANE" in
    1) NAME='1. 독에서 내리기, 센서 확인'
       COMMANDS=('ros2 action send_goal /robot4/undock irobot_create_msgs/action/Undock "{}"' 'ros2 topic hz /robot4/scan')
       NOTE='↑ 한 번: LiDAR 확인.  ↑ 두 번: ★ 독에서 내리기 (로봇이 움직인다. 뒤쪽 1 m를 비운다). 6번이 알아서 내리므로 보통은 필요 없다' ;;
    2) NAME='2. 깊이 영상 처리'
       COMMANDS=('ros2 launch ./pc_sensors.launch.py namespace:=robot4')
       NOTE='독에서 내리면 "깊이 ○ Hz"가 나와야 한다' ;;
    3) NAME='3. 주행 프로그램'
       COMMANDS=('ros2 launch ./mppi.launch.py map:=$HOME/ant_proj/maps/arena_slam_20261230.yaml namespace:=robot4 lock:=true obstacles:=depth'
                 'ros2 launch ./mppi.launch.py map:=$HOME/ant_proj/maps/arena_slam_20261230.yaml namespace:=robot4 lock:=true obstacles:=lidar')
       NOTE='↑ 한 번: LiDAR 모드 (첫 주행).  ↑ 두 번: 카메라 모드' ;;
    4) NAME='4. RViz'
       COMMANDS=('ros2 launch ./view.launch.py namespace:=robot4')
       NOTE='2D Pose Estimate로 위치를 찍는다. LiDAR 점이 벽과 겹치지 않으면 달리지 않는다' ;;
    5) NAME='5. 정지 담당'
       COMMANDS=('/usr/bin/python3 stop_guard.py --robot robot4')
       NOTE='달리기 전에 켠다. 이 칸에서 Ctrl+C를 누르면 로봇이 멈춘다' ;;
    6) NAME='6. 주행'
       COMMANDS=('/usr/bin/python3 drive.py go robot -7.10 -0.09 180 --speed 50 --guard --flame --label flame_1'
                 '/usr/bin/python3 drive.py dock robot --speed 50 --guard --label back_L1'
                 '/usr/bin/python3 drive.py go robot -7.10 -0.09 180 --speed 50 --guard --label base_L1')
       NOTE='★ 로봇이 움직인다. 움직이기 전에 yes를 묻는다. 달릴 때마다 --label을 바꾼다
↑ 한 번: 적재로 (독에 있으면 먼저 내린다).  ↑ 두 번: 돌아와 독에 들어가기.  ↑ 세 번: 적재로 + 플레임그래프' ;;
    7) NAME='7. CPU·GPU 사용량, 플레임그래프'
       COMMANDS=('sudo sysctl kernel.perf_event_paranoid=2'
                 '/usr/bin/python3 perfmon.py ~/bags/mppi_real/$(date +%Y%m%d_%H%M%S)_idle --robot robot4 --flame --seconds 20'
                 '/usr/bin/python3 metrics.py ~/bags/mppi_real/*_robot_base_L*/'
                 '/usr/bin/python3 profile_report.py --open')
       NOTE='↑ 한 번: 최근 기록의 보고서 열기.  ↑ 두 번: 기준 주행의 지표.  ↑ 세 번: 달리지 않고 20초 재기.  ↑ 네 번: 플레임그래프 허용 (재부팅마다 한 번)' ;;
    *) NAME='PANE이 없음'; COMMANDS=(); NOTE='' ;;
esac
COLOR=36; case "$PANE" in 5) COLOR=31;; 6) COLOR=33;; esac
printf '\e[1;%sm%s\e[0m\n%s\n' "$COLOR" "$NAME" "$NOTE"

# 이 칸의 기록은 따로 둔다. ↑에 다른 명령이 섞이지 않고, 로봇을 움직이는 명령이 다른 터미널의 ↑에 나오지도 않는다
unset HISTFILE
pane_before=("${PROMPT_COMMAND[@]}")
pane_once() {
    local c
    for c in "${COMMANDS[@]}"; do history -s "$c"; done
    PROMPT_COMMAND=("${pane_before[@]}")
}
PROMPT_COMMAND=("${pane_before[@]}" pane_once)
