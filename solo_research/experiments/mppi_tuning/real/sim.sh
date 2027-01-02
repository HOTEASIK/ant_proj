#!/bin/bash
# 실물용 파일(mppi.launch.py, drive.py)을 Gazebo에서 시험한다. 도메인 79, 이 PC 안에서만 통신한다. 끝내기: Ctrl+C
#   ./sim.sh                                                   터미널 1. "SIM: 준비됨"까지 기다림
#   ./sim.sh env /usr/bin/python3 sim_check.py                 터미널 2. 자동 점검
#   ./sim.sh env /usr/bin/python3 drive.py go base 1.5 2.0 0   터미널 2. 손으로 달려 보기
HERE=$(cd "$(dirname "$0")" && pwd); STUDY=$(cd "$HERE/../../nav2_plugins" && pwd); W=$HOME/claude/arena_world
# ../nav2_plugins의 환경(도메인 79, 이 PC 안에서만)을 그대로 쓴다. GZ_PARTITION은 다른 가제보와 섞이지 않게 나누는 이름이다
cd "$STUDY"; source env.sh; source "$HERE/../../../../install/setup.bash"; export GZ_PARTITION=mppireal
# loopback.xml: 통신을 이 PC 안으로 묶는 설정. 실제 로봇에 명령이 가지 않게 한다
mkdir -p ~/.cache/navstudyP_real; cp ../localization/loopback.xml ~/.cache/navstudyP_real/; export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.cache/navstudyP_real/loopback.xml
# ./sim.sh env <명령>: 시뮬레이션은 켜지 않고 같은 환경에서 명령만 실행한다
cd "$HERE"; [ "$1" = env ] && { shift; exec "$@"; }
# 끝낼 때 자식 프로세스까지 모두 끈다. 10초 안에 안 꺼지면 강제로 끈다
tree() { local c; for c in $(pgrep -P $1); do tree $c; echo $c; done; }
stop() { trap '' INT TERM; trap - EXIT; local all=$(tree $$); kill -INT $all 2>/dev/null
  for i in $(seq 10); do ps -o pid= -p $(echo $all | tr ' ' ',') >/dev/null 2>&1 || break; sleep 1; done; kill -KILL $all 2>/dev/null; exit 0; }
trap stop EXIT INT TERM
# 이미 켜진 시뮬레이션이 있으면 섞이므로 시작하지 않는다
for p in $(pgrep -f '^gz sim'); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=79" && { echo 'SIM: 실패 - 도메인 79 시뮬레이션이 이미 켜져 있음'; exit 1; }; done
WAIT="/usr/bin/python3 $STUDY/../arena/wait_odom.py"
# 1) 경기장과 로봇
ros2 launch $W/launch/arena.launch.py config:="${SCENE:-$STUDY/params/scene.yaml}" headless:=${HEADLESS:-true} rviz:=false localization:=false nav2:=false &
$WAIT 45
# 2) 바퀴 제어기. 켤 때 응답을 놓칠 수 있어 세 번까지 다시 한다
for i in 1 2 3; do $WAIT 5 && break; timeout 40 ros2 run controller_manager spawner joint_state_broadcaster diffdrive_controller -c /robot4/controller_manager; done
$WAIT 5 || { echo "SIM: 실패 - odom 없음"; exit 1; }
# 3) 실물과 같은 launch 파일. OBSTACLES, SHIM, SHIFT, INFLATION, DEPTH_TIME으로 값을 바꾼다
ros2 launch "$HERE/mppi.launch.py" map:=$W/maps/mdf_arena/map.yaml namespace:=robot4 use_sim_time:=true lock:=true obstacles:=${OBSTACLES:-lidar} shim:=${SHIM:-false} base_shift_correction:=${SHIFT:-true} inflation:=${INFLATION:-0.45} depth_time:=${DEPTH_TIME:-4.5} &
echo "SIM: 준비됨"
wait
