#!/bin/bash
# 실물용 파일(mppi.launch.py, drive.py)을 Gazebo에서 시험한다. 도메인 79, 이 PC 안에서만 통신한다. 끝내기: Ctrl+C
#   ./sim.sh                                                   터미널 1. "SIM: 준비됨"까지 기다림
#   ./sim.sh env /usr/bin/python3 sim_check.py                 터미널 2. 자동 점검
#   ./sim.sh env /usr/bin/python3 drive.py go base 1.5 2.0 0   터미널 2. 손으로 달려 보기
HERE=$(cd "$(dirname "$0")" && pwd); STUDY=$(cd "$HERE/../../nav2_plugins" && pwd); W=$HOME/claude/arena_world
cd "$STUDY"; source env.sh; source "$HERE/../../../../install/setup.bash"; export GZ_PARTITION=mppireal
mkdir -p ~/.cache/navstudyP_real; cp ../localization/loopback.xml ~/.cache/navstudyP_real/; export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.cache/navstudyP_real/loopback.xml
cd "$HERE"; [ "$1" = env ] && { shift; exec "$@"; }
tree() { local c; for c in $(pgrep -P $1); do tree $c; echo $c; done; }
stop() { trap '' INT TERM; trap - EXIT; local all=$(tree $$); kill -INT $all 2>/dev/null
  for i in $(seq 10); do ps -o pid= -p $(echo $all | tr ' ' ',') >/dev/null 2>&1 || break; sleep 1; done; kill -KILL $all 2>/dev/null; exit 0; }
trap stop EXIT INT TERM
for p in $(pgrep -f '^gz sim'); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=79" && { echo 'SIM: 실패 - 도메인 79 시뮬레이션이 이미 켜져 있음'; exit 1; }; done
WAIT="/usr/bin/python3 $STUDY/../arena/wait_odom.py"
ros2 launch $W/launch/arena.launch.py config:="${SCENE:-$STUDY/params/scene.yaml}" headless:=${HEADLESS:-true} rviz:=false localization:=false nav2:=false &
$WAIT 45
for i in 1 2 3; do $WAIT 5 && break; timeout 40 ros2 run controller_manager spawner joint_state_broadcaster diffdrive_controller -c /robot4/controller_manager; done
$WAIT 5 || { echo "SIM: 실패 - odom 없음"; exit 1; }
ros2 launch "$HERE/mppi.launch.py" map:=$W/maps/mdf_arena/map.yaml namespace:=robot4 use_sim_time:=true lock:=true obstacles:=${OBSTACLES:-lidar} &
echo "SIM: 준비됨"
wait
