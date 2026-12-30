#!/bin/bash
# 경기장 시뮬레이션 + 단독 주행 전체. 도메인 79, 이 PC 안에서만 통신한다. 끝내기: Ctrl+C
# 필요한 것: ~/claude/arena_world, solo_research/experiments (EXP로 위치를 바꿀 수 있음)
cd "$(dirname "$0")"; EXP=${EXP:-$(cd ../../../solo_research/experiments && pwd)}; W=$HOME/claude/arena_world
source "$EXP/nav2_plugins/env.sh"; source ../../../install/setup.bash; export GZ_PARTITION=antsolo
mkdir -p ~/.cache/antsolo; cp "$EXP/localization/loopback.xml" ~/.cache/antsolo/; export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.cache/antsolo/loopback.xml
[ "$1" = env ] && { shift; exec "$@"; }      # sim.sh env <명령>: 같은 격리 환경에서 명령 하나만 실행
tree() { local c; for c in $(pgrep -P $1); do tree $c; echo $c; done; }
stop() { trap '' INT TERM; trap - EXIT; local all=$(tree $$); kill -INT $all 2>/dev/null
  for i in $(seq 10); do ps -o pid= -p $(echo $all | tr ' ' ',') >/dev/null 2>&1 || break; sleep 1; done; kill -KILL $all 2>/dev/null; exit 0; }
trap stop EXIT INT TERM
for p in $(pgrep -f '^gz sim'); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=79" && { echo 'SIM: 실패 - 도메인 79 시뮬레이션이 이미 켜져 있음'; exit 1; }; done
ros2 launch $W/launch/arena.launch.py config:="$EXP/nav2_plugins/params/scene.yaml" headless:=${HEADLESS:-true} rviz:=false localization:=false nav2:=false &
/usr/bin/python3 "$EXP/arena/wait_odom.py" 45
for i in 1 2 3; do
  /usr/bin/python3 "$EXP/arena/wait_odom.py" 5 && break
  timeout 40 ros2 run controller_manager spawner joint_state_broadcaster diffdrive_controller -c /robot4/controller_manager
done
/usr/bin/python3 "$EXP/arena/wait_odom.py" 5 || { echo "SIM: 실패 - odom 없음"; exit 1; }
/usr/bin/python3 fake_inputs.py --ros-args -r __ns:=/robot4 -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true &
ros2 launch ant_solo nav2.launch.py db:="${DB:-$EXP/../data/ant.db}" namespace:=robot4 use_sim_time:=true lock:=true &
echo "SIM: 준비됨"
wait
