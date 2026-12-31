#!/bin/bash
# 주행 실험용 시뮬레이션 (경기장 + AMCL + Nav2). 보통은 run_all.py가 켠다. 끝내기: Ctrl+C
cd "$(dirname "$0")"; mkdir -p ~/.cache; ln -sfn "$PWD" ~/.cache/navstudyP   # Nav2가 한글 경로를 깨뜨려 영문 바로가기를 쓴다
cp -u ../localization/loopback.xml loopback.xml; source env.sh
W=$HOME/claude/arena_world; P=$HOME/.cache/navstudyP/params
tree() { local c; for c in $(pgrep -P $1); do tree $c; echo $c; done; }
stop() { trap '' INT TERM; trap - EXIT; local all=$(tree $$); kill -INT $all 2>/dev/null
  for i in $(seq 10); do ps -o pid= -p $(echo $all | tr ' ' ',') >/dev/null 2>&1 || break; sleep 1; done; kill -KILL $all 2>/dev/null; exit 0; }
trap stop EXIT INT TERM
# 어떤 실험이든 도메인 79를 쓰는 시뮬레이션이 있으면 섞이므로 켜지 않는다
for p in $(pgrep -f '^gz sim'); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "ROS_DOMAIN_ID=79" && { echo 'SIM: 실패 - 도메인 79 시뮬레이션이 이미 켜져 있음'; exit 1; }; done
ros2 launch $W/launch/arena.launch.py config:=$P/${SCENE:-scene.yaml} headless:=${HEADLESS:-true} rviz:=false localization:=false nav2:=false &
/usr/bin/python3 ../arena/wait_odom.py 45
for i in 1 2 3; do
  /usr/bin/python3 ../arena/wait_odom.py 5 && break
  echo "SIM: 바퀴 제어기 다시 켜기 $i"
  timeout 40 ros2 run controller_manager spawner joint_state_broadcaster diffdrive_controller -c /robot4/controller_manager
done
/usr/bin/python3 ../arena/wait_odom.py 5 || { echo "SIM: 실패 - odom 없음"; exit 1; }
C="-r __ns:=/robot4 -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true"
ros2 run nav2_map_server map_server --ros-args $C -p yaml_filename:=${MAPFILE:-$W/maps/mdf_arena/map.yaml} &
ros2 run nav2_amcl amcl --ros-args --params-file $P/amcl.yaml $C &
ros2 launch turtlebot4_navigation nav2.launch.py namespace:=robot4 use_sim_time:=true params_file:=$P/${NAVFILE:-nav2.yaml} &
[ -n "$ROBOT_LIKE" ] && /usr/bin/python3 "$ROBOT_LIKE" $C &      # 실물처럼 늦게 반응하게 한다 (mppi_tuning/robot_like.py)
echo "SIM: 준비됨"
wait
