#!/bin/bash
# 실험 A용 시뮬레이션. 사용: ./sim.sh <amcl|slam|mapping> <map|ok|wheel>   끝내기: Ctrl+C
# 위치 추정 노드를 켜는 일(lifecycle)과 초기 위치는 session.py가 맡는다.
cd "$(dirname "$0")"; mkdir -p ~/.cache; source env.sh
ln -sfn "$PWD" ~/.cache/navstudyA   # 한글 경로 대신 쓰는 영문 바로가기
M=$1; W=$HOME/claude/arena_world; P=$HOME/.cache/navstudyA/params
tree() { local c; for c in $(pgrep -P $1); do tree $c; echo $c; done; }
stop() { trap '' INT TERM; trap - EXIT; local all=$(tree $$); kill -INT $all 2>/dev/null
  for i in $(seq 10); do ps -o pid= -p $(echo $all | tr ' ' ',') >/dev/null 2>&1 || break; sleep 1; done; kill -KILL $all 2>/dev/null; exit 0; }
trap stop EXIT INT TERM
pgrep -f '^gz sim' | xargs -r -I{} cat /proc/{}/environ 2>/dev/null | tr '\0' '\n' | grep -qx "GZ_PARTITION=$GZ_PARTITION" && { echo 'SIM: 실패 - 이미 켜져 있음'; exit 1; }
ros2 launch $W/launch/arena.launch.py config:=$P/scene_$2.yaml headless:=true rviz:=false localization:=false nav2:=false &
/usr/bin/python3 ../arena/wait_odom.py 45
for i in 1 2 3; do
  /usr/bin/python3 ../arena/wait_odom.py 5 && break
  echo "SIM: 바퀴 제어기 다시 켜기 $i"
  timeout 40 ros2 run controller_manager spawner joint_state_broadcaster diffdrive_controller -c /robot4/controller_manager
done
/usr/bin/python3 ../arena/wait_odom.py 5 || { echo "SIM: 실패 - odom 없음"; exit 1; }
C="-r __ns:=/robot4 -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true"
ros2 run nav2_map_server map_server --ros-args $C -p yaml_filename:=${NAV_MAP:-$W/maps/mdf_arena/map.yaml} &
case $M in
  amcl) ros2 run nav2_amcl amcl --ros-args --params-file $P/amcl.yaml $C & ;;
  slam) ros2 run slam_toolbox localization_slam_toolbox_node --ros-args --params-file $P/slam_loc.yaml $C -r __node:=slam_toolbox & ;;
  mapping) ros2 run slam_toolbox sync_slam_toolbox_node --ros-args --params-file $P/slam_mapping.yaml $C -r __node:=slam_toolbox & ;;
esac
ros2 launch turtlebot4_navigation nav2.launch.py namespace:=robot4 use_sim_time:=true params_file:=$P/nav2.yaml &
echo "SIM: 준비됨"
wait
