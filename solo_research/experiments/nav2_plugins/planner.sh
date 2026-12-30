#!/bin/bash
# Planner 비교: 140쌍 × 방식 6 × 팽창 2 = 1,680개. 이 PC 안에서만 실행한다. 결과: result/planner_*.csv, planner.md
cd "$(dirname "$0")"; mkdir -p result
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT; export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash; /usr/bin/python3 make_params.py
B=/opt/ros/jazzy/lib
for c in R0.45 R1.00; do
  L=result/planner_$c.log; pids=()
  $B/nav2_map_server/map_server --ros-args -p yaml_filename:=$HOME/claude/arena_world/maps/mdf_arena/map.yaml > $L 2>&1 & pids+=($!)
  $B/nav2_planner/planner_server --ros-args --params-file params/planner_$c.yaml >> $L 2>&1 & pids+=($!)
  $B/tf2_ros/static_transform_publisher --x 1.5 --y 2 --frame-id map --child-frame-id base_link > /dev/null 2>&1 & pids+=($!)
  $B/nav2_lifecycle_manager/lifecycle_manager --ros-args -p autostart:=true -p node_names:="[map_server, planner_server]" >> $L 2>&1 & pids+=($!)
  timeout 900 /usr/bin/python3 planner_bench.py $c result/planner_$c.csv || echo "$c 실패. $L 확인"
  kill "${pids[@]}"; wait "${pids[@]}" 2>/dev/null
done
/usr/bin/python3 analyze_planner.py | tee result/planner.md
