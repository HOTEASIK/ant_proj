#!/bin/bash
# 사용법: ./run.sh [출발-도착 쌍 개수]   로봇과 통신하지 않도록 이 PC 안에서만 실행한다.
cd "$(dirname "$0")"; N=${1:-100}
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
NAV=~/turtlebot4_ws/src/turtlebot4/turtlebot4_navigation; MAP=$NAV/maps/warehouse.yaml
for c in "R0.45_S4.0 0.45 4.0" "R1.00_S2.0 1.00 2.0"; do
  set -- $c; /usr/bin/python3 make_params.py $NAV/config/nav2.yaml params_$1.yaml $2 $3
  pids=()
  /opt/ros/jazzy/lib/nav2_map_server/map_server --ros-args -p yaml_filename:=$MAP > log_$1.txt 2>&1 & pids+=($!)
  /opt/ros/jazzy/lib/nav2_planner/planner_server --ros-args --params-file params_$1.yaml >> log_$1.txt 2>&1 & pids+=($!)
  /opt/ros/jazzy/lib/tf2_ros/static_transform_publisher --frame-id map --child-frame-id base_link > /dev/null 2>&1 & pids+=($!)
  /opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -p autostart:=true -p node_names:="[map_server, planner_server]" >> log_$1.txt 2>&1 & pids+=($!)
  timeout 400 /usr/bin/python3 bench.py $MAP result_$1.csv $1 $N
  kill "${pids[@]}"; wait "${pids[@]}" 2>/dev/null
done
