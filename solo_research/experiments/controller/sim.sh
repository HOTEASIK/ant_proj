#!/bin/bash
# 화면 없는 Gazebo + TurtleBot 4 + Nav2. 이 PC 안에서만 통신한다. 끝내기: Ctrl+C
cd "$(dirname "$0")"; source env.sh; /usr/bin/python3 make_params.py params.yaml
T=$(ros2 pkg prefix turtlebot4_gz_bringup)/share/turtlebot4_gz_bringup; C=$(ros2 pkg prefix irobot_create_gz_bringup)/share/irobot_create_gz_bringup
DS=$(ros2 pkg prefix turtlebot4_description)/share; CS=$(ros2 pkg prefix irobot_create_description)/share
export GZ_SIM_RESOURCE_PATH=$T/worlds:$C/worlds:$DS:$CS
trap 'kill -INT $(jobs -p) 2>/dev/null; sleep 5; kill -KILL $(jobs -p) 2>/dev/null' EXIT INT TERM
fastdds discovery -i 0 -l 127.0.0.1 -p 11899 &
sleep 2
gz sim -r -s --headless-rendering -v 1 warehouse.sdf & 
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' &
ros2 launch turtlebot4_gz_bringup turtlebot4_spawn.launch.py localization:=true x:=-4.0 y:=0.5 yaw:=1.5708 &
ros2 launch turtlebot4_navigation nav2.launch.py use_sim_time:=true params_file:=$PWD/params.yaml &
wait
