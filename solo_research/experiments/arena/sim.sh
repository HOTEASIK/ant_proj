#!/bin/bash
# 새 경기장(mdf_arena) Gazebo + TurtleBot 4 → 바퀴 제어기 확인 → AMCL, Nav2. 이 PC 안에서만 통신한다. 끝내기: Ctrl+C
# 노드 60여 개를 한꺼번에 켜면 서비스 응답이 사라져 바퀴 제어기, AMCL, Nav2가 멈추므로 나눠서 켠다.
# 사용: ./sim.sh [nav2 설정 파일]    화면 보기: HEADLESS=false RVIZ=true ./sim.sh
cd "$(dirname "$0")"; source ../controller/env.sh
unset ROS_SUPER_CLIENT   # 노드 60여 개가 서로의 정보를 모두 받으면 켤 때 응답이 사라진다. 명령 도구만 켠다
# robot3은 기본으로 세워 둔 모형이다. ROS까지 켠 두 대(SCENE=mdf_arena)는 Nav2와 합쳐 참가 노드가 한 도메인의 한도(약 100개)를 넘어, 늦게 켠 노드와 명령 도구가 연결되지 않는다
W=$HOME/claude/arena_world; P=${1:-$HOME/turtlebot4_ws/src/turtlebot4/turtlebot4_navigation/config/nav2.yaml}
N="namespace:=robot4 use_sim_time:=true"
# 끝낼 때 launch가 부른 launch까지 모두 끈다. 하나라도 남으면 다음 실행과 섞인다
tree() { local c; for c in $(pgrep -P $1); do tree $c; echo $c; done; }
stop() { trap '' INT TERM; trap - EXIT; local all=$(tree $$); kill -INT $all 2>/dev/null
  for i in $(seq 10); do ps -o pid= -p $(echo $all | tr ' ' ',') >/dev/null 2>&1 || break; sleep 1; done; kill -KILL $all 2>/dev/null; exit 0; }
trap stop EXIT INT TERM
fastdds discovery -i 0 -l 127.0.0.1 -p 11899 &
sleep 2
ros2 launch $W/launch/arena.launch.py config:=$W/config/${SCENE:-mdf_arena_solo}.yaml headless:=${HEADLESS:-true} rviz:=false localization:=false nav2:=false &
/usr/bin/python3 wait_odom.py 45
for i in 1 2 3; do
  /usr/bin/python3 wait_odom.py 5 && break
  echo "SIM: 바퀴 제어기 다시 켜기 $i"
  timeout 40 ros2 run controller_manager spawner joint_state_broadcaster diffdrive_controller -c /robot4/controller_manager
done
/usr/bin/python3 wait_odom.py 5 || { echo "SIM: 실패 - odom 없음"; exit 1; }
echo "SIM: 바퀴 정상, 위치 추정과 Nav2 켜기"
ros2 launch turtlebot4_navigation localization.launch.py $N map:=$W/maps/mdf_arena/map.yaml &
ros2 launch turtlebot4_navigation nav2.launch.py $N params_file:="$P" &
[ "$RVIZ" = true ] && ros2 launch turtlebot4_viz view_navigation.launch.py $N &
echo "SIM: 준비됨. 다른 터미널에서 activate.py 실행"
wait
