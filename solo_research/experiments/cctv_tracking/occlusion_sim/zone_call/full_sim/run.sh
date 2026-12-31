#!/bin/bash
# 전체 순서를 가제보에서 한 번 돌려 rosbag과 영상(RViz 포함)을 만든다. 도메인 79, 이 PC 안에서만. 여기서 켠 것만 끈다. 사용: ./run.sh <결과 폴더(새 이름)>
# 중점에 물체가 있는 경우들: DIRECTOR=corner_director.py ./run.sh <결과 폴더>
# RViz 창이 화면에 뜬다. 최소화하면 녹화가 멈추므로 그대로 두거나 다른 창으로 덮는다.
cd "$(dirname "$0")"; OUT=${1:?결과 폴더}; [ -e "$OUT" ] && { echo "$OUT 이(가) 이미 있음"; exit 1; }; mkdir -p "$OUT"; OUT=$(realpath "$OUT"); SIM=$(realpath ../../../../mppi_tuning/real/sim.sh)
pgrep -f '^gz sim|python3 .*/(tune|objects_session)\.py' >/dev/null && { echo '다른 시뮬레이션이 켜져 있어 시작하지 않음'; exit 1; }
./gzpy.sh make_world.py "$OUT" || exit 1
/usr/bin/python3 make_rviz.py ../../../../mppi_tuning/real/mppi.rviz "$OUT/full.rviz" || exit 1
SCENE="$OUT/scene.yaml" setsid "$SIM" > "$OUT/sim.log" 2>&1 & S=$!; C= V= R=
trap 'kill -INT $C 2>/dev/null; [ -n "$C" ] && wait $C 2>/dev/null; kill -TERM $V 2>/dev/null; [ -n "$V" ] && wait $V 2>/dev/null; kill -TERM $R $S 2>/dev/null; wait $S 2>/dev/null' EXIT; trap 'exit 1' INT TERM
for i in $(seq 100); do grep -q 'SIM: ' "$OUT/sim.log" && break; sleep 1; done; grep -q 'SIM: 준비됨' "$OUT/sim.log" || { echo '시뮬레이션이 안 켜짐'; exit 1; }
"$SIM" env rviz2 -d "$OUT/full.rviz" -t full_sim_rviz --ros-args -r __ns:=/robot4 -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true > "$OUT/rviz.log" 2>&1 & R=$!
for i in $(seq 40); do W=$(xwininfo -root -tree | grep 'full_sim_rviz.*("rviz2"' | head -1 | awk '{print $1}'); [ -n "$W" ] && break; sleep .5; done; [ -n "$W" ] || { echo 'RViz 창이 없음'; exit 1; }
sleep 4; "$SIM" env /usr/bin/python3 "$PWD/video.py" "$OUT" "$W" > "$OUT/video.log" 2>&1 & V=$!
[ -n "$V" ] && sleep 6; "$SIM" env /usr/bin/python3 "$PWD/${DIRECTOR:-director.py}" "$OUT" & C=$!
wait $C; E=$?; C=; exit $E
