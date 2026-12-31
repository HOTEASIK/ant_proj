#!/bin/bash
# 시험 3: 가제보 + src/ant_solo 전체 + 임무 노드. 도메인 79, 이 PC 안에서만. 사용: gz_check.sh <결과 폴더> ["구역수:녹화:호출구역:단계:내림확인방법" ...]
# 다른 시뮬레이션이 켜져 있으면 시작하지 않는다. 여기서 켠 것만 끈다.
cd "$(dirname "$0")"; OUT=$1; shift; SIM=$(realpath ../../../../../src/ant_solo/sim/sim.sh); mkdir -p "$OUT"
pgrep -f '^gz sim|python3 .*/(tune|objects_session)\.py' >/dev/null && { echo '다른 시뮬레이션이 켜져 있어 시작하지 않음'; exit 1; }
setsid "$SIM" > "$OUT/sim.log" 2>&1 & S=$!
M=; C=; trap 'kill -TERM $C $M $S 2>/dev/null; wait $S 2>/dev/null' EXIT; trap 'exit 1' INT TERM
# 시뮬레이션이 준비될 때까지 90초 기다린다
for i in $(seq 90); do grep -q 'SIM: ' "$OUT/sim.log" && break; sleep 1; done; grep 'SIM: ' "$OUT/sim.log"; grep -q 'SIM: 준비됨' "$OUT/sim.log" || exit 1
R=0
# 시험마다 임무 노드와 채점기를 새로 켜고, 하나라도 실패하면 1로 끝난다
for c in "${@:-2:swap_12:위쪽 방:TO_WORKER:bumper}"; do
  IFS=: read -r N REC ZONE WHEN HOW <<< "$c"; HOW=${HOW:-bumper}; echo "== $N구역 $REC ($WHEN, $HOW)"
  "$SIM" env /usr/bin/python3 "$PWD/mission_node.py" --ros-args -r __ns:=/robot4 -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true -p recording:=$REC -p zones:=$N -p when:=$WHEN > "$OUT/node_${N}_$HOW.log" 2>&1 & M=$!
  "$SIM" env /usr/bin/python3 "$PWD/gz_check.py" $N "$(realpath "$OUT")/gz_${N}_$HOW.json" "$ZONE" "$HOW" & C=$!
  wait $C || R=1
  kill -TERM $M; wait $M 2>/dev/null; M=; C=
done
exit $R
