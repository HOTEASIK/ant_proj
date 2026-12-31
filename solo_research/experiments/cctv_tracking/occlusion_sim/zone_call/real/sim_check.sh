#!/bin/bash
# live.py를 가제보에서 점검한다. 도메인 79, 이 PC 안에서만 통신한다. 여기서 켠 것만 끈다. 사용: ./sim_check.sh <기록 폴더>
cd "$(dirname "$0")"; OUT=${1:?기록 폴더}; mkdir -p "$OUT"; SIM=$(realpath ../../../../mppi_tuning/real/sim.sh)
pgrep -f '^gz sim|python3 .*/(tune|objects_session)\.py' >/dev/null && { echo '다른 시뮬레이션이 켜져 있어 시작하지 않음'; exit 1; }
setsid "$SIM" > "$OUT/sim.log" 2>&1 & S=$!; C=
trap 'kill -INT $C 2>/dev/null; kill -TERM $S 2>/dev/null; wait $S 2>/dev/null' EXIT; trap 'exit 1' INT TERM
# 시뮬레이션이 준비될 때까지 100초 기다린다
for i in $(seq 100); do grep -q 'SIM: ' "$OUT/sim.log" && break; sleep 1; done; grep -q 'SIM: 준비됨' "$OUT/sim.log" || { echo '시뮬레이션이 안 켜짐'; exit 1; }
"$SIM" env /usr/bin/python3 "$PWD/sim_check.py" & C=$!
wait $C
