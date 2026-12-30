#!/bin/bash
# 시험판 실행. 끝내려면 Ctrl+C. 시험 기록은 켤 때마다 새로 만든다.
cd "$(dirname "$0")"; [ -d .venv ] && [ -d install ] || ./setup.sh || exit 1
source ./env.sh; P=.venv/bin/python; export PYTHONUNBUFFERED=1
$P db.py || exit 1; mkdir -p log
$P robot_sim.py >log/robot.log 2>&1 & A=$!; $P mission_node.py >log/mission.log 2>&1 & B=$!
trap 'kill $A $B $C 2>/dev/null; wait 2>/dev/null' EXIT; trap 'exit 0' INT TERM
echo "작업자 화면 http://127.0.0.1:${PORT:-8000}/         번호 101 또는 102, 비밀번호 test1234"
echo "관제 화면   http://127.0.0.1:${PORT:-8000}/control  번호 900, 비밀번호 test1234"
$P -m uvicorn server:app --host 127.0.0.1 --port ${PORT:-8000} --log-level warning & C=$!; wait $C
