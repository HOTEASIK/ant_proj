#!/bin/bash
# 가짜 로봇의 앞 범퍼를 민다. 예: ./push_bumper.sh 2  (두 번)   ./push_bumper.sh 1 3.0  (한 번, 3초 누름)
source "$(dirname "$0")/env.sh"
for i in $(seq ${1:-2}); do ros2 topic pub --once /sim/bump std_msgs/msg/String "{data: '{\"s\": ${2:-0.2}}'}" >/dev/null; done
