#!/bin/bash
# YOLO가 있는 파이썬에서 가제보의 영상도 받을 수 있게 켠다. sim_live.py와 run.sh가 쓴다
source /opt/ros/jazzy/setup.bash; exec ~/YOLO/.venv/bin/python "$@"
