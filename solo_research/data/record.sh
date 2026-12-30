#!/bin/bash
# 임무 하나를 기록한다. 사용법: ./record.sh <임무 ID> [네임스페이스, 예: /robot4]   끝내기: Ctrl+C
ID=${1:?임무 ID가 필요합니다}; NS=${2:-}; OUT=${BAG_DIR:-$HOME/bags}/$ID; mkdir -p "$(dirname "$OUT")"
T=(scan odom tf tf_static map amcl_pose localization/match map/status plan cmd_vel_nav cmd_vel_smoothed cmd_vel collision_monitor_state
   hazard_detection cmd_vel_checked safety/locked obstacle_cloud mission/state mission/obstacle
   behavior_tree_log battery_state local_costmap/costmap navigate_to_pose/_action/status navigate_to_pose/_action/feedback)
exec ros2 bag record -s mcap --compression-mode file --compression-format zstd --include-hidden-topics \
  --topics "${T[@]/#/$NS/}" -o "$OUT"
