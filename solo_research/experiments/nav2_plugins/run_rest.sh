#!/bin/bash
# 남은 실험을 차례로 돌린다. 끊겨도 같은 명령으로 이어서 한다.  사용: run_rest.sh <main|rest> [먼저 끝나야 하는 프로세스 번호]
#   main  본선 360회 (약 5시간)
#   rest  가림 단계 180회 → 두 경기장의 남은 녹화 → 터틀봇4 기본 월드 3개 녹화 (약 6~7시간)
# 도는 동안 PC가 저절로 잠들지 않게 한다. 전원을 끄거나 덮개를 닫으면 멈출 수 있다.
cd "$(dirname "$0")"; PY=/usr/bin/python3; FINAL=MPPI_s2a5,RPP,Graceful; ALL=DWB,MPPI_s2a5,RPP,Graceful,ShimDWB
[ -z "$KEEP_AWAKE" ] && command -v systemd-inhibit >/dev/null && KEEP_AWAKE=1 exec systemd-inhibit --what=idle:sleep --who=nav2_plugins --why='Nav2 비교 실험' "$PWD/run_rest.sh" "$@"
[ -n "$2" ] && tail --pid="$2" -f /dev/null
case "$1" in
main) $PY -u run_all.py main $FINAL > result/main_run.log 2>&1; echo "본선 종료 코드 $?"; tail -60 result/main_run.log;;
rest) $PY -u run_all.py gap $FINAL > result/gap_run.log 2>&1; echo "가림 단계 종료 코드 $?"; tail -40 result/gap_run.log; $PY update_html.py
      $PY -u run_maps.py $ALL 4 mdf_arena,arena; $PY make_videos.py; $PY update_html.py
      $PY -u run_maps.py $ALL 4 depot,maze,warehouse; $PY make_videos.py;;
*) sed -n 2,5p "$0"; exit 1;;
esac
$PY update_html.py
