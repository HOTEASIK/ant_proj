# controller/env.sh와 같은 격리(도메인 79, 이 PC 안)지만 디스커버리 서버를 쓰지 않는다.
# 서버를 거치면 켤 때 일부 노드가 다른 노드에 끝까지 보이지 않아 서비스 응답이 사라졌다 (2026-12-29). 대신 loopback.xml로 127.0.0.1에만 묶는다.
source "$(dirname "${BASH_SOURCE[0]}")/../controller/env.sh"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
export GZ_PARTITION=navstudyA FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.cache/navstudyA/loopback.xml
