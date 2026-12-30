# localization/env.sh와 같은 격리: 도메인 79, 127.0.0.1만 사용. 실제 로봇과 통신하지 않는다.
source "$(dirname "${BASH_SOURCE[0]}")/../controller/env.sh"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
export GZ_PARTITION=navstudyP FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.cache/navstudyP/loopback.xml
