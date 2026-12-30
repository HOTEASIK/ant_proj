# 실제 로봇과 분리: 도메인 79, 이 PC 안에서만 통신
[ -n "$VIRTUAL_ENV" ] && PATH=$(echo "$PATH" | tr ':' '\n' | grep -vF "$VIRTUAL_ENV" | paste -sd:)
unset VIRTUAL_ENV PYTHONHOME ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
TRIAL="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
[ -f "$TRIAL/install/share/ant_interfaces/local_setup.bash" ] && source "$TRIAL/install/share/ant_interfaces/local_setup.bash"
export ROS_DOMAIN_ID=79 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
