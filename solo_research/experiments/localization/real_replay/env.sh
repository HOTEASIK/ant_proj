# 실제 로봇과 섞이지 않게 이 PC 안(127.0.0.1)에서만 통신한다. ROS_DOMAIN_ID는 run_all.py가 실행마다 다르게 준다
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/ant_proj/solo_research/experiments/localization/loopback.xml
