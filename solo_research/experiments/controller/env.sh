# 실제 로봇과 섞이지 않도록 이 PC의 디스커버리 서버(127.0.0.1)와 별도 도메인을 쓴다.
export ROS_DISCOVERY_SERVER=127.0.0.1:11899 ROS_SUPER_CLIENT=True ROS_DOMAIN_ID=79
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp GZ_PARTITION=navstudy79 GZ_IP=127.0.0.1
source /opt/ros/jazzy/setup.bash; source ~/turtlebot4_ws/install/setup.bash
[ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ] && export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json  # GPU 렌더링
