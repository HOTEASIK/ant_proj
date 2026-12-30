"""바퀴 위치(/robot4/odom)가 나올 때까지 기다린다. 사용: wait_odom.py <초>. 나오면 0, 안 나오면 1로 끝난다."""
import sys,time,rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as Q
rclpy.init();n=rclpy.create_node('wait_odom');got=[];n.create_subscription(Odometry,'/robot4/odom',got.append,Q);e=time.time()+float(sys.argv[1])
while time.time()<e and len(got)<5: rclpy.spin_once(n,timeout_sec=.2)
sys.exit(len(got)<5)
