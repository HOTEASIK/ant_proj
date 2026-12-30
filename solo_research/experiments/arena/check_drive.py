"""mdf_arena 주행 1회 확인. 사용: check_drive.py <x> <y> <yaw> [undock] --ros-args -r /tf:=tf -r /tf_static:=tf_static
 undock: 먼저 도크에서 나온다.
 출력: 결과, 시간, 실제 위치와 AMCL의 차이(err_m), 목표와의 차이, 라이다와 지도의 거리"""
import math,sys,time,numpy as np,rclpy,yaml
from PIL import Image
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data as Q
from geometry_msgs.msg import PoseWithCovarianceStamped as PC,PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose
from irobot_create_msgs.action import Undock
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer,TransformListener
from scipy.ndimage import distance_transform_edt
t00=time.time()
goal=tuple(map(float,sys.argv[1:4]))
rclpy.init();n=rclpy.create_node('drivecheck',namespace='robot4',parameter_overrides=[Parameter('use_sim_time',value=True)])
L={};mins=[]
b=Buffer();tl=TransformListener(b,n)
n.create_subscription(Odometry,'sim_ground_truth_pose',lambda m:L.update(gt=m.pose.pose),Q)
n.create_subscription(PC,'amcl_pose',lambda m:L.update(amcl=m.pose.pose),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
def sc(m):
    L['scan']=m; r=np.array(m.ranges); r=r[np.isfinite(r)&(r>.17)]
    if len(r): mins.append(r.min())
n.create_subscription(LaserScan,'scan',sc,Q)
def spin(s):
    e=time.time()+s
    while time.time()<e: rclpy.spin_once(n,timeout_sec=.05)
def state(x):
    c=n.create_client(GetState,x+'/get_state')
    if not c.wait_for_service(3): return 'no service'
    f=c.call_async(GetState.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=3);return f.result() and f.result().current_state.label
yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2))
P=lambda p:(round(p.position.x,3),round(p.position.y,3),round(yaw(p.orientation),3))
e0=time.time()
while time.time()-e0<20 and not('gt' in L and 'scan' in L): spin(.5)
print('gt',P(L['gt']) if 'gt' in L else None,'scan','scan' in L)
s=[next((g for g in(state(x) for _ in range(5)) if g),None) for x in('amcl','planner_server','controller_server','bt_navigator')]   # 응답을 놓치면 다시 묻는다
if s!=['active']*4: sys.exit(f'Nav2가 다 켜지지 않음 {s}. activate.py를 먼저 실행')
if 'undock' in sys.argv:
    u=ActionClient(n,Undock,'undock');u.wait_for_server(10);f=u.send_goal_async(Undock.Goal());rclpy.spin_until_future_complete(n,f,timeout_sec=5)
    r=f.result().get_result_async();rclpy.spin_until_future_complete(n,r,timeout_sec=20);print('undock',r.done() and r.result().status);spin(1)
a=ActionClient(n,NavigateToPose,'navigate_to_pose');assert a.wait_for_server(20)
p=PoseStamped();p.header.frame_id='map';p.pose.position.x,p.pose.position.y=goal[:2];p.pose.orientation.z,p.pose.orientation.w=math.sin(goal[2]/2),math.cos(goal[2]/2)
mins.clear();rec=[0];c0=n.get_clock().now().nanoseconds;w=time.time()
f=a.send_goal_async(NavigateToPose.Goal(pose=p),feedback_callback=lambda m:rec.__setitem__(0,m.feedback.number_of_recoveries));rclpy.spin_until_future_complete(n,f,timeout_sec=5)
h=f.result();print('accepted',h.accepted)
if h.accepted:
    r=h.get_result_async();rclpy.spin_until_future_complete(n,r,timeout_sec=60)
    sim=(n.get_clock().now().nanoseconds-c0)/1e9
    if not r.done(): h.cancel_goal_async()
    print('status',r.result().status if r.done() else 'timeout','sim_s',round(sim,1),'rtf',round(sim/(time.time()-w),2),'recov',rec[0],'min_scan',round(float(min(mins)),3))
spin(1)   # amcl_pose는 0.25 m 움직일 때만 나오므로 멈춘 뒤에는 옛값이다. tf로 잰다
e0=time.time()
while time.time()-e0<15 and not b.can_transform('map','base_link',rclpy.time.Time()): spin(.2)
w=b.lookup_transform('map','base_link',rclpy.time.Time()).transform;g=P(L['gt']);am=(round(w.translation.x,3),round(w.translation.y,3),round(yaw(w.rotation),3))
print('gt',g,'tf',am,'err_m',round(math.dist(g[:2],am[:2]),3),'goal_err',round(math.dist(g[:2],goal[:2]),3))
# 실제 위치에서 라이다 점을 지도에 겹쳐 벽과의 거리
D=''+__import__('os').path.expanduser('~/claude/arena_world/maps/mdf_arena/')+'';y=yaml.safe_load(open(D+'map.yaml'));occ=np.array(Image.open(D+'map.pgm'))[::-1]==0
d=distance_transform_edt(~occ)*y['resolution'];m=L['scan'];r=np.array(m.ranges);k=np.isfinite(r)&(r>.17)
t=b.lookup_transform('base_link',m.header.frame_id,rclpy.time.Time()).transform;ly=yaw(t.rotation)
an=m.angle_min+np.arange(len(r))*m.angle_increment;lx,lyy=r[k]*np.cos(an[k]+ly)+t.translation.x,r[k]*np.sin(an[k]+ly)+t.translation.y
X=g[0]+lx*np.cos(g[2])-lyy*np.sin(g[2]);Y=g[1]+lx*np.sin(g[2])+lyy*np.cos(g[2])
i=((X-y['origin'][0])/y['resolution']).astype(int);j=((Y-y['origin'][1])/y['resolution']).astype(int);ok=(i>=0)&(j>=0)&(i<occ.shape[1])&(j<occ.shape[0])
e=np.full(len(i),9.);e[ok]=d[j[ok],i[ok]];print('lidar-map median',round(float(np.median(e)),3),'within 0.1m',round(float((e<.1).mean()),3),'n',len(e),'total',round(time.time()-t00))
