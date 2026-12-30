"""위치 추정과 Nav2를 순서대로 켠다 (/robot4): 지도와 AMCL → 초기 위치 → 나머지.
켜질 때 부하로 관리 노드가 응답을 놓치면 멈춰 있으므로 직접 켠다. 초기 위치는 시뮬레이터의 실제 자세를 쓴다."""
import sys,time,rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped as PC
from lifecycle_msgs.srv import ChangeState,GetState
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data as Q
LOC=['map_server','amcl']
NAV=['controller_server','smoother_server','planner_server','behavior_server','bt_navigator','waypoint_follower','velocity_smoother','collision_monitor']
END=time.time()+100
rclpy.init();n=rclpy.create_node('activate',namespace='robot4',parameter_overrides=[Parameter('use_sim_time',value=True)])
gt=[];got=[]
n.create_subscription(Odometry,'sim_ground_truth_pose',lambda m:gt.append(m.pose.pose) or gt.__delitem__(slice(None,-1)),Q)
n.create_subscription(PC,'amcl_pose',got.append,1)
pub=n.create_publisher(PC,'initialpose',1);C={}
def call(t,name,q,to):
    c=C.setdefault(name,n.create_client(t,name) if name not in C else None)
    if not c.wait_for_service(5): return None
    f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=to);return f.result()
def state(x):
    r=call(GetState,x+'/get_state',GetState.Request(),4);return r.current_state.label if r else None
def up(names):
    left=list(names)
    while left and time.time()<END:      # 응답을 놓칠 수 있으므로 모두 active가 될 때까지 반복한다
        for x in list(left):
            g=state(x)
            if g in('unconfigured','inactive'):
                q=ChangeState.Request();q.transition.id=1 if g=='unconfigured' else 3
                call(ChangeState,x+'/change_state',q,8);g=state(x)
            if g=='active': left.remove(x)
    if left: sys.exit(f'켜지지 않음: {left}')
up(LOC);t0=time.time()
while not got and time.time()<END:
    if gt:
        m=PC();m.header.frame_id='map';m.pose.pose=gt[-1];m.pose.pose.position.z=0.
        m.pose.covariance[0]=m.pose.covariance[7]=.05;m.pose.covariance[35]=.03;pub.publish(m)
    e=time.time()+1
    while time.time()<e: rclpy.spin_once(n,timeout_sec=.1)
    if not got and time.time()-t0>10:     # AMCL이 한 번만 오는 지도를 놓친 경우. map_server를 껐다 켜면 다시 보낸다
        print('지도 다시 보내기',flush=True);q=ChangeState.Request();q.transition.id=4
        call(ChangeState,'map_server/change_state',q,8);up(['map_server']);t0=time.time()
if not got: sys.exit('AMCL이 초기 위치를 받지 않음')
print('초기 위치',round(got[-1].pose.pose.position.x,2),round(got[-1].pose.pose.position.y,2),flush=True)
up(NAV);print('모두 active')
