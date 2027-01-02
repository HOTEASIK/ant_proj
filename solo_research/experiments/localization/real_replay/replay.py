"""기록 하나를 1배속으로 재생하며 AMCL을 돌리고 map→odom을 저장한다.
  replay.py <기록.pkl> <update_min_d> <update_min_a> <반복 번호> <초기 위치: ok|jit|off> <결과.npz>"""
import sys,os,time,subprocess,pickle,tempfile,threading,numpy as np,yaml,rclpy
from rclpy.serialization import deserialize_message as de
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import ChangeState
from builtin_interfaces.msg import Time
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from ref import mul,odo,yaw
# 기록(pkl)은 ref.py가 만든 것이다
pk,ud,ua,rep,init,out=sys.argv[1:]; B=pickle.load(open(pk,'rb')); raw,O,ref=B['raw'],B['O'],B['ref']
SRC=os.path.expanduser('~/turtlebot4_ws/src/turtlebot4/turtlebot4_navigation/config/localization.yaml')
# 실물과 같은 설정에서 보정 간격 두 개만 바꾼다
p=yaml.safe_load(open(SRC))['amcl']['ros__parameters']; p.update(update_min_d=float(ud),update_min_a=float(ua),use_sim_time=True)
f=tempfile.NamedTemporaryFile('w',suffix='.yaml',delete=False); yaml.safe_dump({'/**':{'ros__parameters':p}},f); f.close()
# 기록 속 센서를 이 노드가 대신 보낸다
rclpy.init(); n=rclpy.create_node('replay',namespace='robot4'); TL=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
pc=n.create_publisher(Clock,'/clock',10); ps=n.create_publisher(LaserScan,'scan',qos_profile_sensor_data); pt=n.create_publisher(TFMessage,'tf',100)
pst=n.create_publisher(TFMessage,'tf_static',TL); pm=n.create_publisher(OccupancyGrid,'map',TL); pi=n.create_publisher(PoseWithCovarianceStamped,'initialpose',10)
now=[raw[0][0]*1e-9]; MO=[]; AP=[]
# AMCL이 낸 map→odom을 모은다. 이것을 기준 위치와 견준다
def ontf(m):
    for x in m.transforms:
        if x.child_frame_id=='odom': MO.append((now[0],x.transform.translation.x,x.transform.translation.y,yaw(x.transform.rotation)))
n.create_subscription(TFMessage,'tf',ontf,100); n.create_subscription(PoseWithCovarianceStamped,'amcl_pose',lambda m:AP.append(now[0]),10)
proc=subprocess.Popen(['/opt/ros/jazzy/lib/nav2_amcl/amcl','--ros-args','-r','__ns:=/robot4','-r','__node:=amcl','-r','/tf:=tf','-r','/tf_static:=tf_static','--params-file',f.name],stdout=open(out+'.log','w'),stderr=subprocess.STDOUT)
try:
    T=lambda s:Time(sec=int(s),nanosec=int((s%1)*1e9)); t0=now[0]; pc.publish(Clock(clock=T(t0)))
    c=n.create_client(ChangeState,'amcl/change_state')
    # AMCL을 준비(1)시키고 켠다(3)
    for tid in(1,3):
        assert c.wait_for_service(20); q=ChangeState.Request(); q.transition.id=tid; fu=c.call_async(q); rclpy.spin_until_future_complete(n,fu,timeout_sec=20); assert fu.result() and fu.result().success,tid
    threading.Thread(target=rclpy.spin,args=(n,),daemon=True).start()
    # 지도와 고정 좌표를 먼저 보낸다
    pm.publish(B['map']); ST=[k for s,ty,k in raw if ty=='tf_static']; pst.publish(TFMessage(transforms=[x for k in ST for x in k])); time.sleep(2)
    # 이 노드의 센서만 받고 있는지 확인한다. 실제 로봇의 scan이 섞이면 안 된다
    assert ps.get_subscription_count() and pi.get_subscription_count() and len(n.get_publishers_info_by_topic('/robot4/scan'))==1,'연결'
    rng=np.random.default_rng(1000+int(rep)); P=ref[0,1:4].copy()
    # off: 처음 위치를 0.3 m, 15도 틀리게 준다
    if init=='off': h=rng.uniform(0,2*np.pi); P+=np.array([.3*np.cos(h),.3*np.sin(h),np.radians(15)*rng.choice([-1,1])])
    if init=='jit': P+=rng.normal(0,[.03,.03,np.radians(3)])      # AMCL의 난수가 매번 같아서, 반복이 서로 달라지게 처음 위치를 흔든다
    W=time.monotonic(); sent=False; cpu=lambda:sum(map(int,open(f'/proc/{proc.pid}/stat').read().rsplit(')',1)[1].split()[11:13]))/os.sysconf('SC_CLK_TCK'); c0=cpu(); ck=0; late=0
    # 기록을 1배속으로 보낸다. 늦어진 최대 시간(late)도 남겨, 크면 그 결과를 버릴 수 있게 한다
    for s,ty,d in raw:
        s*=1e-9
        if ty=='tf_static': continue
        dt=(s-t0)-(time.monotonic()-W)
        if dt>0: time.sleep(dt)
        late=max(late,-dt); now[0]=s
        if s-ck>.01: pc.publish(Clock(clock=T(s))); ck=s
        if ty=='tf': pt.publish(TFMessage(transforms=d))
        else: ps.publish(de(d,LaserScan))
        # 1초 뒤에 처음 위치를 한 번 준다
        if not sent and s-t0>1.:
            m=PoseWithCovarianceStamped(); m.header.frame_id='map'; m.pose.pose.position.x,m.pose.pose.position.y=float(P[0]),float(P[1]); m.pose.pose.orientation.z,m.pose.pose.orientation.w=float(np.sin(P[2]/2)),float(np.cos(P[2]/2))
            m.pose.covariance[0]=m.pose.covariance[7]=.25; m.pose.covariance[35]=.0685; pi.publish(m); sent=True   # RViz 2D Pose Estimate와 같은 폭
    # AMCL이 쓴 CPU 비율
    cp=(cpu()-c0)/(time.monotonic()-W)*100; time.sleep(.5); assert proc.poll() is None,'amcl 꺼짐'
    np.savez(out,mo=np.array(MO),ap=np.array(AP),cpu=cp,late=late); print(out,len(MO),len(AP),'cpu %.2f late %.3f'%(cp,late),flush=True)
finally: proc.terminate(); proc.wait(10); os.unlink(f.name)
os._exit(0)
