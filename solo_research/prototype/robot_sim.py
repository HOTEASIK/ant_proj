"""가짜 로봇 + 정지 잠금 노드. 실제 로봇에서는 Create 3, Nav2, 라즈베리 파이의 잠금 노드가 맡는다."""
import json, math, time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import BatteryState
from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
import world
TL = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
class Robot(Node):
    def __init__(s):
        super().__init__('robot_sim'); s.pos=list(world.DOCK); s.route=[]; s.goal=None; s.batt=.86; s.locked=True; s.hb=None; s.press=[]; s.t=time.monotonic()
        s.pl=s.create_publisher(Bool,'safety/locked',TL); s.pp=s.create_publisher(PoseWithCovarianceStamped,'amcl_pose',TL); s.pb=s.create_publisher(BatteryState,'battery_state',qos_profile_sensor_data)
        s.ph=s.create_publisher(HazardDetectionVector,'hazard_detection',qos_profile_sensor_data); s.pa=s.create_publisher(String,'sim/arrived',10)
        s.create_subscription(Header,'safety/heartbeat',lambda m:setattr(s,'hb',time.monotonic()),qos_profile_sensor_data)
        s.create_subscription(String,'sim/goal',s.on_goal,10); s.create_subscription(String,'sim/bump',s.on_bump,10)
        s.create_service(Trigger,'safety/stop',s.stop); s.create_service(Trigger,'safety/unlock',s.unlock)
        s.pl.publish(Bool(data=True)); s.create_timer(.05,s.step); s.create_timer(1.,s.battery)
    def lock(s):
        s.route=[]; s.goal=None
        if not s.locked: s.locked=True; s.pl.publish(Bool(data=True))
    def stop(s,q,r): s.lock(); r.success=True; return r
    def unlock(s,q,r):
        ok=s.hb is not None and time.monotonic()-s.hb<1.5
        if ok and s.locked: s.locked=False; s.pl.publish(Bool(data=False))
        r.success=ok; r.message='' if ok else 'COMM_LOST'; return r
    def on_goal(s,m):
        g=json.loads(m.data)
        if s.locked: return
        s.goal=g['id']; s.route=world.path(tuple(s.pos),tuple(g['to']))[1:]
    def on_bump(s,m):   # {"frame": "...", "s": 눌린 시간}
        b=json.loads(m.data); s.press.append((b.get('frame','bump_front_center'),time.monotonic()+b.get('s',.2)))
    def step(s):
        n=time.monotonic(); d=(n-s.t)*world.SPEED; s.t=n
        if s.hb and n-s.hb>1.5: s.lock()
        if s.goal and not s.locked:
            while s.route and d>0:
                r=math.dist(s.pos,s.route[0])
                if r<=d: s.pos=list(s.route.pop(0)); d-=r
                else: x,y=s.route[0]; s.pos[0]+=(x-s.pos[0])*d/r; s.pos[1]+=(y-s.pos[1])*d/r; d=0; s.batt=max(.05,s.batt-1e-5)
            if not s.route: s.pa.publish(String(data=s.goal)); s.goal=None
        p=PoseWithCovarianceStamped(); p.header.frame_id='map'; p.header.stamp=s.get_clock().now().to_msg(); p.pose.pose.position.x,p.pose.pose.position.y=s.pos; s.pp.publish(p)
        s.press=[b for b in s.press if b[1]>n]; v=HazardDetectionVector(); v.header=p.header
        for f,_ in s.press: h=HazardDetection(); h.header.frame_id=f; h.type=HazardDetection.BUMP; v.detections.append(h)
        s.ph.publish(v)
    def battery(s): s.pb.publish(BatteryState(percentage=float(s.batt)))
rclpy.init(); n=Robot()
try: rclpy.spin(n)
except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException): pass
