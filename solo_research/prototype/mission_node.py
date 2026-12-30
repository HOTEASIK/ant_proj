"""임무 노드 (시험판). 적재·표식 확인·짐 내림은 몇 초 뒤 자동으로 넘어간다."""
import json, os, time, uuid, rclpy, world, db
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseWithCovarianceStamped
from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
from ant_interfaces.msg import MissionState
from ant_interfaces.srv import CallRobot, CancelMission, ConfirmReceipt, HoldDeparture, ResumeMission
from bump import BumpConfirm
TL=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
AUTO={'LOADING':4.,'APPROACH':2.,'UNLOADING':4.}; RECEIPT_LIMIT=float(os.environ.get('RECEIPT_S',180)); MOVE={'TO_LOAD','TO_WORKER','TO_RETURN','TO_DOCK'}
class Mission(Node):
    def __init__(s):
        super().__init__('mission_node'); s.c=db.connect(); s.m=None; s.phase=''; s.reason=''; s.since=0.; s.goal=None; s.pos=world.DOCK; s.locked=True; s.lock_at=None; s.stop_by=(0,None); s.frames=[]; s.bump=BumpConfirm(); s.docked=True
        s.ps=s.create_publisher(MissionState,'mission/state',TL); s.pg=s.create_publisher(String,'sim/goal',10); s.phb=s.create_publisher(Header,'safety/heartbeat',qos_profile_sensor_data)
        s.create_subscription(Bool,'safety/locked',s.on_lock,TL); s.create_subscription(String,'safety/stop_by',lambda m:setattr(s,'stop_by',(time.monotonic(),m.data)),10)
        s.create_subscription(PoseWithCovarianceStamped,'amcl_pose',lambda m:setattr(s,'pos',(m.pose.pose.position.x,m.pose.pose.position.y)),TL)
        s.create_subscription(String,'sim/arrived',s.on_arrived,10); s.create_subscription(HazardDetectionVector,'hazard_detection',s.on_hazard,QoSProfile(depth=50,reliability=ReliabilityPolicy.BEST_EFFORT))
        s.create_service(CallRobot,'mission/call',s.call); s.create_service(CancelMission,'mission/cancel',s.cancel); s.create_service(ConfirmReceipt,'mission/confirm_receipt',s.receipt); s.create_service(HoldDeparture,'mission/hold_departure',s.hold); s.create_service(ResumeMission,'mission/resume',s.resume)
        s.cu=s.create_client(Trigger,'safety/unlock')
        s.create_timer(.2,lambda:s.phb.publish(Header(stamp=s.get_clock().now().to_msg()))); s.create_timer(.05,s.tick); s.create_timer(1.,s.publish)
    # --- 기록과 상태
    def state(s): return 'STOPPED' if s.locked else 'DRIVING' if s.phase in MOVE else 'WAITING' if s.phase else 'IDLE'
    def event(s,reason,actor=None,mid=None):
        s.c.execute('INSERT INTO event(mission_id,robot_id,at,phase,to_state,actor,reason,x,y) VALUES(?,?,?,?,?,?,?,?,?)',(mid or (s.m and s.m['mission_id']),'sim1',time.time(),s.phase or None,s.state(),actor,reason,*s.pos)); s.reason=reason; s.publish()
    def eta(s):
        if s.bump.pending is not None: return s.bump.left(time.monotonic())
        if s.m is None or s.m['kind']!='DELIVERY' or s.phase not in ('TO_LOAD','LOADING','TO_WORKER'): return -1.
        z=world.ZONES[s.m['zone_id']][1]; L=world.length
        if s.phase=='TO_WORKER': return L(world.path(s.pos,z))/world.SPEED
        w=AUTO['LOADING']-(time.monotonic()-s.since) if s.phase=='LOADING' else AUTO['LOADING']+L(world.path(s.pos,world.LOAD))/world.SPEED
        return max(0,w)+L(world.path(world.LOAD,z))/world.SPEED
    def publish(s):
        m=MissionState(); m.header.stamp=s.get_clock().now().to_msg(); m.mission_id=s.m['mission_id'] if s.m else ''; m.phase=s.phase; m.state=s.state(); m.reason='UNLOAD_PENDING' if s.bump.pending is not None else s.reason
        m.has_cargo=bool(s.m and s.m.get('cargo')); m.eta_s=float(s.eta()); m.distance_remaining=float(world.length(world.path(s.pos,s.goal)) if s.goal else 0); s.ps.publish(m)
    # --- 진행
    def set(s,phase,to=None,reason=''): s.phase=phase; s.since=time.monotonic(); s.goal=to; s.bump.reset(); s.send(); s.event(reason or phase)
    def send(s):
        if s.goal and not s.locked: s.gid=uuid.uuid4().hex; s.pg.publish(String(data=json.dumps({'id':s.gid,'to':s.goal})))
    def up(s,**k): s.c.execute('UPDATE mission SET '+','.join(f'{a}=?' for a in k)+' WHERE mission_id=?',(*k.values(),s.m['mission_id']))
    def on_arrived(s,m):
        if m.data!=getattr(s,'gid',None) or s.locked: return
        if s.phase=='TO_LOAD': s.set('LOADING',reason='ARRIVED')
        elif s.phase=='TO_WORKER': s.set('APPROACH',reason='ARRIVED')
        elif s.phase=='TO_RETURN': s.set('UNLOADING',reason='ARRIVED')
        elif s.phase=='TO_DOCK':
            if s.m and s.m['kind']=='RETURN': s.up(finished_at=time.time(),result='SUCCESS')
            s.docked=True; s.goal=None; s.phase=''; s.event('ARRIVED'); s.m=None; s.publish()
    def on_hazard(s,m):   # 짧게 민 것도 놓치지 않게 값이 올 때마다 바로 판정
        s.frames=[h.header.frame_id for h in m.detections if h.type==HazardDetection.BUMP]; s.bumper()
    def bumper(s):
        e=s.bump.step(time.monotonic(),s.frames,s.phase=='HANDOVER' and not s.locked)
        if e=='PENDING': s.event('UNLOAD_PENDING')
        elif e=='CANCELED': s.since=time.monotonic(); s.event('UNLOAD_HELD')   # 아직 내리는 중이므로 3분을 다시 잰다
        elif e=='CONFIRMED': s.finish('RECEIVED_BUMPER',None)
    def tick(s):
        n=time.monotonic()
        if s.lock_at and n-s.lock_at>.3:
            who=s.stop_by[1] if n-s.stop_by[0]<2 else None; s.event('STOP_CMD' if who else 'COMM_LOST',who); s.lock_at=None
        if s.locked: s.bump.reset(); return
        if s.phase in AUTO and n-s.since>=AUTO[s.phase]:
            if s.phase=='LOADING':
                s.m['cargo']=True; s.c.execute('UPDATE mission_item SET loaded_qty=requested_qty WHERE mission_id=?',(s.m['mission_id'],)); z=world.ZONES[s.m['zone_id']][1]
                s.up(has_cargo=1,loaded_departed_at=time.time(),planned_length=world.length(world.path(world.LOAD,z))); s.set('TO_WORKER',z,'LOADED')
            elif s.phase=='APPROACH': s.up(arrived_at=time.time()); s.set('HANDOVER',reason='ARRIVED')
            elif s.phase=='UNLOADING': s.m['cargo']=False; s.up(has_cargo=0); s.set('TO_DOCK',world.DOCK,'UNLOADED')
        s.bumper()
        if s.phase=='HANDOVER' and s.bump.pending is None and n-s.since>RECEIPT_LIMIT: s.event('NO_RECEIPT'); s.giveback('FAILED')
        if s.phase in ('','TO_DOCK') and not(s.m and s.m['kind']=='RETURN' and s.phase=='TO_DOCK'): s.next()
    def next(s):
        r=s.c.execute("SELECT mission_id,worker_id,zone_id,kind FROM mission WHERE result IS NULL AND started_at IS NULL AND kind='DELIVERY' ORDER BY requested_at LIMIT 1").fetchone()
        if r: s.m=dict(r); s.docked=False; s.up(started_at=time.time()); s.set('TO_LOAD',world.LOAD,'DEPARTED')
    def finish(s,reason,who): s.m['cargo']=False; s.up(has_cargo=0,finished_at=time.time(),result='SUCCESS'); s.event(reason,who); s.m=None; s.set('TO_DOCK',world.DOCK,'DEPARTED')
    def giveback(s,result,who=None,stage=None):
        old=s.m; s.up(finished_at=time.time(),result=result,canceled_by=who,cancel_stage=stage,has_cargo=0)
        if not old.get('cargo'): s.m=None; return s.set('TO_DOCK',world.DOCK,'DEPARTED')
        i=str(uuid.uuid4()); x,y=world.LOAD
        s.c.execute("INSERT INTO mission(mission_id,robot_id,kind,parent_mission_id,config_id,map_id,goal_x,goal_y,goal_yaw,has_cargo,requested_at,started_at) VALUES(?,'sim1','RETURN',?,1,'mdf_arena',?,?,0,1,?,?)",(i,old['mission_id'],x,y,time.time(),time.time()))
        s.m={'mission_id':i,'kind':'RETURN','cargo':True}; s.set('TO_RETURN',world.LOAD,'DEPARTED')
    def on_lock(s,m):
        was,s.locked=s.locked,m.data
        if m.data and not was: s.lock_at=time.monotonic()
        s.publish()
    # --- 서비스
    def call(s,q,r):
        r.eta_s=-1.; o=s.c.execute('SELECT mission_id FROM mission WHERE request_id=?',(q.request_id,)).fetchone()
        if o: r.accepted=True; r.mission_id=o[0]; return r
        W={x['item_id']:x['weight_kg'] for x in s.c.execute('SELECT * FROM item')}; kg=db.BOX_KG
        if q.zone_id not in world.ZONES or not s.c.execute('SELECT 1 FROM worker WHERE worker_id=?',(q.worker_id,)).fetchone(): r.reason='NOT_FOUND'; return r
        if s.c.execute("SELECT 1 FROM mission WHERE worker_id=? AND result IS NULL",(q.worker_id,)).fetchone(): r.reason='WRONG_PHASE'; return r
        ids=[i.item_id for i in q.items]
        if not ids or len(set(ids))!=len(ids) or any(i.item_id not in W or i.quantity<1 for i in q.items): r.reason='WRONG_ITEM'; return r
        kg+=sum(W[i.item_id]*i.quantity for i in q.items)
        if kg>5+1e-9: r.reason='OVERWEIGHT'; return r
        r.mission_id=str(uuid.uuid4()); x,y=world.ZONES[q.zone_id][1]; s.c.execute('BEGIN')
        s.c.execute("INSERT INTO mission(mission_id,request_id,worker_id,robot_id,kind,config_id,map_id,zone_id,goal_source,goal_x,goal_y,goal_yaw,payload_kg,requested_at) VALUES(?,?,?,'sim1','DELIVERY',1,'mdf_arena',?,'ZONE_STOP',?,?,0,?,?)",(r.mission_id,q.request_id,q.worker_id,q.zone_id,x,y,min(kg,5),time.time()))
        for i in q.items: s.c.execute('INSERT INTO mission_item VALUES(?,?,?,NULL,?)',(r.mission_id,i.item_id,i.quantity,W[i.item_id]))
        s.c.execute('COMMIT'); old=s.reason; s.event('ACCEPTED',q.worker_id,r.mission_id); s.reason=old; r.accepted=True
        r.eta_s=(world.length(world.path(s.pos,world.LOAD))+world.length(world.path(world.LOAD,(x,y))))/world.SPEED+AUTO['LOADING'] if s.m is None else -1.; return r
    def own(s,q,op=False):
        m=s.c.execute('SELECT * FROM mission WHERE mission_id=?',(q.mission_id,)).fetchone()
        if not m: return None,'NOT_FOUND'
        if m['worker_id']!=q.requester_id and not(op and q.requester_id.startswith('OP:')): return None,'NOT_OWNER'
        return (None,'ALREADY_FINISHED') if m['result'] else (m,'')
    def cancel(s,q,r):
        m,r.reason=s.own(q,True)
        if not m: return r
        r.accepted=True; cur=s.m and s.m['mission_id']==m['mission_id']; r.stage='BEFORE_LOAD' if not cur or not s.m.get('cargo') else 'ARRIVED' if s.phase=='HANDOVER' else 'LOADED'
        s.event('CANCELED',q.requester_id,m['mission_id'])
        if cur: s.giveback('CANCELED',q.requester_id,r.stage)
        else: s.c.execute("UPDATE mission SET result='CANCELED',canceled_by=?,cancel_stage='BEFORE_LOAD',finished_at=? WHERE mission_id=?",(q.requester_id,time.time(),m['mission_id'])); s.publish()
        return r
    def ready(s,q):
        m,why=s.own(q)
        if m and not(s.m and s.m['mission_id']==m['mission_id'] and s.phase=='HANDOVER'): return 'WRONG_PHASE'
        return why
    def receipt(s,q,r):
        r.reason=s.ready(q)
        if not r.reason: r.accepted=True; s.finish('RECEIVED',q.requester_id)
        return r
    def hold(s,q,r):
        r.reason=s.ready(q)
        if not r.reason:
            r.accepted=True
            s.since=time.monotonic(); s.bump.reset(); s.event('UNLOAD_HELD',q.requester_id)   # 누를 때마다 3분을 다시 잰다
        return r
    def resume(s,q,r):
        if not q.approved_by.startswith('OP:'): r.reason='NOT_ALLOWED'; return r
        if not s.cu.service_is_ready(): r.reason='COMM_LOST'; return r
        def done(f):
            if f.result().success: s.locked=False; s.since=time.monotonic(); s.event('RESUMED',q.approved_by); s.send()
        s.cu.call_async(Trigger.Request()).add_done_callback(done); r.accepted=True; return r
rclpy.init(); n=Mission()
try: rclpy.spin(n)
except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException): pass
