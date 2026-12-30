"""웹 서버: API(FastAPI) + 브릿지(rclpy). 화면은 ROS를 직접 부르지 않는다."""
import asyncio, os, secrets, threading, time, uuid, rclpy, db, world
from fastapi import FastAPI, HTTPException, Header, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import BatteryState
from ant_interfaces.msg import ItemQuantity, MissionState
from ant_interfaces.srv import CallRobot, CancelMission, ConfirmReceipt, HoldDeparture, ResumeMission
TIMEOUT=3.; TL=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
HERE=os.path.dirname(os.path.abspath(__file__)); con=db.connect(); tokens={}
CODE={'NOT_OWNER':403,'NOT_ALLOWED':403,'NOT_FOUND':404}
class Bridge:
    def __init__(b):
        rclpy.init(); b.n=rclpy.create_node('web_bridge'); b.v={'locked':None,'pose':None,'battery':None,'state':None}; b.seen=0.
        def on(k,f):
            def cb(m): b.v[k]=f(m); b.seen=time.monotonic() if k in('state','pose') else b.seen
            return cb
        b.n.create_subscription(Bool,'safety/locked',on('locked',lambda m:m.data),TL); b.n.create_subscription(BatteryState,'battery_state',on('battery',lambda m:m.percentage),qos_profile_sensor_data)
        b.n.create_subscription(PoseWithCovarianceStamped,'amcl_pose',on('pose',lambda m:[round(m.pose.pose.position.x,2),round(m.pose.pose.position.y,2)]),TL)
        b.n.create_subscription(MissionState,'mission/state',on('state',lambda m:{k:getattr(m,k) for k in('mission_id','phase','state','reason','has_cargo','eta_s')}|{'at':time.monotonic()}),TL)
        b.stop_by=b.n.create_publisher(String,'safety/stop_by',10)
        b.cl={k:b.n.create_client(t,k) for k,t in {'mission/call':CallRobot,'mission/cancel':CancelMission,'mission/confirm_receipt':ConfirmReceipt,'mission/hold_departure':HoldDeparture,'mission/resume':ResumeMission,'safety/stop':Trigger}.items()}
        ex=SingleThreadedExecutor(); ex.add_node(b.n); threading.Thread(target=ex.spin,daemon=True).start()
    async def call(b,name,req):
        c=b.cl[name]
        if not c.service_is_ready(): raise HTTPException(503,'ROS_DOWN')
        loop=asyncio.get_running_loop(); f=loop.create_future()
        def done(r): loop.call_soon_threadsafe(lambda: f.done() or f.set_result(r.result()))
        c.call_async(req).add_done_callback(done)
        try: r=await asyncio.wait_for(f,TIMEOUT)
        except asyncio.TimeoutError: raise HTTPException(504,'NO_ANSWER')
        if hasattr(r,'accepted') and not r.accepted: raise HTTPException(CODE.get(r.reason,409),r.reason)
        return r
ros=Bridge(); app=FastAPI(title='ANT AMR 시험판')
def user(auth,*roles):
    u=tokens.get((auth or '').removeprefix('Bearer '))
    if not u or u['until']<time.time(): raise HTTPException(401,'LOGIN')
    if roles and u['role'] not in roles: raise HTTPException(403,'NOT_ALLOWED')
    return u
def who(u): return u['worker_id'] or 'OP:'+u['account_id']
class Login(BaseModel): account_id:str=Field(max_length=40); password:str=Field(max_length=100)
class Item(BaseModel): item_id:str=Field(max_length=40); quantity:int=Field(ge=1,le=255)
class Call(BaseModel): request_id:uuid.UUID; items:list[Item]=Field(min_length=1,max_length=20); zone_id:str=Field(max_length=20)
DUMMY=db.hash_pw('x')
@app.post('/api/login')
def login(q:Login):
    a=con.execute('SELECT * FROM account WHERE account_id=?',(q.account_id,)).fetchone(); ok=db.check_pw(q.password,a['password_hash'] if a else DUMMY)
    if not a or not ok: raise HTTPException(401,'BAD_LOGIN')
    t=secrets.token_urlsafe(32); tokens[t]={'account_id':a['account_id'],'worker_id':a['worker_id'],'role':a['role'],'until':time.time()+12*3600}
    return {'token':t,'role':a['role'],'consent':a['consent_at'] is not None}
@app.post('/api/consent')
def consent(authorization:str|None=Header(None)):
    u=user(authorization,'WORKER'); con.execute('UPDATE account SET consent_at=? WHERE account_id=?',(time.time(),u['account_id'])); return {'ok':True}
@app.get('/api/catalog')
def catalog(authorization:str|None=Header(None)):
    user(authorization); return {'items':[dict(r) for r in con.execute('SELECT item_id,name,weight_kg FROM item ORDER BY name')],'zones':[{'zone_id':z,'name':n,'at':p} for z,(n,p) in world.ZONES.items()],'box_kg':db.BOX_KG,'limit_kg':5,'speedup':world.SPEEDUP,'dock':world.DOCK,'load':world.LOAD}
@app.post('/api/missions')
async def call(q:Call,authorization:str|None=Header(None)):
    u=user(authorization,'WORKER')
    if con.execute('SELECT consent_at FROM account WHERE account_id=?',(u['account_id'],)).fetchone()[0] is None: raise HTTPException(403,'CONSENT')
    r=await ros.call('mission/call',CallRobot.Request(request_id=str(q.request_id),worker_id=u['worker_id'],zone_id=q.zone_id,items=[ItemQuantity(item_id=i.item_id,quantity=i.quantity) for i in q.items]))
    return {'mission_id':r.mission_id,'eta_s':r.eta_s}
@app.post('/api/missions/{mid}/cancel')
async def cancel(mid:str,authorization:str|None=Header(None)):
    u=user(authorization,'WORKER','OPERATOR'); r=await ros.call('mission/cancel',CancelMission.Request(mission_id=mid,requester_id=who(u))); return {'stage':r.stage}
@app.post('/api/missions/{mid}/receipt')
async def receipt(mid:str,authorization:str|None=Header(None)):
    u=user(authorization,'WORKER'); await ros.call('mission/confirm_receipt',ConfirmReceipt.Request(mission_id=mid,requester_id=who(u))); return {'ok':True}
@app.post('/api/missions/{mid}/hold')
async def hold(mid:str,authorization:str|None=Header(None)):
    u=user(authorization,'WORKER'); await ros.call('mission/hold_departure',HoldDeparture.Request(mission_id=mid,requester_id=who(u))); return {'ok':True}
@app.post('/api/robots/{rid}/stop')
async def stop(rid:str,authorization:str|None=Header(None)):
    u=user(authorization); robot(rid); ros.stop_by.publish(String(data=who(u))); await ros.call('safety/stop',Trigger.Request()); return {'ok':True}
@app.post('/api/robots/{rid}/resume')
async def resume(rid:str,authorization:str|None=Header(None)):
    u=user(authorization,'OPERATOR'); robot(rid); await ros.call('mission/resume',ResumeMission.Request(approved_by=who(u))); return {'ok':True}
def robot(rid):
    if rid!='sim1': raise HTTPException(404,'NOT_FOUND')
Q='''SELECT m.mission_id,m.worker_id,m.zone_id,m.kind,m.payload_kg,m.requested_at,m.started_at,m.finished_at,m.result,(SELECT group_concat(i.name||' '||x.requested_qty||'개',', ') FROM mission_item x JOIN item i USING(item_id) WHERE x.mission_id=m.mission_id) items FROM mission m '''
@app.get('/api/missions')
def missions(authorization:str|None=Header(None)):
    user(authorization,'OPERATOR'); return [dict(r) for r in con.execute(Q+'ORDER BY m.requested_at DESC LIMIT 30')]
@app.get('/api/events')
def events(authorization:str|None=Header(None)):
    user(authorization,'OPERATOR'); return [dict(r) for r in con.execute('SELECT event_id,at,phase,to_state,actor,reason FROM event ORDER BY event_id DESC LIMIT 40')]
def snapshot(u):
    s=ros.v['state']; age=time.monotonic()-ros.seen if ros.seen else None; m_age=time.monotonic()-s['at'] if s else None
    st={k:v for k,v in s.items() if k!='at'} if s else None; online=age is not None and age<3 and m_age is not None and m_age<3
    base={'online':online,'locked':ros.v['locked']}
    if u['role']=='WORKER':
        r=con.execute(Q+"WHERE m.worker_id=? ORDER BY m.requested_at DESC LIMIT 1",(u['worker_id'],)).fetchone(); m=dict(r) if r else None
        if m: cur=st and st['mission_id']==m['mission_id']; m|={'phase':st['phase'] if cur else 'QUEUED','reason':st['reason'] if cur else '','eta_s':st['eta_s'] if cur else -1}
        return base|{'mission':m}
    return base|{'state':st,'pose':ros.v['pose'],'battery':ros.v['battery'],'queue':con.execute("SELECT count(*) FROM mission WHERE result IS NULL AND started_at IS NULL").fetchone()[0]}
@app.websocket('/ws/state')
async def ws(w:WebSocket):
    await w.accept()
    try:
        t=await asyncio.wait_for(w.receive_text(),5); u=user(t)      # 첫 메시지로 토큰을 받는다 (주소에 남지 않게)
        last=None; at=0
        while tokens.get(t,{}).get('until',0)>time.time():
            v=snapshot(u)
            if v!=last or time.monotonic()-at>1: await w.send_json(v); last=v; at=time.monotonic()
            await asyncio.sleep(.2)
    except (HTTPException,asyncio.TimeoutError): await w.close(4401)
    except (WebSocketDisconnect,RuntimeError): pass
@app.get('/')
def index(): return FileResponse(os.path.join(HERE,'static','worker.html'))
@app.get('/control')
def control(): return FileResponse(os.path.join(HERE,'static','control.html'))
app.mount('/static',StaticFiles(directory=os.path.join(HERE,'static')))
