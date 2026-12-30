"""시험: 범퍼 규칙(ROS 없음) + 화면 API 전체 흐름. ./test.sh 로 실행"""
import json, os, subprocess, sys, time, urllib.request, urllib.error, uuid, asyncio
from bump import BumpConfirm
B=f"http://127.0.0.1:{os.environ['PORT']}"; bad=0
def ok(n,c,x=''):
    global bad; bad+=not c; print('통과' if c else '실패',n,x)
def sim(pushes,frame='bump_front_center',T=12,armed=lambda t:True,hz=20):
    b=BumpConfirm(); ev=[]
    for i in range(int(T*hz)):
        t=i/hz; e=b.step(t,[frame] if any(a<=t<a+d for a,d in pushes) else [],armed(t)); e and ev.append((e,round(t,1)))
    return [e for e,_ in ev]
C,P,X='CONFIRMED','PENDING','CANCELED'
ok('두 번 밀기 → 확정',sim([(3,.2),(3.8,.2)])==[P,C]); ok('한 번만 → 무시',sim([(3,.2)])==[]); ok('4초 간격 두 번 → 무시',sim([(3,.2),(7,.2)])==[])
ok('3초 동안 기댐 → 무시',sim([(3,3.)])==[]); ok('옆 범퍼 → 무시',sim([(3,.2),(3.8,.2)],'bump_left')==[]); ok('도착 직후 2초 안 → 무시',sim([(.5,.2),(1.2,.2)])==[])
ok('확인 뒤 다시 밀기 → 취소',sim([(3,.2),(3.8,.2),(6,.2)])==[P,X]); ok('빠르게 세 번 → 확정',sim([(3,.2),(3.5,.2),(4,.2)])==[P,C]); ok('대기 단계 아님 → 무시',sim([(3,.2),(3.8,.2)],armed=lambda t:False)==[]); ok('출발 대기 중 정지 → 취소',sim([(3,.2),(3.8,.2)],armed=lambda t:t<5)==[P])
ok('0.03초씩 두 번 (62 Hz 콜백) → 확정',sim([(3.01,.03),(3.81,.03)],hz=62)==[P,C])
def api(m,u,t='',b=None):
    r=urllib.request.Request(B+u,method=m,data=json.dumps(b).encode() if b is not None else None,headers={'Content-Type':'application/json','Authorization':'Bearer '+t})
    try:
        with urllib.request.urlopen(r,timeout=8) as f: return f.status,json.load(f)
    except urllib.error.HTTPError as e: return e.code,json.load(e)
def login(a): return api('POST','/api/login',b={'account_id':a,'password':'test1234'})[1]['token']
async def snap(t):
    import websockets
    async with websockets.connect(B.replace('http','ws')+'/ws/state') as w: await w.send(t); return json.loads(await w.recv())
S=lambda t:asyncio.run(snap(t))
def until(f,T=40):
    e=time.time()+T
    while time.time()<e:
        if f(): return True
        time.sleep(.2)
    return False
import rclpy; from std_msgs.msg import String
rclpy.init(); node=rclpy.create_node('t'); pub=node.create_publisher(String,'sim/bump',10)
def push(n=2,s=.2):
    for _ in range(n): pub.publish(String(data=json.dumps({'s':s}))); time.sleep(.6)
order=lambda z='A-1',q=2,r=None:{'request_id':r or str(uuid.uuid4()),'zone_id':z,'items':[{'item_id':'BOLT-M12','quantity':q},{'item_id':'DRILL-BIT','quantity':1}]}
w1,w2,op=login('101'),login('102'),login('900')
ok('틀린 비밀번호 401',api('POST','/api/login',b={'account_id':'101','password':'x'})[0]==401); ok('로그인 없이 호출 401',api('POST','/api/missions','',order())[0]==401)
ok('동의 전 호출 거절',api('POST','/api/missions',w2,order())==(403,{'detail':'CONSENT'})); api('POST','/api/consent',w2)
ok('5 kg 초과 거절',api('POST','/api/missions',w1,order(q=50))==(409,{'detail':'OVERWEIGHT'})); ok('작업자의 재개 거절',api('POST','/api/robots/sim1/resume',w1)[0]==403)
until(lambda:S(op)['online']); ok('켜지면 잠긴 상태',S(op)['locked'] is True)
q=order(); a=api('POST','/api/missions',w1,q); b=api('POST','/api/missions',w1,q); m=a[1]['mission_id']; ok('같은 호출 두 번 → 임무 1개',b[1]['mission_id']==m)
p=S(op)['pose']; time.sleep(1); ok('승인 전에는 움직이지 않음',S(op)['pose']==p); ok('재개 승인',api('POST','/api/robots/sim1/resume',op)[0]==200)
ok('다른 작업자의 취소 거절',api('POST',f'/api/missions/{m}/cancel',w2)==(403,{'detail':'NOT_OWNER'})); ok('도착 전 수령 확인 거절',api('POST',f'/api/missions/{m}/receipt',w1)[0]==409)
until(lambda:S(op)['pose']!=p); t=time.time(); ok('작업자 정지',api('POST','/api/robots/sim1/stop',w1)[0]==200,f'응답 {1000*(time.time()-t):.0f} ms'); time.sleep(.3); p=S(op)['pose']; time.sleep(1); ok('정지 뒤 멈춤',S(op)['pose']==p and S(op)['locked'])
ok('정지한 사람 기록',any(e['reason']=='STOP_CMD' and e['actor']=='W101' for e in api('GET','/api/events',op)[1])); api('POST','/api/robots/sim1/resume',op)
push(); ok('주행 중 범퍼 두 번 → 전달 처리 안 됨',S(w1)['mission']['result'] is None)
m2=api('POST','/api/missions',w2,order('B-1'))[1]['mission_id']; ok('두 번째 호출은 대기',S(w2)['mission']['phase']=='QUEUED')
ok('작업자 앞 도착',until(lambda:S(w1)['mission']['phase']=='HANDOVER')); arrived=time.time(); LIMIT=float(os.environ['RECEIPT_S']); time.sleep(2.2)
push(1); time.sleep(3); ok('범퍼 한 번 → 그대로 대기',S(w1)['mission']['reason']!='UNLOAD_PENDING')
push(); ok('두 번 → 5초 대기 시작',S(w1)['mission']['reason']=='UNLOAD_PENDING'); ok('화면에서 보류',api('POST',f'/api/missions/{m}/hold',w1)[0]==200 and S(w1)['mission']['reason']=='UNLOAD_HELD')
time.sleep(6); ok('보류하면 수령 제한 시간을 다시 잼',time.time()-arrived>LIMIT and S(w1)['mission']['phase']=='HANDOVER',f'도착 {time.time()-arrived:.0f}초, 제한 {LIMIT:.0f}초')
push(); ok('다시 두 번 → 전달 완료',until(lambda:S(w1)['mission']['result']=='SUCCESS',8)); ok('끝난 임무 취소 거절',api('POST',f'/api/missions/{m}/cancel',w1)==(409,{'detail':'ALREADY_FINISHED'}))
ok('다음 호출로 이동',until(lambda:S(w2)['mission']['phase']=='TO_WORKER')); r=api('POST',f'/api/missions/{m2}/cancel',op); ok('적재 후 관제 취소 → 반납',r[1].get('stage')=='LOADED' and until(lambda:(S(op)['state'] or {}).get('phase')=='TO_RETURN',3)); ok('반납 완료',until(lambda:any(e['reason']=='UNLOADED' for e in api('GET','/api/events',op)[1])))
# 임무 노드가 죽으면: 잠금 노드가 멈추고, 화면은 실패를 성공이라 하지 않는다
until(lambda:S(op)['state']['phase']==''); m3=api('POST','/api/missions',w1,order('A-2'))[1]['mission_id']; time.sleep(1.5); subprocess.run(['pkill','-9','-P',os.environ['RUN_PID'],'-f','mission_node.py']); time.sleep(3.5); v=S(op); time.sleep(.6)
ok('임무 노드가 죽으면 로봇 정지',v['locked'] and S(op)['pose']==v['pose']); ok('화면에 연결 끊김',v['online'] is False); c=api('POST',f'/api/missions/{m3}/cancel',w1); ok('그때 취소는 성공이라 하지 않음',c[0] in(503,504),c); ok('그때도 정지 요청은 됨',api('POST','/api/robots/sim1/stop',w1)[0]==200)
print('실패',bad); sys.exit(bool(bad))
