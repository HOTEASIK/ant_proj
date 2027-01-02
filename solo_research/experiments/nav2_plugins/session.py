"""주행 실험의 한 세션. run_all.py가 sim.sh를 켠 뒤 부른다. 사용: session.py <tune|screen|main> <블록> <결과 CSV> <방식,방식,...>
한 블록 안에서 상황과 방식의 순서를 섞는다. 같은 블록·상황에서는 모든 방식이 같은 조건(arena.condition)을 받는다.
이미 CSV에 있는 것은 건너뛴다. 매번 로봇을 출발 자세로 옮기므로 앞 주행의 실패가 이어지지 않는다. 시간은 시뮬레이션 시간."""
# ★ 이 파일의 글을 gap_session.py, map_session.py, ../mppi_tuning/의 *_session.py가 읽어 일부를 바꿔 실행한다.
# 줄을 고치면 그 파일들의 바꿀 곳도 확인한다
import csv, hashlib, math, os, sys, time
import numpy as np, rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data as Q
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from gz.transport13 import Node as GzNode
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
import analyze, arena, gz_request
STAGE, BLOCK, OUT, CTRL = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4].split(',')
# 주행 제한 시간 (초), 도착으로 보는 거리 (m)
H = os.path.dirname(os.path.abspath(__file__)); LIMIT, TOL = 90., .40
# 설정 파일들의 지문. 결과마다 적어, 설정이 바뀐 결과와 섞이지 않게 한다
CFG = hashlib.sha256(b''.join(open(f'{H}/params/{f}', 'rb').read() for f in ('nav2.yaml', 'amcl.yaml', 'scene.yaml', 'no_backup.xml'))).hexdigest()[:10]
GZ = gz_request.Requester()                              # 반드시 rclpy.init과 GzNode보다 먼저
rclpy.init(args=['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
n = rclpy.create_node('trial', namespace='robot4', parameter_overrides=[Parameter('use_sim_time', value=True)])
buf = Buffer(); tl = TransformListener(buf, n); gz = GzNode(); WALLS = arena.walls()
# S: 콜백과 공유하는 상태. gt 실제 자세, rows (시각, 자세, 겉면 거리), hit 부딪힘, bump 멈춘 로봇에 사람이 부딪힘
S = dict(gt=None, rec=0, log=False, rows=[], odom=[], person=None, cond=None, walking=None, done=False, bump=False, hit=False, speed=0., last=None, names=set()); C = {}
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
sec = lambda t: t.sec + t.nanosec / 1e9
now = lambda: n.get_clock().now().nanoseconds / 1e9


def on_person(m):
    S['names'] = {p.name for p in m.pose}
    for p in m.pose:
        if p.name == 'person': S['person'] = (p.position.x, p.position.y)


def walk(v):
    t = Twist(); t.linear.x = v; person_pub.publish(t)


def on_gt(m):
    """실제 자세마다 겉면 거리를 재고, 사람 모형을 출발시키거나 치운다."""
    p = m.pose.pose; S['gt'] = g = (p.position.x, p.position.y, yaw(p.orientation)); t = sec(m.header.stamp)
    if not S['log'] or S['last'] and t - S['last'][0] < .045: return
    # 빠르기, 그다음 벽·상자·세워 둔 로봇까지의 거리를 구한다
    if S['last']: S['speed'] = math.dist(g[:2], S['last'][1][:2]) / max(t - S['last'][0], 1e-3)
    S['last'] = (t, g); c = S['cond']; r = WALLS if not c['box'] else np.vstack([WALLS, (*c['box'], arena.BOX / 2, arena.BOX / 2)]); w = c['person']; near = math.inf
    if w:
        # 로봇이 정한 자리에 오면 사람이 걷기 시작한다
        if S['walking'] is None and arena.person_go(w, g): S['walking'] = t; walk(w['v'])
        elif S['walking'] and not S['done'] and S['person']:
            x, y = S['person']; near = math.hypot(g[0] - x, g[1] - y) - arena.R_PERSON - arena.R_ROBOT
            if near <= 0 or (x - w['x1']) * w['v'] >= 0:
                if near <= 0: S['bump' if S['speed'] < .02 else 'hit'] = True      # 멈춘 로봇에 사람이 와서 부딪힌 것은 따로 센다
                S['done'] = True; walk(0.)
    d = min(arena.gap(g, r, [(*arena.PARKED, arena.R_ROBOT)]), near); S['rows'].append((t, *g, d))


n.create_subscription(Odometry, 'sim_ground_truth_pose', on_gt, Q)
n.create_subscription(Odometry, 'odom', lambda m: S['odom'].append((sec(m.header.stamp), m.twist.twist.linear.x, m.twist.twist.angular.z)) if S['log'] else None, Q)
ip = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
sel = n.create_publisher(String, 'controller_selector', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
person_pub = gz.advertise('/model/person/cmd_vel', Twist); gz.subscribe(Pose_V, '/world/mdf_arena/dynamic_pose/info', on_person)
step = lambda: rclpy.spin_once(n, timeout_sec=.02)


# 시뮬레이션 시간으로 s초 기다린다
def sim_wait(s):
    t, w = now(), time.time()
    while now() - t < s and time.time() - w < 10 * s + 5: step()


# 서비스를 부르고 답을 기다린다. 답이 없으면 None
def call(typ, name, q, to=5.):
    c = C.get(name) or C.setdefault(name, n.create_client(typ, name)); ok = c.wait_for_service(5); f = c.call_async(q) if ok else None; e = time.time() + to
    while ok and not f.done() and time.time() < e: step()
    if ok and f.done(): return f.result()
    n.destroy_client(C.pop(name)); return None           # 응답을 놓친 연결은 새로 만든다


# Nav2 노드를 준비 → 켜기 순서로 켠다
def up(names, limit=80):
    left, e = list(names), time.time() + limit
    while left and time.time() < e:
        for x in list(left):
            g = lambda: (lambda r: r.current_state.label if r else None)(call(GetState, x + '/get_state', GetState.Request(), 3)); s = g()
            if s in ('unconfigured', 'inactive'):
                q = ChangeState.Request(); q.transition.id = 1 if s == 'unconfigured' else 3; call(ChangeState, x + '/change_state', q, 15); s = g()
            if s == 'active': left.remove(x)
    if left: sys.exit(f'켜지지 않음: {left}')


# 가제보 서비스를 부른다. 8번까지 다시 한다
def gz_call(service, req, made=None):
    for i in range(8):                                   # 켠 직후에는 Gazebo 서비스가 아직 안 보일 수 있다
        ok, good = GZ('/world/mdf_arena/' + service, req)
        if good: return
        sim_wait(1.)
        if made and made in S['names']: return           # 응답만 놓치고 물체는 만들어진 경우. 다시 만들면 '이미 있음'으로 실패한다
        print(f'gz {service} 다시 시도 {i + 1}: ' + ('거절' if ok else '응답 없음'), flush=True)
    sys.exit(f'gz {service} 실패')


# 물체나 로봇을 그 자리로 옮긴다
def put(name, x, y, a=0., z=.01):
    p = Pose(name=name); p.position.x, p.position.y, p.position.z = float(x), float(y), z; p.orientation.z, p.orientation.w = math.sin(a / 2), math.cos(a / 2); gz_call('set_pose', p)


# 물체를 만들어 경기장 밖에 둔다
def make(name, shape, static, extra=''):
    f = EntityFactory(); f.pose.position.x, f.pose.position.y = arena.AWAY[name]; f.pose.position.z = .55 if name == 'person' else .26
    f.sdf = (f'<sdf version="1.9"><model name="{name}"><static>{static}</static>{extra}<link name="l"><gravity>false</gravity><inertial><mass>60</mass><inertia><ixx>5</ixx><iyy>5</iyy><izz>1</izz></inertia></inertial>'
             f'<collision name="c"><geometry>{shape}</geometry></collision><visual name="v"><geometry>{shape}</geometry></visual></link></model></sdf>'); gz_call('create', f, name)


# 지금 추정한 자세 (AMCL)
def est():
    try: w = buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform; return w.translation.x, w.translation.y, yaw(w.rotation)
    except Exception: return None


# 실제 자세를 AMCL에 알려 준다. 위치 오차가 주행 비교에 섞이지 않게 하기 위해서다
def localize():
    for _ in range(20):
        g = S['gt']; m = PoseWithCovarianceStamped(); m.header.stamp = n.get_clock().now().to_msg(); m.header.frame_id = 'map'
        m.pose.pose.position.x, m.pose.pose.position.y = g[:2]; m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(g[2] / 2), math.cos(g[2] / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = .05; m.pose.covariance[35] = .03; ip.publish(m); sim_wait(1.2); x = est()
        if x and math.dist(x[:2], S['gt'][:2]) < .15 and abs(math.remainder(x[2] - S['gt'][2], 2 * math.pi)) < .15: return
    sys.exit(f'초기 위치가 적용되지 않음 {x} {S["gt"]}')


nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')


# 목표로 보내고 끝날 때까지 본다. 부딪히거나 시간이 넘으면 취소한다
def drive(g):
    p = PoseStamped(); p.header.frame_id = 'map'; p.pose.position.x, p.pose.position.y = g[:2]; p.pose.orientation.z, p.pose.orientation.w = math.sin(g[2] / 2), math.cos(g[2] / 2); h = None
    S['rec'] = 0; f = nav.send_goal_async(NavigateToPose.Goal(pose=p), feedback_callback=lambda m: S.update(rec=m.feedback.number_of_recoveries)); t0 = now(); e = time.time() + 10
    while not f.done() and time.time() < e: step()
    h = f.result() if f.done() else None
    if not h or not h.accepted: sys.exit('목표를 받지 않음 (장치 오류)')
    r = h.get_result_async(); w = time.time()
    while not r.done() and now() - t0 < LIMIT and time.time() - w < 4 * LIMIT and not S['hit']: step()
    T = now() - t0
    if r.done(): return {4: 'ok', 5: 'canceled', 6: 'aborted'}.get(r.result().status, 'unknown'), T
    h.cancel_goal_async(); e = time.time() + 5
    while not r.done() and time.time() < e: step()
    return 'collision' if S['hit'] else 'timeout', T


# 여기서부터 실행. 실제 자세가 오는지 확인 → 물체 만들기 → 위치 추정 → Nav2 켜기
e = time.time() + 25
while time.time() < e and not S['gt']: step()
if not S['gt']: sys.exit('실제 자세가 오지 않음')
make('box', '<box><size>0.4 0.4 0.5</size></box>', 'false')
make('person', '<cylinder><radius>0.15</radius><length>1.0</length></cylinder>', 'false', '<plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/>')
put('robot4/turtlebot4', *arena.P2); sim_wait(2); up(['map_server', 'amcl']); localize()
up(['controller_server', 'smoother_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower', 'velocity_smoother', 'collision_monitor']); assert nav.wait_for_server(20)
# controller_server 프로세스를 찾아 CPU를 잰다. 같은 시뮬레이션의 것만 고른다
pid = [p for p in os.listdir('/proc') if p.isdigit() and os.path.exists(f'/proc/{p}/cmdline') and open(f'/proc/{p}/cmdline', 'rb').read().split(b'\0')[0].endswith(b'nav2_controller/controller_server') and b'GZ_PARTITION=navstudyP\0' in open(f'/proc/{p}/environ', 'rb').read()]
assert len(pid) == 1, f'controller_server {pid}'
cpu = lambda: sum(map(int, open(f'/proc/{pid[0]}/stat').read().rsplit(')', 1)[1].split()[11:13])) / os.sysconf('SC_CLK_TCK')
print('준비', flush=True); order = np.random.default_rng([7, BLOCK]); RAW = os.path.splitext(OUT)[0] + '_raw'; os.makedirs(RAW, exist_ok=True)
# 상황과 방식의 순서를 섞는다. 늘 먼저 달리는 방식이 유리하거나 불리하지 않게 하기 위해서다
for scene in order.permutation(('T1',) if STAGE == 'tune' else arena.SCENES):
    for c in map(str, order.permutation(CTRL)):
        R = analyze.load(OUT)
        if any((r['controller'], r['scene'], r['block']) == (c, scene, str(BLOCK)) for r in R) or STAGE == 'main' and analyze.stopped(R, c): continue
        # 조건을 만들고, 이번에 쓸 Controller를 고른다
        k = arena.condition(str(scene), BLOCK); S.update(log=False); walk(0.); sel.publish(String(data=c))
        # 상자와 사람을 놓고, 안 쓰는 것은 경기장 밖으로 치운다
        put('box', *(k['box'] or arena.AWAY['box']), z=.26); w = k['person']; put('person', *((w['x0'], w['y']) if w else arena.AWAY['person']), z=.55)
        put('robot4/turtlebot4', *k['start']); sim_wait(1.5); assert math.dist(S['gt'][:2], k['start'][:2]) < .1, f'옮기기 실패 {S["gt"]} {k["start"]}'
        localize()
        # 앞 주행에서 본 장애물을 지도에서 지운다
        for m in ('global', 'local'): call(ClearEntireCostmap, f'{m}_costmap/clear_entirely_{m}_costmap', ClearEntireCostmap.Request())
        sim_wait(1.5); S.update(rows=[], odom=[], cond=k, walking=None, done=False, bump=False, hit=False, speed=0., last=None, log=True)
        # 달린다
        w0, c0 = time.time(), cpu(); status, T = drive(k['goal']); W, cp = time.time() - w0, cpu() - c0; walk(0.); S['log'] = False
        a, o = np.array(S['rows']), np.array(S['odom']); err = math.dist(S['gt'][:2], k['goal'][:2]); gapmin = float(a[:, 4].min())
        if w and not S['walking']: sys.exit('사람 모형이 출발하지 않음 (장치 오류)')
        # v: 0.3초 평균 속도. 가감속(acc95)과 회전 흔들림(wz_rough)을 여기서 구한다
        hit = S['hit'] or (gapmin <= 0 and not S['bump']); t = np.arange(o[0, 0], o[-1, 0], .1); v = np.convolve(np.interp(t, o[:, 0], o[:, 1]), np.ones(3) / 3, 'same')[1:-1]; wz = np.interp(t, o[:, 0], o[:, 2])
        row = dict(controller=c, scene=scene, block=BLOCK, dir=k['dir'], status=status, success=int(status == 'ok' and err <= TOL and not hit), collision=int(hit), bumped=int(S['bump']), min_gap=round(gapmin, 3), time_s=round(T, 2), goal_err=round(err, 3),
                   acc95=round(float(np.percentile(np.abs(np.diff(v)) / .1, 95)), 3), wz_rough=round(float(np.abs(np.diff(wz)).sum()), 2), vmax=round(float(v.max()), 3), recov=S['rec'], cpu_pct=round(100 * cp / max(W, .1), 1), rtf=round(T / max(W, .1), 2), config=CFG)
        new = not os.path.exists(OUT)
        # 한 번 달릴 때마다 바로 저장한다
        with open(OUT, 'a', newline='') as fh:
            q = csv.DictWriter(fh, list(row)); new and q.writeheader(); q.writerow(row)
        np.savez_compressed(f'{RAW}/{c}_{scene}_{BLOCK}.npz', rows=a, odom=o); print({x: str(y) for x, y in row.items()}, flush=True)
