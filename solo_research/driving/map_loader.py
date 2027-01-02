"""DB의 지도를 Nav2에 넣고, 충전독에 있으면 처음 위치를 알려준다. while 없이 타이머와 콜백으로만 돈다.
상태(map/status): LOADING → LOCALIZING → READY. 실패하면 NO_MAP, LOAD_FAILED"""
import math, os, sqlite3, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from irobot_create_msgs.msg import DockStatus
from nav2_msgs.srv import LoadMap
from std_msgs.msg import Float32, String
import map_db
# 늦게 켠 노드도 마지막 값을 받는 통신 설정
TL = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
class MapLoader(Node):
    def __init__(s):
        super().__init__('map_loader')
        # match_ok 이상인 일치율이 match_time_s 동안 이어지면 위치를 잡은 것으로 본다
        s.db = s.declare_parameter('db', '').value; s.cache = os.path.expanduser(s.declare_parameter('cache', '~/.cache/ant_maps').value)
        s.good = s.declare_parameter('match_ok', 0.8).value; s.hold = s.declare_parameter('match_time_s', 1.0).value
        # m: 지도 1행, docked: 충전독에 있나, busy: 답을 기다리는 중, sent: 처음 위치를 보낸 때, since: 일치율이 좋아진 때
        s.state = ''; s.m = None; s.docked = False; s.busy = False; s.sent = None; s.since = None; s.url = None
        s.ps = s.create_publisher(String, 'map/status', TL); s.pi = s.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        s.create_subscription(DockStatus, 'dock_status', lambda m: setattr(s, 'docked', m.is_docked), qos_profile_sensor_data)
        s.create_subscription(Float32, 'localization/match', s.on_match, 10)
        s.cl = s.create_client(LoadMap, 'map_server/load_map'); s.set('LOADING'); s.create_timer(1.0, s.tick)
    # 상태가 바뀔 때만 알리고 기록한다
    def set(s, v, why=''):
        if v != s.state: s.state = v; s.ps.publish(String(data=v)); (s.get_logger().error if v in ('NO_MAP', 'LOAD_FAILED') else s.get_logger().info)(f'{v} {why}')
    def now(s): return s.get_clock().now().nanoseconds / 1e9
    # 1초마다: 지도가 없으면 다시 넣고, 위치를 잡는 중이면 처음 위치를 보낸다
    def tick(s):
        if s.state in ('LOADING', 'NO_MAP', 'LOAD_FAILED'): s.load()
        elif s.state == 'LOCALIZING' and s.docked and (s.sent is None or s.now() - s.sent > 5.0): s.send_pose()   # AMCL이 늦게 켜져도 받도록 5초마다 다시
    # DB에서 지도를 꺼내 파일로 쓰고 map_server에 넣는다
    def load(s):
        if s.busy or not s.cl.service_is_ready(): return
        try:
            c = map_db.connect(s.db)
            try: s.m = map_db.load_active(c)
            finally: c.close()
            s.url = map_db.export(s.m, s.cache)
        except (map_db.MapError, sqlite3.Error, OSError) as e: s.set('NO_MAP', str(e)); return
        s.busy = True; s.cl.call_async(LoadMap.Request(map_url=s.url)).add_done_callback(s.loaded)
    # map_server의 답. 크기까지 맞아야 성공으로 본다
    def loaded(s, f):
        s.busy = False
        if f.exception() or f.result().result != LoadMap.Response.RESULT_SUCCESS: s.set('LOAD_FAILED', str(f.exception() or f.result().result)); return
        i = f.result().map.info
        if (i.width, i.height) != (s.m['width'], s.m['height']): s.set('LOAD_FAILED', '크기가 다름'); return
        s.set('LOCALIZING', f"{s.m['map_id']} {i.width}×{i.height}칸")
    # 충전독의 위치를 AMCL에 처음 위치로 알려 준다. 독에 있을 때만 부른다
    def send_pose(s):
        p = PoseWithCovarianceStamped(); p.header.frame_id = 'map'; q = p.pose.pose
        q.position.x, q.position.y = s.m['dock_x'], s.m['dock_y']; q.orientation.z, q.orientation.w = math.sin(s.m['dock_yaw'] / 2), math.cos(s.m['dock_yaw'] / 2)
        # 이만큼은 틀릴 수 있다고 알려 준다 (위치 0.05 m², 방향 0.03 rad²)
        p.pose.covariance[0] = p.pose.covariance[7] = 0.05; p.pose.covariance[35] = 0.03; s.pi.publish(p); s.sent = s.now(); s.since = None
    # 일치율이 기준 밑으로 내려가면 처음부터 다시 센다
    def on_match(s, m):
        if s.state != 'LOCALIZING': return
        if m.data < s.good: s.since = None; return
        s.since = s.now() if s.since is None else s.since
        if s.now() - s.since >= s.hold: s.set('READY', f'일치율 {m.data:.2f}')
if __name__ == '__main__':
    rclpy.init(); n = MapLoader()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
