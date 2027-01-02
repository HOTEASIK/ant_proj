"""일치율: LiDAR 점이 지도 벽 0.2 m 안에 들어온 비율. AMCL이 위치를 제대로 잡았는지 확인한다."""
from collections import deque
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from scipy.ndimage import distance_transform_edt
from tf2_ros import Buffer, TransformException, TransformListener
class Match(Node):
    def __init__(s):
        # near_m: 벽에서 이 안이면 맞은 것으로 센다. 0.2 m라서 일치율이 높아도 위치가 10~20 cm 틀릴 수 있다
        super().__init__('match_node'); s.near = s.declare_parameter('near_m', 0.2).value; s.far = s.declare_parameter('max_range_m', 8.0).value
        s.dist = s.info = None; s.scans = deque(maxlen=10); s.buf = Buffer(); s.tl = TransformListener(s.buf, s, spin_thread=True); s.pub = s.create_publisher(Float32, 'localization/match', 10)
        s.create_subscription(OccupancyGrid, 'map', s.on_map, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        s.create_subscription(LaserScan, 'scan', s.on_scan, qos_profile_sensor_data); s.create_timer(0.2, s.tick)
    # 지도가 오면 모든 칸에서 가장 가까운 벽까지의 거리를 미리 계산해 둔다
    def on_map(s, m):
        occ = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width) >= 65; s.info = m.info
        s.dist = distance_transform_edt(~occ) * m.info.resolution if occ.any() else None
    def on_scan(s, m):   # 0.1초에 1개만 둔다
        t = Time.from_msg(m.header.stamp)
        if not s.scans or abs((t - Time.from_msg(s.scans[-1].header.stamp)).nanoseconds) >= 1e8: s.scans.append(m)
    # 0.2초마다: 알맞은 scan을 고르고 → 점을 지도 위로 옮기고 → 벽 가까이 있는 비율을 낸다
    def tick(s):
        if s.dist is None: return
        for m in reversed(s.scans):   # 측정한 때의 tf가 온 scan 중 가장 새것. 옛 위치로 계산하지 않는다
            try: t = s.buf.lookup_transform('map', m.header.frame_id, Time.from_msg(m.header.stamp)).transform; break
            except TransformException: continue
        else: return
        # 쓴 scan과 그보다 옛것을 버린다
        while s.scans and s.scans[0] is not m: s.scans.popleft()
        s.scans.popleft()
        r = np.array(m.ranges); a = m.angle_min + np.arange(len(r)) * m.angle_increment; k = np.isfinite(r) & (r > m.range_min) & (r < s.far)
        # 점이 너무 적으면 비율을 믿을 수 없다
        if k.sum() < 50: return
        q = t.rotation; x, y = r[k] * np.cos(a[k]), r[k] * np.sin(a[k])   # LiDAR는 수평이거나 뒤집혀 달려 있으므로 회전 전체를 계산
        X = (1 - 2 * (q.y**2 + q.z**2)) * x + 2 * (q.x * q.y - q.z * q.w) * y + t.translation.x; Y = 2 * (q.x * q.y + q.z * q.w) * x + (1 - 2 * (q.x**2 + q.z**2)) * y + t.translation.y
        # 지도 좌표(m) → 칸 번호. 지도 밖의 점은 벽에서 먼 것(9 m)으로 센다
        i = s.info; u = np.floor((X - i.origin.position.x) / i.resolution).astype(int); v = np.floor((Y - i.origin.position.y) / i.resolution).astype(int)
        g = (u >= 0) & (v >= 0) & (u < i.width) & (v < i.height); d = np.full(len(u), 9.); d[g] = s.dist[v[g], u[g]]; s.pub.publish(Float32(data=float((d < s.near).mean())))
if __name__ == '__main__':
    rclpy.init(); n = Match()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
