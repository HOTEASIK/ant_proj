"""drive_logic이 보는 로봇의 공통 부분.

실제 로봇(ros_robot.py, drive.py)과 시험용 가짜 로봇이 함께 쓴다. ROS를 쓰지 않는다.
"""
import math

import numpy as np

from .obstacle import BLOCKED, Obstacle, Watcher, not_wall

EMPTY = np.zeros((0, 2))   # 점이 하나도 없는 배열
LONG_AGO = -1e9            # '아직 한 번도 안 옴'을 뜻하는 아주 옛날 시각


class RobotBase:
    def __init__(self, p):
        self.p = p

        # 받은 값의 최신값. None은 아직 모른다는 뜻이다
        self.grid = None           # 지도
        self.battery = None        # 배터리 (0~1)
        self.map_status = ''       # 지도 준비 상태
        self.locked = None         # 정지 잠금
        self.docked = None         # 충전독에 붙었는가
        self.hold = False          # 관제가 출발을 막고 있는가
        self.clock_offset = None   # 다른 PC와의 시계 차이 (s)

        # 센서 점 (map 좌표)과 잰 시각
        self.scan = EMPTY
        self.scan_t = LONG_AGO
        self.cloud = EMPTY
        self.cloud_t = LONG_AGO

        # 일치율. 기준마다 '언제부터 넘었는지, 언제부터 모자랐는지'를 적어 둔다
        self.match = None
        self.match_t = LONG_AGO
        self._above = {}
        self._below = {}

        # 주행 상태
        self.plan = None
        self.plan_reason = ''      # 경로를 못 받은 이유
        self.blocked_count = 0     # 막힌 횟수
        self.sent_obs = None       # 관제에 이미 알린 장애물
        self.last_state = '대기'
        self.reason = ''
        self.safe = []             # 지나온 안전지대

        # 장애물 감시
        self.watch = Watcher(p)
        self._seen = None          # 마지막으로 계산한 (점의 시각, 경로 번호)
        self._obs = None

    # ---------- 센서 ----------

    def set_match(self, value):
        """새 일치율을 받는다."""
        now = self.now()
        self.match = value
        self.match_t = now
        for threshold in (self.p.loc_match_min, self.p.loc_match_resume):
            if value >= threshold:
                self._above[threshold] = self._above.get(threshold) or now
                self._below[threshold] = None
            else:
                self._above[threshold] = None
                self._below[threshold] = self._below.get(threshold) or now

    def match_stale(self):
        """일치율이 끊겼는가"""
        return self.now() - self.match_t > self.p.scan_timeout_s

    def match_for(self, threshold):
        """일치율이 기준 이상으로 이어진 시간 (s)"""
        if self.match_stale() or not self._above.get(threshold):
            return 0.0
        return self.now() - self._above[threshold]

    def match_low_for(self, threshold):
        """일치율이 기준 미만으로 이어진 시간 (s). 값이 끊긴 것도 나쁜 것으로 센다."""
        if self.match_stale():
            return self.now() - self.match_t
        if self._below.get(threshold):
            return self.now() - self._below[threshold]
        return 0.0

    def cloud_fresh(self):
        """깊이 카메라 값이 최근 것인가"""
        return self.now() - self.cloud_t <= self.p.depth_timeout_s

    def scan_fresh(self):
        """LiDAR 값이 최근 것인가"""
        return self.now() - self.scan_t <= self.p.scan_timeout_s

    # ---------- 장애물 ----------

    def path_ahead(self, plan):
        """지금부터 look_ahead_m 앞까지의 경로 점"""
        status = self.track_status()
        path_time = status.t if status else 0.0
        return plan.ahead(path_time, self.p.look_ahead_m)

    def obstacle(self, plan):
        """경로 위의 장애물. 없으면 None"""
        key = (self.cloud_t, plan.plan_id)
        if self._seen != key:  # 점이 새로 왔을 때만 계산한다
            # 경로가 바뀌었으면 옛 기록으로 속도를 재지 않는다
            if self._seen and self._seen[1] != plan.plan_id:
                self.watch.hist.clear()
            self._seen = key
            self._obs = self.watch.update(self.cloud_t, self.cloud, self.path_ahead(plan),
                                          self.pose(), self.grid)
        return self._obs

    def ahead_obstacle(self):
        """카메라에 안 보이지만 앞이 막혔을 때, 물체가 있다고 보는 자리: 로봇 앞면에서 0.2 m"""
        x, y, yaw = self.pose()
        distance = self.p.robot_radius + 0.2
        return Obstacle(kind=BLOCKED, x=x + distance * math.cos(yaw), y=y + distance * math.sin(yaw),
                        radius=0.2, gap_width=0.0, speed=0.0, sure=True)

    def can_rotate(self):
        """제자리에서 돌 공간이 있는가"""
        pose = self.pose()
        if pose is None or not self.scan_fresh():
            return False
        if len(self.scan) == 0:
            return True
        nearest = float(np.hypot(*(self.scan - pose[:2]).T).min())
        return nearest >= self.p.rotate_clear_m

    # ---------- 안전지대 ----------
    # 지나온 곳 가운데 사방이 비어 있던 마지막 자리. 없으면 출발한 자리를 쓴다

    def start_safe_points(self):
        """출발할 때 부른다. 출발한 자리를 첫 안전지대로 한다."""
        pose = self.pose()
        self.safe = [pose] if pose else []

    def safe_point(self):
        return self.safe[-1]

    def save_safe_point(self, pose):
        """달리는 동안 부른다. 넓은 자리면 기억한다."""
        # 조금밖에 안 움직였으면 넘어간다
        if self.safe and math.dist(pose[:2], self.safe[-1][:2]) < self.p.safe_point_interval:
            return

        wall_distance = self.grid.at(pose)[0]
        points = not_wall(self.cloud, self.grid, self.p)
        object_distance = math.inf
        if len(points):
            object_distance = float(np.hypot(*(points - pose[:2]).T).min())

        if min(wall_distance, object_distance) >= self.p.safe_point_clearance or not self.safe:
            self.safe.append(pose)
