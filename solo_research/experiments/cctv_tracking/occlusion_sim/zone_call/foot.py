"""가제보에서 작업자의 발을 대신하는 상자. 로봇의 앞 범퍼에 실제로 닿게 해서 hazard_detection이 나오게 한다. gz_check.py가 쓴다."""
import math

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node

FAR, SIZE, FRONT = (-3.0, -3.0), (.10, .12, .08), .17       # 쓰지 않을 때 두는 곳, 상자 크기, 로봇 중심에서 앞 범퍼까지 m
SDF = '<sdf version="1.9"><model name="foot"><static>true</static><link name="l"><collision name="c"><geometry><box><size>{0} {1} {2}</size></box></geometry></collision><visual name="v"><geometry><box><size>{0} {1} {2}</size></box></geometry></visual></link></model></sdf>'


class Foot:
    def __init__(self, name='foot', size=SIZE):
        self.name, self.z = name, size[2] / 2 + .02; self.n = Node(); self.world = next(s.split('/')[2] for s in self.n.service_list() if s.startswith('/world/') and s.endswith('/create'))
        q = EntityFactory(sdf=SDF.format(*size).replace('name="foot"', f'name="{name}"'), name=name); q.pose.position.x, q.pose.position.y, q.pose.position.z = *FAR, self.z; assert self._ask('create', q, EntityFactory), '발을 만들지 못함'

    # 가제보에 물체를 만들거나 옮겨 달라고 부탁한다. 성공하면 True
    def _ask(self, name, q, kind):
        ok, r = self.n.request(f'/world/{self.world}/{name}', q, kind, Boolean, 2000); return ok and r.data

    def put(self, xy, yaw=0.):
        q = Pose(name=self.name); q.position.x, q.position.y, q.position.z = *xy, self.z; q.orientation.z, q.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2); return self._ask('set_pose', q, Pose)

    def near(self, robot, gap):
        """로봇(x, y, 방향)의 앞 범퍼에서 gap m 떨어진 곳. 음수면 눌린 것"""
        d = FRONT + SIZE[0] / 2 + gap; return self.put((robot[0] + d * math.cos(robot[2]), robot[1] + d * math.sin(robot[2])), robot[2])

    def away(self): return self.put(FAR)
