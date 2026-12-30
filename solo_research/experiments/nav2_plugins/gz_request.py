"""Gazebo에 명령(set_pose, create)을 보내는 별도 프로세스.
한 프로세스에서 자세를 구독(파이썬 콜백)하면서 명령을 보내면 응답을 놓칠 때가 있다. 그래서 구독이 없는 프로세스에서 보낸다."""
import multiprocessing as mp


def _serve(pipe, parent):
    parent.close()
    from gz.transport13 import Node
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    typ = {'Pose': Pose, 'EntityFactory': EntityFactory}; node = Node()
    while True:
        try: service, name, data = pipe.recv()
        except (EOFError, KeyboardInterrupt): return
        req = typ[name](); req.ParseFromString(data); ok, r = node.request(service, req, type(req), Boolean, 3000); pipe.send((bool(ok), bool(ok and r.data)))


class Requester:
    """rclpy와 gz 노드를 만들기 전에 만든다 (스레드가 생긴 뒤 fork하면 안 된다)."""

    def __init__(self):
        c = mp.get_context('fork'); self.pipe, child = c.Pipe(); self.p = c.Process(target=_serve, args=(child, self.pipe), daemon=True); self.p.start(); child.close()

    def __call__(self, service, req):
        """(응답이 왔는가, 성공했는가)"""
        self.pipe.send((service, type(req).__name__, req.SerializeToString()))     # 메시지는 pickle이 안 된다
        return self.pipe.recv() if self.pipe.poll(10) else (False, False)
