"""지도 불러오기 시험: map_server의 답이 안 오거나 실패해도 다시 요청하는지 본다."""
import os

import pytest
import rclpy
from nav2_msgs.srv import LoadMap
from rclpy.task import Future

from ant_solo import map_db, map_loader

MAP_YAML = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'maps', 'arena_slam_20261230.yaml')


class FakeClient:
    """요청을 모아 두기만 하는 가짜 서비스 클라이언트. 답은 시험에서 직접 준다."""

    def __init__(self):
        self.futures = []
        self.removed = []

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.futures.append(Future())
        return self.futures[-1]

    def remove_pending_request(self, future):
        self.removed.append(future)


@pytest.fixture
def loader(tmp_path, monkeypatch):
    db = str(tmp_path / 'test.db')
    connection = map_db.connect(db, create=True)
    map_db.add(connection, 'test', MAP_YAML, (0.1, -1.3, 0.0), use=True)
    connection.close()

    clock = [100.0]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    rclpy.init(args=['--ros-args', '-p', f'db:={db}', '-p', f'cache:={tmp_path}'], domain_id=78)
    node = map_loader.MapLoader()
    node.load_client = FakeClient()
    node.clock = clock
    yield node
    node.destroy_node()
    rclpy.shutdown()


def reply(node, future, result=LoadMap.Response.RESULT_SUCCESS):
    """map_server가 답한 것처럼 한다."""
    response = LoadMap.Response(result=result)
    response.map.info.width = node.map_row['width']
    response.map.info.height = node.map_row['height']
    future.set_result(response)
    node.loaded_callback(future)


def test_asks_again_when_no_reply(loader):
    futures = loader.load_client.futures
    loader.timer_callback()
    loader.clock[0] += 1.0
    loader.timer_callback()
    assert len(futures) == 1            # 답을 기다리는 동안에는 또 보내지 않는다

    loader.clock[0] += 10.0
    loader.timer_callback()
    assert len(futures) == 2            # 오래 답이 없으면 다시 보낸다
    assert loader.load_client.removed == futures[:1]
    reply(loader, futures[1])
    assert loader.state == 'LOCALIZING'


def test_asks_again_after_failure(loader):
    futures = loader.load_client.futures
    loader.timer_callback()
    reply(loader, futures[0], LoadMap.Response.RESULT_UNDEFINED_FAILURE)
    assert loader.state == 'LOAD_FAILED'
    loader.timer_callback()
    reply(loader, futures[1])
    assert loader.state == 'LOCALIZING'


def test_ignores_late_reply(loader):
    futures = loader.load_client.futures
    loader.timer_callback()
    loader.clock[0] += 10.0
    loader.timer_callback()
    reply(loader, futures[0], LoadMap.Response.RESULT_UNDEFINED_FAILURE)
    assert loader.state == 'LOADING'    # 포기한 요청의 늦은 답은 쓰지 않는다
    reply(loader, futures[1])
    assert loader.state == 'LOCALIZING'
