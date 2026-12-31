"""임시 MongoDB를 따로 띄워서 시험한다. 진짜 DB는 건드리지 않는다.
실행: cd server && ../venv/bin/python -m pytest tests
"""
import os
import socket
import subprocess
import sys
import tempfile
import time
from functools import partial
from pathlib import Path

import pytest
from pymongo import MongoClient

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE.parent))
with socket.socket() as s:
    s.bind(("127.0.0.1", 0))
    PORT = s.getsockname()[1]
os.environ["ROS_FEED"] = "0"  # 진짜 로봇에 연결하지 않는다
os.environ["MONGO_URL"] = f"mongodb://127.0.0.1:{PORT}"


@pytest.fixture(scope="session")
def mongo():
    with tempfile.TemporaryDirectory() as path:
        proc = subprocess.Popen(["mongod", "--dbpath", path, "--port", str(PORT),
                                 "--bind_ip", "127.0.0.1"], stdout=subprocess.DEVNULL)
        try:
            client = MongoClient(os.environ["MONGO_URL"], serverSelectionTimeoutMS=500, tz_aware=True)
            db = client["turtle_delivery"]  # 결과를 확인하는 용도의 동기 연결
            for _ in range(60):
                try:
                    client.admin.command("ping")
                    break
                except Exception:
                    time.sleep(0.5)
            yield db
            client.close()
        finally:
            proc.terminate()
            proc.wait()


@pytest.fixture(scope="session")
def server(mongo):
    # 비동기 DB 연결은 이벤트 루프 하나에 묶이므로 시험 내내 서버 하나를 같이 쓴다
    from fastapi.testclient import TestClient
    from app.main import app
    with TestClient(app) as client:
        yield client


@pytest.fixture
def api(mongo, server):
    for name in mongo.list_collection_names():
        mongo[name].delete_many({})
    global _portal
    _portal = server.portal
    return server


def run(func, *args, **kwargs):
    """서비스의 비동기 함수를 서버와 같은 이벤트 루프에서 부른다."""
    return _portal.call(partial(func, *args, **kwargs))


@pytest.fixture
def sent(monkeypatch):
    """로봇에 보낸 명령을 모아 둔다."""
    from app.core import ros
    calls = []
    async def fake_call(robots, service, **kw):
        calls.append((robots, service, kw))
    monkeypatch.setattr(ros, "call", fake_call)
    return calls
