"""자재 배송 터틀봇 서버. 실행: python -m uvicorn app.main:app --port 8000

routes(주소) → services(규칙) → repositories(DB). 공통 설정은 core, 입출력 형식은 schemas.
화면은 templates(HTML)와 static(CSS, JS).
DB에 저장하는 모양은 models. DB 구조를 바꾸면 core/config.py의 COLLECTIONS와 models를 같이 고친다.
"""
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI
from fastapi.staticfiles import StaticFiles

from .core import exceptions, ros_feed
from .core.database import client, create_collections
from .repositories import robot_repository
from .routes import (analytics_route, delivery_route, live_route, login_route, map_route,
                     material_route, mode_route, page_route, robot_route, worker_route, zone_route)


@asynccontextmanager
async def lifespan(app: FastAPI):
    """yield 앞은 서버가 켜질 때, 뒤는 꺼질 때 한 번씩 실행된다."""
    await create_collections()  # DB가 꺼져 있으면 여기서 서버 시작이 실패한다
    ros_feed.start([r["name"] for r in await robot_repository.find_all()])
    yield
    ros_feed.stop()
    await client.close()  # 서버가 꺼질 때 DB 연결을 닫는다


app = FastAPI(title="자재 배송 터틀봇 API", version="3.0", lifespan=lifespan)

for module in (login_route, delivery_route, mode_route, robot_route, material_route, zone_route, worker_route,
               map_route, analytics_route):
    app.include_router(module.router, prefix="/api")
app.include_router(live_route.router)
app.include_router(page_route.router)
app.mount("/static", StaticFiles(directory=Path(__file__).parent / "static"), name="static")

exceptions.register(app)
