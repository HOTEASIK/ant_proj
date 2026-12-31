"""화면(HTML)을 보내는 주소. templates 폴더의 파일을 채워서 그대로 보낸다."""
from pathlib import Path

from fastapi import APIRouter, Request
from fastapi.templating import Jinja2Templates

from ..core import ros
from ..core.config import MAX_PAYLOAD_KG, ROBOT_TIMEOUT_SEC

router = APIRouter(include_in_schema=False)
APP = Path(__file__).parent.parent
templates = Jinja2Templates(APP / "templates")


def static_url(name: str) -> str:
    """static 파일의 주소. 고친 시각을 붙여서, 파일을 고치면 브라우저가 저장해 둔 옛 파일을 쓰지 않게 한다."""
    return f"/static/{name}?v={int((APP / 'static' / name).stat().st_mtime)}"


templates.env.globals["static_url"] = static_url


def page(request: Request, name: str):
    """templates의 HTML에 설정값을 채워 보낸다. name: 파일 이름"""
    return templates.TemplateResponse(request, name, {
        "robot_connected": ros.CONNECTED,
        "max_payload": MAX_PAYLOAD_KG,
        "robot_timeout": ROBOT_TIMEOUT_SEC,
    })


@router.get("/")
async def login_page(request: Request):
    """처음 화면"""
    return page(request, "login.html")


@router.get("/worker")
async def worker_page(request: Request):
    """작업자 화면. 로그인 확인은 worker.js가 한다."""
    return page(request, "worker.html")


@router.get("/admin")
async def admin_page(request: Request):
    """관리자 화면. 로그인과 역할 확인은 admin.js가 한다."""
    return page(request, "admin.html")
