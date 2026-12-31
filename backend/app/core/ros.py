"""로봇(ROS 2)으로 명령을 보내는 곳.

지금은 로그만 남긴다. 팀의 ant_interfaces 패키지가 준비되면 이 파일의 두 함수 안쪽만 바꾸고 CONNECTED를 True로 한다.
로봇이 accepted=false로 답하면 AppError(409, reason), 답이 없으면 AppError(502, ...)를 낸다.
배송 잠금을 잡은 채 호출되므로 응답은 짧게(2초 정도) 기다린다.
기다릴 때 서버 전체가 멈추지 않도록 반드시 await로 기다린다. time.sleep 등은 쓰면 안 된다.

반대로 로봇에서 들어오는 값은 ROS 구독 콜백에서 아래 함수를 부르면 된다.
콜백은 다른 스레드에서 돌므로 asyncio.run_coroutine_threadsafe(함수(...), 서버의 이벤트 루프)로 부른다.
  battery_state, amcl_pose → robot_service.update_status(...)
  mission/state            → delivery_service.report(...)
"""
import logging

log = logging.getLogger("uvicorn.error")

# False이면 화면에 "실제 로봇은 멈추지 않는다"고 경고한다
CONNECTED = False


async def call(robots: list[str], service: str, **request) -> None:
    """mission/... 과 safety/... 는 로봇마다 하나씩(/robot4/mission/call), carry/... 는 하나만 있는 서비스다."""
    names = [service] if service.startswith("carry/") else [f"/{r}/{service}" for r in robots]
    log.warning("[ROS 연결 전, 보내지 않음] %s %s", ", ".join(names), request)


async def publish_mode(mode: str) -> None:
    """/system/mode"""
    log.warning("[ROS 연결 전, 보내지 않음] /system/mode %s", mode)
