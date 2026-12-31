"""aruco_log 문서의 모양"""
from .base import Oid, SessionModel, datetime


class ArucoLog(SessionModel):
    """aruco_log: ArUco 스캔 결과"""
    delivery_id: Oid
    robot_id: Oid
    marker_id: str
    success: bool
    tried_at: datetime
