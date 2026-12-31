"""앱 전체에서 쓰는 예외 처리."""
from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse
from pymongo.errors import ConnectionFailure, DuplicateKeyError, OperationFailure

DB_DOWN = "DB에 연결할 수 없습니다. MongoDB가 켜져 있는지 확인하세요"


class AppError(Exception):
    """서비스에서 요청을 거절할 때 쓴다. 예: raise AppError(404, "배송을 찾을 수 없습니다")"""

    def __init__(self, status: int, detail: str):
        """status: HTTP 상태 코드, detail: 화면에 보여 줄 이유"""
        super().__init__(detail)
        self.status, self.detail = status, detail


def register(app: FastAPI) -> None:
    """예외를 {"detail": 이유} 모양의 응답으로 바꾸는 규칙을 앱에 등록한다."""
    @app.exception_handler(AppError)
    def app_error(request: Request, exc: AppError):
        """서비스가 거절한 요청"""
        return JSONResponse({"detail": exc.detail}, exc.status)

    @app.exception_handler(ConnectionFailure)
    def db_down(request: Request, exc: ConnectionFailure):
        """DB가 꺼져 있을 때"""
        return JSONResponse({"detail": DB_DOWN}, 503)

    @app.exception_handler(DuplicateKeyError)
    def duplicated(request: Request, exc: DuplicateKeyError):
        """겹치면 안 되는 값(인부 ID)이 이미 있을 때"""
        return JSONResponse({"detail": "이미 등록된 번호입니다"}, 409)

    @app.exception_handler(OperationFailure)
    def db_rejected(request: Request, exc: OperationFailure):
        """DB가 저장을 거절했을 때"""
        if exc.code == 121:  # config.py COLLECTIONS의 규칙 위반
            return JSONResponse(
                {"detail": "DB 규칙에 맞지 않는 값입니다 (예: 남은 수량이 전체 수량보다 많음)"}, 422)
        return JSONResponse({"detail": "DB 작업에 실패했습니다"}, 500)
