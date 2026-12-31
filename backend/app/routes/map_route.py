"""/api/maps 주소"""
from typing import Annotated

from fastapi import APIRouter, File, Form, Response, UploadFile

from ..schemas.common import Id, Num, Text
from ..schemas.map import MapOut, MapShape
from ..services import map_service as service

router = APIRouter(prefix="/maps", tags=["맵"])


@router.get("/latest", summary="가장 최근 맵 정보")
async def get_latest_map() -> MapOut:
    """pgm 파일은 빼고 이름, 해상도, 기준 좌표만 보낸다."""
    return await service.get_latest()


@router.get("/{map_id}/shape", summary="화면에 그릴 반듯한 맵")
async def get_map_shape(map_id: Id) -> MapShape:
    """바닥 테두리를 m 단위 점으로 보낸다. 화면은 이 점을 이어 그린다."""
    return await service.get_shape(map_id)


@router.get("/{map_id}/file", summary="맵 pgm 파일", response_class=Response)
async def get_map_file(map_id: Id):
    """원본 pgm 파일 그대로"""
    return Response(await service.get_file(map_id), media_type="image/x-portable-graymap")


@router.post("", status_code=201, summary="맵 올리기")
async def create_map(
    name: Annotated[Text, Form()],
    resolution: Annotated[Num, Form(gt=0)],
    origin_x: Annotated[Num, Form()],
    origin_y: Annotated[Num, Form()],
    origin_yaw: Annotated[Num, Form()],
    pgm_file: Annotated[UploadFile, File()],
) -> MapOut:
    """pgm 파일과 yaml의 값을 폼으로 받는다."""
    return await service.create(name, resolution, origin_x, origin_y, origin_yaw,
                                await pgm_file.read())
