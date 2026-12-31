"""자재 요청과 응답의 모양"""
from pydantic import model_validator

from .common import Annotated, BaseModel, Count, Field, Literal, Mode, Num, Positive, Text

XY = Annotated[list[Num], Field(min_length=2, max_length=2)]
XYZ = Annotated[list[Num], Field(min_length=3, max_length=3)]
Outline = Annotated[list[XY], Field(min_length=3)]
RobotCount = Annotated[Literal[1, 2] | None,
                       Field(description="1 로봇 1대 / 2 로봇 2대 / null 판정 전")]


class Below(BaseModel):
    """받침면 아래에 있는 것 (다리 등)"""
    id: Text
    outline: Outline
    holes: list
    z_min: Num


class SupportSurface(BaseModel):
    """로봇이 받칠 수 있는 면 하나"""
    id: Text
    z: Num
    outline: Outline
    holes: list
    below: list[Below]


class Geometry(BaseModel):
    """자재의 크기와 모양"""
    size: Annotated[XYZ, Field(description="가로, 세로, 높이")]
    volume: Positive
    centroid: XYZ
    support_surfaces: list[SupportSurface]


# 기본값이 None인 칸은 '생략 가능'이라는 뜻이다. DB가 null을 거절하므로 null을 보낼 수는 없다.
class Property(BaseModel):
    """자재의 무게와 재질"""
    mass_kg: Annotated[Positive, Field(description="1개 무게 (kg)")]
    material: Text
    solid: bool
    density: Num = None
    friction_static: Num = None
    elastic_modulus_GPa: Num = None
    center_of_mass: XYZ = None
    notes: str = None


# property를 안 보내고 등록하면 들어가는 값. mass_kg 0은 '무게 미입력'이라는 뜻이다.
DEFAULT_PROPERTY = {"mass_kg": 0, "material": "없음", "solid": False}


# 모르는 칸이 오면 거절한다. 예전 이름(critic)으로 보낸 값이 말없이 사라지는 것을 막는다.
class MaterialIn(BaseModel, extra="forbid"):
    """자재 등록"""
    name: Text
    total_qty: Count
    available_qty: Count
    robot_count: RobotCount
    pickup_x: Num
    pickup_y: Num
    pickup_yaw: Num
    property: Annotated[Property, Field(
        default_factory=lambda: Property(**DEFAULT_PROPERTY),
        description="무게와 재질. 생략하면 기본값이 들어가고, 나중에 수정으로 입력한다",
        json_schema_extra={"default": DEFAULT_PROPERTY})]
    geometry: Geometry = None

    @model_validator(mode="after")
    def keep_default_property(self):
        """model_dump(exclude_unset=True)에서 기본값이 빠지지 않게 한다."""
        self.model_fields_set.add("property")
        return self


class MaterialPatch(BaseModel, extra="forbid"):
    """바꿀 값만 보낸다. property와 geometry는 통째로 바뀐다. 기본값은 넣지 않는다."""
    name: Text = None
    total_qty: Count = None
    available_qty: Count = None
    robot_count: RobotCount = None
    pickup_x: Num = None
    pickup_y: Num = None
    pickup_yaw: Num = None
    property: Property = None
    geometry: Geometry = None


class MaterialOut(MaterialIn, extra="ignore"):
    """material_list에는 session_id가 없다."""
    id: str
    mode: Mode
