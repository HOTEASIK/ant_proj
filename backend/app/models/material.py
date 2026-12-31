"""material_list 문서의 모양"""
from .base import Annotated, Field, Literal, Mode, Model, NotNegative, Part

XY = Annotated[list[float], Field(min_length=2, max_length=2)]
XYZ = Annotated[list[float], Field(min_length=3, max_length=3)]
Outline = Annotated[list[XY], Field(min_length=3)]
Quantity = Annotated[int, Field(ge=0)]


class Below(Part):
    """받칠 면 아래쪽 공간"""
    id: str
    outline: Outline
    holes: list
    z_min: float


class SupportSurface(Part):
    """로봇이 받칠 수 있는 면 하나"""
    id: str
    z: float
    outline: Outline
    holes: list
    below: list[Below]


class Geometry(Part):
    """자재의 크기와 모양"""
    size: XYZ
    volume: NotNegative
    centroid: XYZ
    support_surfaces: list[SupportSurface]


class Property(Part):
    """자재의 무게와 재질"""
    mass_kg: NotNegative
    material: str
    solid: bool
    density: float = None
    friction_static: float = None
    elastic_modulus_GPa: float = None
    center_of_mass: XYZ = None
    notes: str = None


class Material(Model):
    """material_list: 자재와 재고. session_id가 없다.
    available_qty가 total_qty 이하인지는 DB 규칙이 확인한다.
    """
    mode: Mode
    name: str
    total_qty: Quantity
    available_qty: Quantity
    robot_count: Literal[1, 2] | None
    pickup_x: float
    pickup_y: float
    pickup_yaw: float
    geometry: Geometry = None
    property: Property = None
