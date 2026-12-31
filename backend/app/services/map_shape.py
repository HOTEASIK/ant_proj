"""pgm 맵에서 바닥 테두리를 뽑아 반듯한 선으로 바꾼다. 화면에 그릴 때만 쓰고 원본 맵은 그대로 둔다."""
import math

import cv2
import numpy as np

FLOOR = 230    # ROS 맵: 0은 벽, 205는 모르는 곳, 254는 바닥
WOBBLE = 1.6   # 벽이 이만큼(픽셀) 울퉁불퉁한 것은 곧은 선으로 본다
STRAIGHT = 12  # 가로나 세로에서 이 각도(도) 안쪽이면 똑바로 세운다
SHORT = 0.25   # 이보다 짧은(m) 변은 벽 끝의 모서리로 보고 항상 똑바로 세운다
ROBOT_RADIUS = 0.2  # m


def _floor(pgm: bytes) -> np.ndarray | None:
    """가장 넓은 바닥 한 덩어리 (255가 바닥). 벽 밖으로 튄 점은 빠진다."""
    image = cv2.imdecode(np.frombuffer(pgm, np.uint8), cv2.IMREAD_GRAYSCALE)
    if image is None:
        return None
    floor = cv2.morphologyEx(np.uint8(image > FLOOR) * 255, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(floor, connectivity=4)
    if count < 2:
        return None
    return np.uint8(labels == 1 + stats[1:, cv2.CC_STAT_AREA].argmax()) * 255


def _rotate(points: np.ndarray, angle: float) -> np.ndarray:
    """점들을 원점 둘레로 angle(rad)만큼 돌린다."""
    c, s = math.cos(angle), math.sin(angle)
    return points @ np.array([[c, s], [-s, c]])


def _tilt(rings: list[np.ndarray]) -> float:
    """벽들이 가로세로에서 평균 몇 라디안 기울었는지. 긴 벽일수록 크게 반영한다."""
    total = 0j
    for ring in rings:
        for dx, dy in np.roll(ring, -1, axis=0) - ring:
            total += math.hypot(dx, dy) * np.exp(4j * math.atan2(dy, dx))
    return float(np.angle(total)) / 4


def _straighten(ring: np.ndarray) -> np.ndarray:
    """거의 가로나 세로인 변을 정확히 가로나 세로로 맞춘다."""
    lines = []  # (방향, 진행 부호, 길이, 가운데, 끝점)
    for a, b in zip(ring, np.roll(ring, -1, axis=0)):
        dx, dy = b - a
        length = math.hypot(dx, dy)
        near = 45 if length < SHORT else STRAIGHT
        slope = math.degrees(math.atan2(abs(dy), abs(dx)))
        kind = "h" if slope < near else "v" if slope >= 90 - near else "other"
        lines.append((kind, np.sign(dx if kind == "h" else dy), length, (a + b) / 2, b))

    def same(one, two):
        """같은 쪽으로 가는 가로 벽끼리, 또는 세로 벽끼리인지"""
        return one[0] != "other" and one[:2] == two[:2]

    def join(one, two):  # 같은 벽이 이어진 것은 하나로
        length = one[2] + two[2]
        return (*one[:2], length, (one[3] * one[2] + two[3] * two[2]) / length, two[4])

    walls = lines[:1]
    for line in lines[1:]:
        if same(walls[-1], line):
            walls[-1] = join(walls[-1], line)
        else:
            walls.append(line)
    if len(walls) > 1 and same(walls[-1], walls[0]):
        walls[0] = join(walls.pop(), walls[0])

    def on(wall, point):  # 점을 그 벽의 선 위로 옮긴다
        if wall[0] == "h":
            return float(point[0]), float(wall[3][1])
        if wall[0] == "v":
            return float(wall[3][0]), float(point[1])
        return float(point[0]), float(point[1])

    points = []
    for wall, after in zip(walls, walls[1:] + walls[:1]):
        if {wall[0], after[0]} == {"h", "v"}:
            points.append(on(after, on(wall, wall[4])))
        else:
            points += [on(wall, wall[4]), on(after, wall[4])]
    return np.array([p for i, p in enumerate(points) if p != points[i - 1]])


def draw(pgm: bytes, resolution: float, origin_x: float, origin_y: float, origin_yaw: float) -> dict:
    """angle: 맵이 기울어진 각도(rad). rings: 맵을 -angle만큼 돌려 똑바로 세운 바닥 테두리(m).
    첫 테두리 안의 다른 테두리는 장애물이다. 바닥을 못 찾으면 rings가 비어 있다.
    """
    floor = _floor(pgm)
    if floor is None:
        return {"angle": 0.0, "rings": []}
    rings = []
    for contour in cv2.findContours(floor, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)[0]:
        pixel = cv2.approxPolyDP(contour, WOBBLE, True)[:, 0]
        if len(pixel) < 3:
            continue
        # 픽셀 → ROS 맵 좌표(m). origin은 그림 왼쪽 아래 모서리다
        local = np.column_stack((pixel[:, 0] + .5, len(floor) - pixel[:, 1] - .5)) * resolution
        rings.append(_rotate(local, origin_yaw) + (origin_x, origin_y))
    angle = _tilt(rings)
    done = []
    for ring in (_rotate(r, -angle) for r in rings):
        straight = _straighten(ring)
        done.append(np.round(straight if len(straight) >= 3 else ring, 3).tolist())
    return {"angle": angle, "rings": done}


def can_stand(x: float, y: float, pgm: bytes, resolution: float, origin_x: float, origin_y: float,
              origin_yaw: float) -> bool:
    """로봇이 벽에 닿지 않고 서 있을 수 있는 자리인지. 다듬은 선이 아니라 원본 맵으로 본다."""
    floor = _floor(pgm)
    if floor is None:
        return False
    local = _rotate(np.array([[x - origin_x, y - origin_y]]), -origin_yaw)[0] / resolution
    column, row = math.floor(local[0]), len(floor) - 1 - math.floor(local[1])
    if not (0 <= row < floor.shape[0] and 0 <= column < floor.shape[1]):
        return False
    bordered = cv2.copyMakeBorder(floor, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
    to_wall = cv2.distanceTransform(bordered, cv2.DIST_L2, 5)[row + 1, column + 1] * resolution
    return bool(to_wall >= ROBOT_RADIUS)
