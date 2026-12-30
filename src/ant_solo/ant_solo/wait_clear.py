"""공통 5. 장애물이 비키기 기다리기."""
from .obstacle import not_wall, on_path, visible

EMPTY_HOLD_S = 0.5  # 이만큼 이어서 비어 있어야 비킨 것으로 본다


def wait_clear(r, path, where):
    """장애물이 비킬 때까지 obstacle_wait_s 동안 기다린다.

    path:  앞으로 갈 경로의 점들
    where: 막은 물체의 위치 (x, y)
    돌려주는 값: (비켰는가, 기다린 시간)
    """
    p = r.p
    start_time = r.now()
    empty_since = None  # 비어 있기 시작한 시각

    while r.now() - start_time < p.obstacle_wait_s:
        if is_empty(r, path, where):
            if empty_since is None:
                empty_since = r.now()
        else:
            empty_since = None  # 다시 막혔으면 처음부터 센다

        if empty_since is not None and r.now() - empty_since >= EMPTY_HOLD_S:
            return True, r.now() - start_time
        yield

    return False, r.now() - start_time


def is_empty(r, path, where):
    """막혔던 자리가 카메라에 보이고, 그 자리에 물체가 없는가"""
    p = r.p
    pose = r.pose()
    if not r.cloud_fresh() or pose is None:
        return False

    # 안 보이는 것은 비어 있는 것이 아니다 (카메라의 사각지대)
    if not visible(pose, where, p):
        return False

    points = not_wall(r.cloud, r.grid, p)
    return on_path(points, path, p).sum() < p.min_points
