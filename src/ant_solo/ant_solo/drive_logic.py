"""주행의 순서 (A2, A2-1). 도면 '로직 요약.drawio'의 순서를 그대로 옮겼다.

왜 yield를 쓰나?
  수업 예제처럼 sleep이나 while로 기다리면, 기다리는 동안 정지나 취소를 받지 못한다.
  yield는 '여기까지 하고 잠깐 돌려줌'이라는 뜻이다. drive.py가 0.05초마다 다음 yield까지
  진행하므로, 기다리는 중에도 언제든 멈출 수 있다.
  yield from은 다른 순서를 불러 그 결과를 받는다는 뜻이다.

r은 로봇이다. 실제 로봇(drive.py)이나 시험용 가짜 로봇(test/fake_robot.py)이 들어온다.
"""
import math

from .depart_check import depart_check
from .localize_check import localize_check
from .obstacle import MOVING, PASSABLE
from .path_core import wrap
from .report_stop import report_stop
from .wait_clear import wait_clear

GOAL_SETTLE_S = 2.0   # 경로가 끝난 뒤 목표에 맞춰지기를 기다리는 시간
MOVED_M = 0.05        # 이만큼 움직였으면 '가고 있다'고 본다
MOVED_RAD = 0.1


class Since:
    """조건이 언제부터 이어졌는지 센다."""

    def __init__(self, r):
        self.r = r
        self.start = None

    def update(self, condition):
        """조건이 맞으면 처음 맞은 시각을 지키고, 안 맞으면 지운다."""
        if not condition:
            self.start = None
        elif self.start is None:
            self.start = self.r.now()

    def held(self, seconds):
        """seconds초 넘게 이어졌는가"""
        return self.start is not None and self.r.now() - self.start >= seconds


def wait(r, seconds):
    """seconds초 기다린다."""
    start_time = r.now()
    while r.now() - start_time < seconds:
        yield


def request(r, goal, group, obs=None, check=False, remaining=0.0):
    """관제에 경로를 요청하고 답을 기다린다. 돌려주는 값: Plan 또는 None

    obs:   피해야 할 장애물
    check: True면 길이 있는지만 묻는다. 달리지는 않는다
    """
    if not check:
        r.state('경로 요청')

    # 같은 물체를 다시 알리면 관제가 기억하는 시간(30초)이 끝나지 않는다. 새 물체만 알린다
    new_obs = obs
    if check or obs is r.sent_obs:
        new_obs = None
    if new_obs is not None:
        r.sent_obs = new_obs

    request_id = r.request_plan(goal, group, new_obs, check, remaining)
    start_time = r.now()
    while r.now() - start_time < r.p.plan_reply_timeout_s:
        answer = r.reply(request_id)
        if answer is not None:
            r.plan_reason = answer.reason
            # 출발 시각이 이미 지난 경로는 쓰지 않는다
            usable = answer.ok and (check or answer.start >= r.now())
            return answer if usable else None
        yield

    r.plan_reason = 'PLAN_TIMEOUT'
    return None


def follow(r, plan, goal, resume=False):
    """경로를 따라간다. 돌려주는 값: (결과, 장애물)

    resume: 멈췄던 경로를 이어서 갈 때 True
    결과:
      ARRIVED   도착               LOCKED    정지 잠금
      LOST      위치를 잃음         OFF_PATH  경로를 벗어남
      DETOUR    옆으로 지날 수 있음   BLOCKED   막힘
      SHORT     경로는 끝났는데 목표에 조금 못 미침
    """
    p = r.p
    if not resume:
        r.bumper_reflex()   # 부딪히면 기체가 스스로 물러나게 한다
        r.ack(plan)         # 관제에 경로를 받았다고 알린다
        r.track(plan)       # tracker에 경로를 준다
        r.state('출발 대기')

    lost = Since(r)
    off_path = Since(r)
    late = Since(r)
    finished = Since(r)
    moved_time = r.now()    # 마지막으로 움직인 시각과 자세
    moved_pose = r.pose()

    while True:
        r.plan = plan
        pose = r.pose()
        status = r.track_status()
        r.progress(status)

        # 1) 잠겼는가
        if r.locked is not False:
            r.pause()
            return 'LOCKED', None

        # 2) 위치를 잃었는가
        lost.update(r.match_low_for(p.loc_match_min) >= p.loc_match_time_s)
        if pose is None or lost.start is not None:
            r.pause()
            return 'LOST', None

        # 3) 카메라가 끊겼는가. 안 보이는 채로 달리지 않는다
        if not r.cloud_fresh():
            r.pause()
            r.state('막힘', 'SENSOR_LOST')
            yield
            continue

        # 4) 경로 위에 장애물이 있는가. 아직 확실하지 않으면(sure=False) 천천히 가며 더 본다
        obs = r.obstacle(plan)
        if obs is not None and (obs.sure or obs.kind == MOVING):
            r.pause()
            return ('DETOUR' if obs.kind == PASSABLE else 'BLOCKED'), obs

        # 5) 관제가 새 경로를 보냈는가
        new_plan = r.pushed_plan()
        if new_plan is not None:
            plan = new_plan
            r.ack(plan)
            r.track(plan)
            yield
            continue

        # 6) 관제가 막고 있거나 아직 출발 시각이 아닌가
        if r.hold or r.now() < plan.start:
            r.run(0.0)
            r.state('관제 대기' if r.hold else '출발 대기')
            moved_time, moved_pose = r.now(), pose
            yield
            continue

        # 7) 경로를 벗어났거나 뒤처졌는가
        e_x, e_y, e_yaw = (status.e_x, status.e_y, status.e_yaw) if status else (0.0, 0.0, 0.0)
        off_path.update(abs(e_y) > p.cross_err_max_m or abs(e_yaw) > math.radians(p.yaw_err_max_deg))
        if off_path.held(p.err_hold_s):
            r.pause()
            return 'OFF_PATH', None
        late.update(abs(e_y) > p.cross_err_warn_m or e_x < -p.along_err_warn_m)
        slow = late.held(p.err_hold_s)

        # 8) 도착했는가
        path_done = bool(status and status.finished)
        if path_done and at_goal(pose, goal, p):
            r.pause()
            return 'ARRIVED', None
        finished.update(path_done)
        if finished.held(GOAL_SETTLE_S):
            r.pause()
            return 'SHORT', None

        # 9) 가라고 했는데 움직이지 않는가
        #    충돌 방지가 막고 있다면, 카메라가 못 보는 가까운 물체가 있다는 뜻이다
        if has_moved(pose, moved_pose):
            moved_time, moved_pose = r.now(), pose
        if not path_done and r.now() - moved_time > 2 * p.obstacle_wait_s:
            r.pause()
            return 'BLOCKED', r.ahead_obstacle()

        # 10) 아무 문제가 없으면 달린다
        careful = slow or obs is not None
        r.run(p.slow_ratio if careful else 1.0)
        r.state('주행 중', 'LATE' if slow else '')
        r.save_safe_point(pose)
        yield


def at_goal(pose, goal, p):
    """목표에 충분히 가까운가 (5 cm, 5°)"""
    near = math.dist(pose[:2], goal[:2]) <= p.plan_goal_tol_m
    aligned = abs(wrap(pose[2] - goal[2])) <= math.radians(p.plan_goal_tol_deg)
    return near and aligned


def has_moved(pose, before):
    """before보다 눈에 띄게 움직였는가. 전의 자세를 모르면 움직인 것으로 본다."""
    if before is None:
        return True
    return math.dist(pose[:2], before[:2]) > MOVED_M or abs(wrap(pose[2] - before[2])) > MOVED_RAD


def call_human(r, reason):
    """멈춰 두고 관제 화면으로 사람을 부른 뒤, 주행을 실패로 끝낸다."""
    report_stop(r, '사람 호출', reason)
    return False, reason


def turn_back(r, goal, group, obs):
    """A2-1. 막히면 안전지대로 돌아가 기다린다. 돌려주는 값: (다시 시도할 것인가, 이유)

    후진하지 않으므로, 막힌 길에 서 있지 않고 넓은 자리로 돌아간다.
    """
    p = r.p
    r.blocked_count += 1
    report_stop(r, '막힘', 'BLOCKED', (obs.x, obs.y))

    def is_open(target):
        """target까지 가는 길이 있는지 관제에 묻는다."""
        answer = yield from request(r, target, group, check=True)
        return answer is not None

    isolated_since = None           # 앞뒤가 모두 막힌 시각
    go_back = r.can_rotate()        # 돌아가려면 먼저 제자리에서 돌아야 한다

    while True:
        if go_back:
            # 안전지대로 가는 경로를 받아 따라간다
            home = r.safe_point()
            plan = yield from request(r, home, group, obs)
            result = 'NO_PLAN'
            if plan is not None:
                result, new_obs = yield from follow(r, plan, home)
                obs = new_obs or obs

            if result == 'LOCKED':
                return False, 'STOP_CMD'
            if result == 'LOST':
                return False, 'LOST'
            if result in ('ARRIVED', 'SHORT'):
                break               # 안전지대에 왔다

            # 돌아가는 길도 막혔다. 잠깐 기다린 뒤 어느 쪽이 열렸는지 본다
            report_stop(r, '막힘', 'BLOCKED', (obs.x, obs.y))
            yield from wait(r, p.obstacle_wait_s)
            back_open = yield from is_open(r.safe_point())
            if back_open and r.can_rotate() and result != 'NO_PLAN':
                continue
            if (yield from is_open(goal)):
                break

        # 고립: 앞뒤가 모두 막혔다. 제자리에서 30초마다 다시 확인한다
        if isolated_since is None:
            isolated_since = r.now()
        report_stop(r, '고립', 'BLOCKED', (obs.x, obs.y))
        yield from wait(r, p.isolated_check_s)

        if r.locked is not False:
            return False, 'STOP_CMD'
        if (yield from is_open(goal)):
            break
        go_back = r.can_rotate() and (yield from is_open(r.safe_point()))
        if go_back:
            continue

        # 너무 오래 갇혔거나 배터리가 부족하면 사람을 부른다
        too_long = r.now() - isolated_since >= p.isolated_timeout_s
        low_battery = r.battery is None or r.battery < p.battery_min(0.0)
        if too_long or low_battery:
            return call_human(r, 'ISOLATED')

    # 세 번 막히면 그만둔다
    if r.blocked_count >= p.max_blocked_count:
        return False, 'BLOCKED'

    report_stop(r, '재시도 대기', 'BLOCKED')
    yield from wait(r, p.retry_wait_s)
    return True, ''


def drive(r, goal, group=()):
    """A2. 목표까지 간다. 돌려주는 값: (성공, 이유)

    group: 함께 달리는 로봇 이름. 혼자면 비어 있다
    """
    p = r.p
    alone = len(group) <= 1
    r.blocked_count = 0
    r.sent_obs = None
    r.start_safe_points()

    # 출발해도 되는지 확인한다
    r.state('출발 확인')
    ok, reason = yield from depart_check(r, goal=goal, group=group)
    if not ok:
        r.state('대기', reason)
        return False, reason

    plan = None         # 지금 따라가는 경로
    obs = None          # 지금 피하려는 장애물
    resume = False      # 멈췄던 경로를 이어서 갈 것인가
    fix_count = 0       # 목표에 다시 맞춘 횟수

    while True:
        # ----- 경로가 없으면 받는다 -----
        if plan is None:
            plan = yield from request(r, goal, group, obs)
            resume = False
            if plan is None and obs is None:
                r.pause()
                return False, r.plan_reason

        # ----- 따라간다 -----
        if plan is not None:
            result, new_obs = yield from follow(r, plan, goal, resume)
            obs = new_obs or obs
        else:
            result = 'BLOCKED'  # 돌아갈 길을 못 받았으면 막힌 것으로 다룬다

        # ----- 결과에 따라 다음 일을 정한다 -----
        if result == 'ARRIVED':
            r.state('대기', 'ARRIVED')
            return True, 'ARRIVED'

        if result == 'LOCKED':
            return False, 'STOP_CMD'

        if result == 'SHORT':
            # 짧은 경로를 다시 받아 목표에 맞춘다
            fix_count += 1
            if fix_count > p.goal_fix_max:
                r.state('대기', 'GOAL_MISSED')
                return False, 'GOAL_MISSED'
            plan = None
            obs = None
            continue

        if result == 'LOST':
            report_stop(r, '위치 잃음', 'LOST')
            found = False
            if alone:
                found, _ = yield from localize_check(r)
            if not found:
                return call_human(r, 'LOST')
            plan = None
            continue

        if result == 'OFF_PATH':
            report_stop(r, '경로 이탈', 'OFF_PATH')
            if not alone:
                return call_human(r, 'OFF_PATH')
            plan = None         # 지금 자리에서 경로를 새로 받는다
            continue

        if result == 'DETOUR':
            plan = None         # 장애물을 피하는 경로를 새로 받는다
            continue

        # ----- 여기부터는 BLOCKED -----
        if not alone:
            # 함께 달리면 막힌 쪽만 풀지 않고 관제가 다시 계산한다
            report_stop(r, '막힘', 'BLOCKED', (obs.x, obs.y))
            r.blocked_count += 1
            if r.blocked_count >= p.max_blocked_count:
                return call_human(r, 'BLOCKED')
            plan = None
            continue

        if plan is not None:
            # 먼저 비키기를 기다린다
            report_stop(r, '막힘', 'OBSTACLE', (obs.x, obs.y))
            clear, _ = yield from wait_clear(r, r.path_ahead(plan), (obs.x, obs.y))
            if clear:
                resume = True   # 가던 경로를 이어서 간다
                obs = None
                continue

            # 안 비키면 돌아가는 길을 묻는다
            status = r.track_status()
            left = plan.remaining(status.t if status else 0.0)
            new_plan = yield from request(r, goal, group, obs, remaining=left)
            if new_plan is not None:
                plan = new_plan
                resume = False
                continue

        # 돌아가는 길도 없으면 안전지대로 간다
        again, reason = yield from turn_back(r, goal, group, obs)
        if not again:
            r.pause()
            # '사람 호출' 상태는 지우지 않는다. 화면에 계속 보여야 한다
            keep = r.last_state if r.last_state == '사람 호출' else '대기'
            r.state(keep, reason)
            return False, reason
        plan = None
        obs = None              # 30초가 지나 관제도 막힌 곳을 잊었다
