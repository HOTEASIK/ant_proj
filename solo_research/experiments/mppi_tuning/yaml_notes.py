"""make_profiles.py가 만드는 yaml에 한국어 설명을 붙인다. 값은 바꾸지 않는다.

yaml 파일은 생성기가 덮어쓰므로, 설명을 고치려면 yaml이 아니라 이 파일의 표를 고친다.
표의 열쇠는 yaml 안의 경로 끝부분이다. 여러 개가 맞으면 가장 긴 것을 쓴다.
"""
import re

COLUMN = 46             # 줄 끝 설명을 맞추는 칸

# 줄 위에 붙이는 설명 (묶음의 소개)
ABOVE = {
    'behavior_server': '복구 동작. 길이 막혔을 때 행동 트리(no_backup*.xml)가 부른다. 뒤쪽을 볼 센서가 없어 후진은 뺐다',
    'bt_navigator': '목표(navigate_to_pose)를 받아 "경로 계산 → 따라가기 → 막히면 복구"의 순서를 지휘한다',
    'collision_monitor': '충돌 방지. MPPI와 따로 센서를 직접 보고, 부딪히기 전에 속도를 줄인다. cmd_vel_smoothed → cmd_vel_checked',
    'FootprintApproach': 'LiDAR로 보는 충돌 감시. 지금 속도로 가면 몇 초 뒤 닿는지 계산해, 정한 시간보다 짧으면 그만큼 느리게 한다',
    'DepthApproach': '깊이 카메라로 보는 충돌 감시. LiDAR(높이 약 19 cm)가 못 보는 낮은 물체용. 가까이는 안 보여서 더 일찍 반응한다',
    'collision_monitor.ros__parameters.scan': '센서 1: LiDAR',
    'collision_monitor.ros__parameters.cloud': '센서 2: 깊이 카메라 점 (ant_obstacle_cloud의 cloud_split이 보냄)',
    'controller_server': '경로를 따라가는 속도를 만든다. 초당 20번, MPPI 사용. 결과는 cmd_vel_nav로 나간다',
    'FollowPath': 'MPPI: 무작위 궤적 2,000개를 미리 굴려 보고, 아래 Critic들이 벌점을 매겨, 벌점이 낮은 것에 무게를 두고 평균한다.\n여기 값은 처음 값이다. drive.py가 출발 전에 profiles/의 값으로 일부를 덮어쓴다',
    # 'AckermannConstraints': '자동차형 로봇용. DiffDrive에서는 쓰지 않는다',
    'ConstraintCritic': '벌점: 속도 한계를 넘는 궤적',
    'CostCritic': '벌점: 장애물에 가깝거나 부딪히는 궤적. 비용 지도의 값을 읽는다',
    'GoalAngleCritic': '벌점: 도착 방향과 다른 궤적. 목표 가까이에서만 켜진다',
    'GoalCritic': '벌점: 목표에서 먼 궤적. 목표 가까이에서만 켜진다',
    'PathAlignCritic': '벌점: 경로에서 옆으로 벗어난 궤적',
    'PathAngleCritic': '벌점: 경로가 있는 쪽을 보지 않는 궤적',
    'PathFollowCritic': '벌점: 경로를 따라 앞으로 나아가지 않는 궤적. 로봇을 앞으로 끄는 힘이다',
    'PreferForwardCritic': '벌점: 뒤로 가는 궤적',
    # 'TrajectoryVisualizer': 'RViz에 궤적을 그릴 때의 간격. 아래 visualize가 false라 지금은 쓰지 않는다',
    'general_goal_checker': '도착 판정. 거리와 방향이 모두 들어와야 한다',
    'progress_checker': '갇혔는지 판정. 정한 시간 안에 정한 거리를 못 가면 실패로 보고 복구로 넘어간다',
    'global_costmap': '전역 비용 지도: 경기장 전체. 큰 길(경로)을 계산할 때 쓴다',
    'local_costmap': '지역 비용 지도: 로봇 둘레 3 × 3 m. MPPI가 눈앞의 장애물을 피할 때 쓴다',
    'static_layer': '층 1: 저장된 지도의 벽',
    'obstacle_layer': '층 2: 센서로 본 물체. 높이를 층으로 나누는 VoxelLayer는 쓰지 않는다 (실물에서 유령 장애물이 남았다)',
    'obstacle_layer.scan': 'LiDAR 한 줄기가 물체를 표시하고, 지나간 자리는 지운다',
    'depth_mark': '장애물 점. 표시만 한다',
    'depth_clear': '바닥과 먼 점까지 든 점. 카메라에서 그 점까지는 비었다는 뜻이라 지우는 데만 쓴다',
    'inflation_layer': '층 3: 물체 둘레에 비용을 둘러 떨어져 다니게 한다',
    'planner_server': '지도에서 목표까지의 큰 길을 계산한다. 행동 트리가 1초마다 다시 부른다',
    'GridBased': 'NavFn: 비용이 가장 적은 길을 찾는다',
    'velocity_smoother': '속도 제한. 급출발과 급정지를 막는다. cmd_vel_nav → cmd_vel_smoothed.\n목록의 순서는 [앞뒤 m/s, 옆 m/s, 회전 rad/s]이다',
    '/**': '이름이 무엇이든 모든 노드에 맞는다. drive.py는 FollowPath 아래 값만 읽어 controller_server에 넣는다',
}

# 줄 끝에 붙이는 설명 (값 하나)
SIDE = {
    # 여러 노드에 함께 나오는 것
    'enable_stamped_cmd_vel': '속도를 시각이 붙은 TwistStamped로 주고받는다 (로봇이 이 형식을 쓴다)',
    'robot_base_frame': '로봇 중심 좌표계',
    'global_frame': '이 노드가 계산할 때 쓰는 기준 좌표계',
    'transform_tolerance': '좌표 변환(tf)이 이만큼 늦어도 쓴다 (초)',
    'odom_topic': '바퀴로 잰 위치와 속도',
    'behavior_server.ros__parameters.behavior_plugins': '쓸 수 있는 복구 동작: 돌기, 기다리기',
    'cycle_frequency': '복구 동작의 명령 주기 (Hz)',
    'max_rotational_vel': '제자리 돌기의 최고 속도 (rad/s)',
    'min_rotational_vel': '제자리 돌기의 최저 속도 (rad/s)',
    'rotational_acc_lim': '제자리 돌기의 가속 한계 (rad/s²)',
    'simulate_ahead_time': '이만큼 앞까지 미리 돌려 보고 부딪히면 멈춘다 (초)',
    # 행동 트리
    'action_server_result_timeout': '끝난 목표의 결과를 보관하는 시간 (초)',
    'bt_loop_duration': '행동 트리를 도는 주기 (ms)',
    'default_nav_to_pose_bt_xml': '비워 둔다. mppi.launch.py가 no_backup*.xml의 위치를 넣는다',
    'default_server_timeout': '다른 노드에 보낸 요청의 답을 기다리는 시간 (ms)',
    'wait_for_service_timeout': '켤 때 다른 노드의 서비스를 기다리는 시간 (ms)',
    'error_code_names': '행동 트리가 실패 원인을 적어 두는 칸의 이름',
    'navigators': '받는 일의 종류. 목표 하나로 가기만 쓴다',
    # 충돌 방지
    'action_type': 'approach: 닿기까지 남은 시간을 지키도록 속도를 줄인다',
    'footprint_topic': '로봇의 지금 외곽선을 받는 토픽',
    'FootprintApproach.min_points': '점이 이 개수 이상 닿아야 물체로 본다 (헛점 거르기)',
    'DepthApproach.min_points': '점이 이 개수 이상 닿아야 물체로 본다 (헛점 거르기)',
    'simulation_time_step': '앞일을 계산하는 시간 간격 (초)',
    'FootprintApproach.time_before_collision': '부딪히기 이 시간 전부터 느려진다 (초)',
    'DepthApproach.time_before_collision': '부딪히기 이 시간 전부터 느려진다 (초). launch의 depth_time으로 바꾼다.\n카메라는 0.74 m부터 보므로 0.15 m/s에서는 3.7초보다 길어야 한다',
    'FootprintApproach.sources_names': '이 감시가 보는 센서',
    'DepthApproach.sources_names': '이 감시가 보는 센서',
    'base_shift_correction': '센서를 잰 뒤 로봇이 움직인 만큼 점을 옮긴다. 정확한 대신 odom을 기다려 명령이 늦어진다 (실물 52~142 ms)',
    'cmd_vel_in_topic': '받는 속도',
    'cmd_vel_out_topic': '내보내는 속도. 바퀴가 아니라 정지 잠금(safety_lock)으로 간다',
    'collision_monitor.ros__parameters.observation_sources': '쓰는 센서. drive.py의 "설정:" 줄에서 확인한다',
    'polygons': '켜 둘 감시 목록',
    # 'collision_monitor.ros__parameters.scan.max_height': 'LiDAR(scan)에서는 쓰이지 않는다',
    # 'collision_monitor.ros__parameters.scan.min_height': 'LiDAR(scan)에서는 쓰이지 않는다',
    'collision_monitor.ros__parameters.cloud.max_height': '바닥에서 이 높이까지의 점만 본다 (m)',
    'collision_monitor.ros__parameters.cloud.min_height': '이보다 낮은 점은 바닥으로 보고 버린다 (m)',
    'source_timeout': '센서가 이만큼 끊기면 멈춘다 (초)',
    'stop_pub_timeout': '멈춘 뒤 0을 계속 보내는 시간 (초)',
    'state_topic': '지금 속도를 줄이는 중인지 알리는 토픽',
    # MPPI의 벌점
    'cost_weight': '벌점의 무게. 클수록 이 기준을 중요하게 본다',
    'cost_power': '벌점에 거듭제곱할 수. 1이면 그대로',
    'collision_cost': '부딪히는 궤적의 벌점. 사실상 고르지 않게 한다',
    'consider_footprint': 'false: 로봇을 원으로 보고 중심의 비용만 읽는다 (빠르다)',
    'critical_cost': '벽에 닿기 직전인 궤적의 벌점',
    'near_collision_cost': '비용 지도의 값이 이 이상이면 닿기 직전으로 본다 (최대 254)',
    'near_goal_distance': '목표에서 이 거리 안이면 장애물을 멀리하려는 벌점을 줄인다 (m). 벽 옆 목표에도 가기 위해서다',
    'trajectory_point_step': '궤적의 점을 몇 개마다 하나씩 검사하나',
    'GoalAngleCritic.threshold_to_consider': '목표에서 이 거리 안에서만 켠다 (m). 0.5는 28 cm 앞에서 등지고 멈춘 일이 있어 robot 프로필은 0.25',
    'GoalCritic.threshold_to_consider': '목표에서 이 거리 안에서만 켠다 (m)',
    'PathAlignCritic.threshold_to_consider': '목표에서 이 거리 안이면 끈다 (m)',
    'PathAngleCritic.threshold_to_consider': '목표에서 이 거리 안이면 끈다 (m)',
    'PathFollowCritic.threshold_to_consider': '목표에서 이 거리 안이면 끄고 GoalCritic에 넘긴다 (m)',
    'PreferForwardCritic.threshold_to_consider': '목표에서 이 거리 안이면 끈다 (m)',
    'max_path_occupancy_ratio': '경로의 이 비율보다 많이 막혔으면 끈다. 막힌 경로에 붙지 않고 피하게 한다',
    'PathAlignCritic.offset_from_furthest': '경로 점을 이 개수만큼 앞까지 내다볼 때만 켜진다.\n점 간격 0.025 m, 2.8초 앞을 보므로 0.15 m/s에서는 약 17개라 꺼져 있을 가능성이 크다 [계산]',
    'use_path_orientations': 'false: 경로 점의 방향은 보지 않고 위치만 본다',
    'max_angle_to_furthest': '경로 쪽과 이 각도보다 더 틀어졌을 때 켜진다 (rad)',
    'PathAngleCritic.mode': '0: 앞으로 가는 것을 선호',
    'PathAngleCritic.offset_from_furthest': '가장 멀리 닿은 점보다 이만큼 더 앞의 점을 바라보게 한다',
    'PathFollowCritic.offset_from_furthest': '가장 멀리 닿은 점보다 이만큼 더 앞의 점으로 끌어당긴다',
    # MPPI 본체
    'ax_max': '앞으로 가속 한계 (m/s²)',
    'ax_min': '감속 한계 (m/s²)',
    # 'ay_max': '옆 방향. 바퀴 두 개 로봇이라 쓰이지 않는다',
    # 'ay_min': '옆 방향. 쓰이지 않는다',
    'vy_max': '옆 방향. 지우지 않는다. 지우면 기본값 0.5가 들어가 속도 한계 벌점이 달라진다',
    # 'vy_std': '옆 방향. 쓰이지 않는다',
    'az_max': '회전 가속 한계 (rad/s²)',
    'batch_size': '한 번에 만들어 보는 궤적 수',
    'critics': '쓰는 벌점 목록. 각각의 값은 위에 있다',
    'gamma': '부드러움과 벌점 사이의 균형. 바꿀 일이 거의 없다 [공식]',
    'iteration_count': '한 번의 계산에서 되풀이하는 수. 1로 두고 궤적 수를 늘리는 편이 낫다 [공식]',
    'model_dt': '궤적의 시간 간격 (초). 제어 주기(20 Hz)와 같게 둔다',
    'motion_model': '바퀴 두 개로 굴러가는 로봇',
    'open_loop': 'true: 늦게 오는 odom 대신 마지막 명령에서 이어 계산한다. 헛도는 문제를 줄여 robot 프로필은 true',
    'prune_distance': '경로를 이 길이만큼만 잘라서 본다 (m)',
    'regenerate_noises': '매번 새 무작위 값으로 궤적을 만든다',
    'temperature': '작을수록 가장 좋은 궤적에 집중하고, 클수록 여러 궤적을 고르게 섞는다',
    'time_steps': '궤적의 점 수. 56 × 0.05초 = 2.8초 앞까지 본다',
    'visualize': 'RViz용 그림을 보내지 않는다 (부하를 줄인다)',
    'vx_max': '최고 속도 (m/s). drive.py --speed 50이면 절반인 0.15로 달린다',
    'vx_min': '0이라 후진하지 않는다',
    'vx_std': '속도를 무작위로 흔드는 폭 (m/s). 0.1에서는 0.16 m/s밖에 못 내 0.2로 올렸다 [시뮬레이션]',
    'wz_max': '최고 회전 속도 (rad/s)',
    'wz_std': '회전을 무작위로 흔드는 폭 (rad/s)',
    'controller_frequency': '속도를 새로 계산하는 주기 (Hz)',
    'failure_tolerance': '계산 실패가 이만큼 이어져야 실패로 본다 (초)',
    'stateful': '한 번 거리 안에 들어오면, 도는 동안 조금 벗어나도 다시 재지 않는다',
    'xy_goal_tolerance': '목표에서 이 거리 안이면 도착 (m)',
    'yaw_goal_tolerance': '방향이 이만큼 안이면 도착 (rad, 약 14도)',
    'min_theta_velocity_threshold': '이보다 느린 회전은 0으로 본다 (rad/s)',
    'min_x_velocity_threshold': '이보다 느린 속도는 0으로 본다 (m/s)',
    'min_y_velocity_threshold': '옆 방향. 이보다 느리면 0으로 본다 (m/s)',
    'movement_time_allowance': '이 시간 안에 (초)',
    'required_movement_radius': '이만큼은 움직여야 한다 (m)',
    'use_realtime_priority': '운영체제의 실시간 우선순위를 쓰지 않는다',
    # 비용 지도
    'always_send_full_costmap': '바뀐 곳만이 아니라 지도 전체를 보낸다',
    'footprint': '로봇 외곽. 반경 0.189 m인 팔각형 (m)',
    'cost_scaling_factor': '클수록 물체에서 멀어질 때 비용이 빨리 줄어든다',
    'inflation_radius': '물체에서 이 거리까지 비용을 준다 (m). launch의 inflation으로 두 지도를 함께 바꾼다. 0.38을 시험하는 중',
    'obstacle_layer.observation_sources': '쓰는 센서 이름. 각각의 값은 이 묶음 안에 있다',
    'clearing': '센서가 지나간 빈 자리를 지우는 데 쓰나',
    'marking': '물체를 표시하는 데 쓰나',
    'min_obstacle_height': '아주 낮게 둔다. 실물 odom의 높이가 변해도 장애물을 버리지 않기 위해서다 (m)',
    'max_obstacle_height': '이보다 높은 점은 버린다 (m)',
    'obstacle_max_range': '이 거리 안의 물체만 표시한다 (m)',
    'obstacle_min_range': '이보다 가까운 점은 표시하지 않는다 (m)',
    'raytrace_max_range': '이 거리까지만 지운다 (m)',
    'raytrace_min_range': '이보다 가까운 곳은 지우지 않는다 (m)',
    'depth_clear.raytrace_min_range': '이보다 가까운 곳은 지우지 않는다 (m). 카메라가 0.8 m 안을 못 봐서, 지우면 바로 앞 물체가 사라진다',
    'expected_update_rate': '점이 이만큼 끊기면 지도를 믿지 않아 주행이 멈춘다 (초)',
    'publish_frequency': '지도를 내보내는 주기 (Hz). RViz와 기록용',
    'update_frequency': '지도를 새로 계산하는 주기 (Hz)',
    'resolution': '한 칸의 크기 (m)',
    'map_subscribe_transient_local': '늦게 켜져도 마지막 지도를 받는다',
    'track_unknown_space': '모르는 곳을 빈 곳과 구분한다',
    'rolling_window': '로봇을 따라 지도가 움직인다',
    'local_costmap.ros__parameters.height': '세로 크기 (m)',
    'local_costmap.ros__parameters.width': '가로 크기 (m)',
    '_costmap.ros__parameters.plugins': '겹치는 순서. 위에서 아래로',
    # 경로 계산
    'allow_unknown': '모르는 곳도 지나갈 수 있다고 본다',
    'GridBased.tolerance': '목표에 못 가면 이 거리 안의 다른 점으로 간다 (m)',
    'use_astar': 'false: Dijkstra. 비교에서 A*보다 여유가 조금 커서 유지했다',
    # 속도 제한
    'deadband_velocity': '이보다 작은 속도는 0으로 보낸다',
    'feedback': 'OPEN_LOOP: odom이 아니라 마지막 명령을 기준으로 가속을 계산한다',
    'max_accel': '가속 한계 (m/s², rad/s²)',
    'max_decel': '감속 한계',
    'max_velocity': '최고 속도',
    'min_velocity': '최저 속도. 첫 값이 0이라 후진하지 않는다',
    # 'odom_duration': '속도를 평균 내는 시간 (초). CLOSED_LOOP일 때만 쓴다',
    'scale_velocities': '한 축이 한계에 걸려도 다른 축을 함께 줄이지 않는다',
    'smoothing_frequency': '명령을 내보내는 주기 (Hz)',
    'velocity_timeout': '명령이 이만큼 끊기면 멈춘다 (초)',
}


def find(table, path):
    """경로의 끝부분이 맞는 것 중 가장 긴 설명"""
    names = [key for key in table if path == key or path.endswith('.' + key) or (key.startswith('_') and path.endswith(key))]
    return table[max(names, key=len)] if names else None


def explain(text):
    """yaml 글 → 설명을 붙인 글. 이미 있는 주석은 그대로 둔다."""
    out, parents = [], []           # parents: [(들여쓰기, 이름)]
    for line in text.splitlines():
        m = re.match(r'( *)([^\s#\-][^:]*):( .*)?$', line)
        if not m:                   # 목록의 항목, 주석
            out.append(line)
            continue
        depth = len(m[1])
        while parents and parents[-1][0] >= depth:
            parents.pop()
        # 비용 지도는 이름이 두 번 겹친다 (local_costmap.local_costmap). 소개는 바깥 것에만 붙인다
        twice = bool(parents) and parents[-1][1] == m[2]
        parents.append((depth, m[2]))
        path = '.'.join(name for _, name in parents)
        above = find(ABOVE, path) if m[3] is None and not twice else None
        if above:
            if depth == 0:
                out.append('')
            out += [f'{m[1]}# {one}' for one in above.split('\n')]
        side = None if above else find(SIDE, path)
        if side and '\n' in side:    # 긴 설명은 줄 위에
            out += [f'{m[1]}# {one}' for one in side.split('\n')]
        elif side:
            line = f'{line:<{COLUMN}}  # {side}'
        out.append(line)
    return '\n'.join(out) + '\n'
