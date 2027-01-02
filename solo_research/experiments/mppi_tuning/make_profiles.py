"""고른 묶음을 실물에서 쓸 yaml로 만든다.

  /usr/bin/python3 make_profiles.py          기본 설정(real/nav2_mppi.yaml)과 base.yaml
  /usr/bin/python3 make_profiles.py tune     위에 더해, 분석이 고른 용도별 yaml
"""
import copy
import json
import os
import sys

import yaml

# 흐름: 본선 설정(nav2_plugins/params/nav2.yaml) → base_file(실물용으로 고침) → depth_file(카메라 모드) → profile(값 묶음)
# ★ 만든 파일은 링크를 거쳐 src/ant_solo/mppi/에 들어간다. 손으로 고친 내용은 덮어쓴다
import analyze_tuning as study
import tune_session
from yaml_notes import explain

HERE = study.HERE
REAL = os.path.join(HERE, 'real')


def base_file():
    """본선에서 쓴 설정에서 MPPI만 남기고, 정지 잠금을 거치도록 바꾼다."""
    with open(os.path.join(tune_session.STUDY, 'params', 'nav2.yaml'), encoding='utf8') as page:
        # 실물에서 켜지 않는 노드의 설정을 뺀다
        d = yaml.safe_load(page)
    for unused in ('docking_server', 'waypoint_follower', 'smoother_server', 'lifecycle_manager_navigation'):
        d.pop(unused, None)
    control = d['controller_server']['ros__parameters']
    mppi = dict(control[tune_session.PLUGIN], open_loop=False)
    # 비교에 쓴 Controller를 모두 빼고 MPPI 하나만 FollowPath라는 이름으로 남긴다
    for name in control.pop('controller_plugins'):
        control.pop(name)
    control.update(controller_plugins=['FollowPath'], FollowPath=mppi)
    d['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] = 'cmd_vel_checked'     # 정지 잠금을 반드시 거친다
    d['velocity_smoother']['ros__parameters']['min_velocity'] = [0.0, 0.0, -1.0]           # 후진하지 않는다
    # 복구 동작은 돌기와 기다리기만 남긴다. 뒤쪽을 볼 센서가 없어 후진은 뺀다
    d['behavior_server']['ros__parameters'].update(behavior_plugins=['spin', 'wait'])
    for unused in ('backup', 'drive_on_heading', 'assisted_teleop'):
        d['behavior_server']['ros__parameters'].pop(unused)
    # 실물 odom은 높이가 계속 변한다 (2026-12-31 rosbag에서 14.6 → 21.6 cm). 높이를 층으로 나누는 VoxelLayer는
    # 다른 층에 찍힌 장애물을 지우지 못해 유령 장애물이 남는다. LiDAR는 한 높이만 재므로 층이 없는 ObstacleLayer를 쓴다
    near = d['local_costmap']['local_costmap']['ros__parameters']
    voxel = near.pop('voxel_layer')
    near['plugins'] = ['obstacle_layer' if name == 'voxel_layer' else name for name in near['plugins']]
    near['obstacle_layer'] = dict(plugin='nav2_costmap_2d::ObstacleLayer', enabled=True, observation_sources='scan', scan=dict(voxel['scan']))
    for layer in (near['obstacle_layer'], d['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']):
        layer['min_obstacle_height'] = layer['scan']['min_obstacle_height'] = -2.0          # 높이가 아래로 변해도 장애물을 버리지 않는다
    tree = d['bt_navigator']['ros__parameters']
    tree['navigators'] = ['navigate_to_pose']
    tree.pop('navigate_through_poses')
    tree['default_nav_to_pose_bt_xml'] = ''                                                 # 실행 파일이 채운다
    drop_unused(d)
    with open(os.path.join(REAL, 'nav2_mppi.yaml'), 'w', encoding='utf8') as page:
        page.write('# make_profiles.py가 만든다. 직접 고치지 않는다. MPPI 값을 바꾸려면 profiles/의 파일을 쓴다\n')
        page.write(explain(yaml.safe_dump(d, allow_unicode=True, width=200)))
    depth_file(d)


def drop_unused(d):
    """쓰이지 않는 값을 yaml에서 뺀다 (2027-01-02). 본선 설정에는 남아 있어서, 여기서 빼지 않으면 다시 생긴다."""
    mppi = d['controller_server']['ros__parameters']['FollowPath']
    for name in ('AckermannConstraints', 'TrajectoryVisualizer', 'ay_max', 'ay_min', 'vy_std'):
        mppi.pop(name)
    d['velocity_smoother']['ros__parameters'].pop('odom_duration')
    for name in ('max_height', 'min_height'):
        d['collision_monitor']['ros__parameters']['scan'].pop(name)
    # 뺀 값. 다시 쓰려면 아래 주석을 풀고, 위에서 그 이름을 뺀다. scan의 둘을 빼면 모두 Nav2 기본값과 같다 (1.3.14 소스에서 확인)
    # mppi['AckermannConstraints'] = dict(min_turning_r=0.2)                # 자동차형 로봇용
    # mppi['TrajectoryVisualizer'] = dict(time_step=3, trajectory_step=5)   # visualize가 true일 때 그리는 간격
    # mppi.update(ay_max=3.0, ay_min=-3.0, vy_std=0.2)                      # 옆으로 가는 로봇용
    # d['velocity_smoother']['ros__parameters']['odom_duration'] = 0.1      # feedback이 CLOSED_LOOP일 때
    # d['collision_monitor']['ros__parameters']['scan'].update(max_height=2.0, min_height=0.15)     # LiDAR(scan)는 읽지 않는다
    # ★ vy_max(0.0)는 빼지 않는다. 빼면 기본값 0.5가 들어가고, ConstraintCritic이 그것으로 속도 한계를 계산해 주행이 달라진다


def depth_file(d):
    """장애물을 깊이 카메라의 점으로 보는 설정. LiDAR는 충돌 감시에만 남긴다 (사용자 결정 2026-12-31)."""
    d = copy.deepcopy(d)
    height = dict(min_obstacle_height=-2.0, max_obstacle_height=2.0)
    # expected_update_rate: 점이 1초 넘게 끊기면 지도를 믿지 않아 주행이 멈춘다. 없으면 장애물이 없는 줄 알고 달린다
    common = dict(height, data_type='PointCloud2', expected_update_rate=1.0)
    layer = dict(height, plugin='nav2_costmap_2d::ObstacleLayer', enabled=True, observation_sources='depth_mark depth_clear',
                 depth_mark=dict(common, topic='obstacle_cloud', marking=True, clearing=False, obstacle_min_range=0.0, obstacle_max_range=2.5),
                 # 0.9 m 안은 지우지 않는다. 카메라가 0.8 m 안을 못 봐서 지우면 다시 나타나지 않는다
                 depth_clear=dict(common, topic='obstacle_clear_cloud', marking=False, clearing=True, raytrace_min_range=0.9, raytrace_max_range=3.0))
    for name in ('local_costmap', 'global_costmap'):
        d[name][name]['ros__parameters']['obstacle_layer'] = copy.deepcopy(layer)
    # 충돌 감시: LiDAR는 1.2초 전, 카메라는 4.5초 전부터 느려진다
    watch = d['collision_monitor']['ros__parameters']
    lidar = watch['FootprintApproach']
    watch.update(observation_sources=['scan', 'cloud'], polygons=['FootprintApproach', 'DepthApproach'],
                 cloud=dict(type='pointcloud', topic='obstacle_cloud', min_height=0.05, max_height=0.60, enabled=True),
                 # 카메라는 로봇 중심에서 0.74 m부터 본다. 0.15 m/s에서도 반응하려면 3.7초보다 길어야 한다
                 DepthApproach=dict(lidar, time_before_collision=4.5, min_points=4, sources_names=['cloud']))
    lidar['sources_names'] = ['scan']
    with open(os.path.join(REAL, 'nav2_mppi_depth.yaml'), 'w', encoding='utf8') as page:
        page.write('# make_profiles.py가 만든다. 직접 고치지 않는다. mppi.launch.py obstacles:=depth일 때 쓴다\n')
        yaml.Dumper.ignore_aliases = yaml.SafeDumper.ignore_aliases = lambda *_: True
        page.write(explain(yaml.safe_dump(d, allow_unicode=True, width=200)))
    # LiDAR용 행동 트리에서 지도 비우기만 바꿔 카메라용을 만든다
    with open(os.path.join(REAL, 'no_backup.xml'), encoding='utf8') as page:
        tree = page.read()
    # 복구할 때 지도를 비우되 로봇 둘레 1 m(한 변 2 m)는 남긴다. 통째로 비우면 바로 앞 물체가 사라진 채로 달린다
    assert tree.count('<ClearEntireCostmap ') == tree.count('clear_entirely_') == 4
    tree = tree.replace('<ClearEntireCostmap ', '<ClearCostmapExceptRegion reset_distance="2.0" ').replace('clear_entirely_', 'clear_except_')
    with open(os.path.join(REAL, 'no_backup_depth.xml'), 'w', encoding='utf8') as page:
        page.write(tree)


def profile(name, title, set_name, note, real='실물에서는 아직 확인하지 않았다'):
    """네 값을 모두 적는다. 앞에 쓰던 프로필의 값이 남지 않게 하기 위해서다."""
    values = tune_session.full_set(set_name, tune_session.load_sets(), tune_session.base_values())
    nested = {}
    # 'PathAlignCritic.cost_weight' 같은 이름을 yaml의 두 겹 구조로 바꾼다
    for key, value in values.items():
        *group, last = key.split('.')
        (nested.setdefault(group[0], {}) if group else nested)[last] = value
    with open(os.path.join(REAL, 'profiles', name + '.yaml'), 'w', encoding='utf8') as page:
        page.write(f'# {title} (조정 묶음 {set_name})\n# {note}\n# 시뮬레이션에서 고른 값이다. {real}\n')
        page.write(explain(yaml.safe_dump({'/**': {'ros__parameters': {'FollowPath': nested}}}, allow_unicode=True)))
    print(f'{name}.yaml ← {set_name}: {values}')


def main():
    os.makedirs(os.path.join(REAL, 'profiles'), exist_ok=True)
    base_file()
    profile('base', '지금 설정', 'base', '본선 1위 설정 그대로. 새 설정이 이상하면 여기로 돌아온다')
    profile('robot', '실물 반응에 맞춘 최적', 'open_g', '--speed 50이면 0.15 m/s, 회전 0.5 rad/s로 시험한 slow_open_g와 같다. 근거는 README의 실물에 맞춘 재조정',
            '실물은 LiDAR 모드 0.15 m/s로만 확인했다 (2027-01-02)')
    # 인자가 있으면 analyze_tuning.py가 고른 용도별 프로필도 만든다
    if len(sys.argv) > 1:
        with open(os.path.join(HERE, 'result', sys.argv[1] + '_choice.json'), encoding='utf8') as page:
            choice = json.load(page)
        for case, set_name in choice['pick'].items():
            profile(case, study.CASES[case][0], set_name, f"점수 {choice['score'][case][set_name]:+.2f} (base {choice['score'][case]['base']:+.2f}). 기준은 고르는_기준.md")


if __name__ == '__main__':
    main()
