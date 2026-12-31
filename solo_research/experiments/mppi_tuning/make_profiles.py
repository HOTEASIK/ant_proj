"""고른 묶음을 실물에서 쓸 yaml로 만든다.

  /usr/bin/python3 make_profiles.py          기본 설정(real/nav2_mppi.yaml)과 base.yaml
  /usr/bin/python3 make_profiles.py tune     위에 더해, 분석이 고른 용도별 yaml
"""
import copy
import json
import os
import sys

import yaml

import analyze_tuning as study
import tune_session

HERE = study.HERE
REAL = os.path.join(HERE, 'real')


def base_file():
    """본선에서 쓴 설정에서 MPPI만 남기고, 정지 잠금을 거치도록 바꾼다."""
    with open(os.path.join(tune_session.STUDY, 'params', 'nav2.yaml'), encoding='utf8') as page:
        d = yaml.safe_load(page)
    for unused in ('docking_server', 'waypoint_follower', 'smoother_server', 'lifecycle_manager_navigation'):
        d.pop(unused, None)
    control = d['controller_server']['ros__parameters']
    mppi = dict(control[tune_session.PLUGIN], open_loop=False)
    for name in control.pop('controller_plugins'):
        control.pop(name)
    control.update(controller_plugins=['FollowPath'], FollowPath=mppi)
    d['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] = 'cmd_vel_checked'     # 정지 잠금을 반드시 거친다
    d['velocity_smoother']['ros__parameters']['min_velocity'] = [0.0, 0.0, -1.0]           # 후진하지 않는다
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
    with open(os.path.join(REAL, 'nav2_mppi.yaml'), 'w', encoding='utf8') as page:
        page.write('# make_profiles.py가 만든다. 직접 고치지 않는다. MPPI 값을 바꾸려면 profiles/의 파일을 쓴다\n')
        yaml.safe_dump(d, page, allow_unicode=True, width=200)
    depth_file(d)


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
        yaml.safe_dump(d, page, allow_unicode=True, width=200)
    with open(os.path.join(REAL, 'no_backup.xml'), encoding='utf8') as page:
        tree = page.read()
    # 복구할 때 지도를 비우되 로봇 둘레 1 m(한 변 2 m)는 남긴다. 통째로 비우면 바로 앞 물체가 사라진 채로 달린다
    assert tree.count('<ClearEntireCostmap ') == tree.count('clear_entirely_') == 4
    tree = tree.replace('<ClearEntireCostmap ', '<ClearCostmapExceptRegion reset_distance="2.0" ').replace('clear_entirely_', 'clear_except_')
    with open(os.path.join(REAL, 'no_backup_depth.xml'), 'w', encoding='utf8') as page:
        page.write(tree)


def profile(name, title, set_name, note):
    """네 값을 모두 적는다. 앞에 쓰던 프로필의 값이 남지 않게 하기 위해서다."""
    values = tune_session.full_set(set_name, tune_session.load_sets(), tune_session.base_values())
    nested = {}
    for key, value in values.items():
        *group, last = key.split('.')
        (nested.setdefault(group[0], {}) if group else nested)[last] = value
    with open(os.path.join(REAL, 'profiles', name + '.yaml'), 'w', encoding='utf8') as page:
        page.write(f'# {title} (조정 묶음 {set_name})\n# {note}\n# 시뮬레이션에서 고른 값이다. 실물에서는 아직 확인하지 않았다\n')
        yaml.safe_dump({'/**': {'ros__parameters': {'FollowPath': nested}}}, page, allow_unicode=True)
    print(f'{name}.yaml ← {set_name}: {values}')


def main():
    os.makedirs(os.path.join(REAL, 'profiles'), exist_ok=True)
    base_file()
    profile('base', '지금 설정', 'base', '본선 1위 설정 그대로. 새 설정이 이상하면 여기로 돌아온다')
    profile('robot', '실물 반응에 맞춘 최적', 'open_g', '--speed 50이면 0.15 m/s, 회전 0.5 rad/s로 시험한 slow_open_g와 같다. 근거는 README의 실물에 맞춘 재조정')
    if len(sys.argv) > 1:
        with open(os.path.join(HERE, 'result', sys.argv[1] + '_choice.json'), encoding='utf8') as page:
            choice = json.load(page)
        for case, set_name in choice['pick'].items():
            profile(case, study.CASES[case][0], set_name, f"점수 {choice['score'][case][set_name]:+.2f} (base {choice['score'][case]['base']:+.2f}). 기준은 고르는_기준.md")


if __name__ == '__main__':
    main()
