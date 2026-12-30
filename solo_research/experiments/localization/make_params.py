"""실험 A의 설정 파일을 만든다: Nav2(후진 복구 없음, 0.30 m/s, 0.5 m/s²), AMCL, SLAM Toolbox(지도 작성, 위치 추정), 월드 3개."""
import os, re, yaml
H = os.path.dirname(os.path.abspath(__file__)); L = os.path.expanduser('~/.cache/navstudyA')   # Nav2가 설정의 한글 경로를 깨뜨리므로 sim.sh가 만드는 영문 바로가기를 쓴다
T = os.path.expanduser('~/turtlebot4_ws/src/turtlebot4/turtlebot4_navigation/config/')
class D(yaml.SafeDumper): ignore_aliases = lambda s, d: True
save = lambda d, f: yaml.dump(d, open(f'{H}/params/{f}', 'w'), Dumper=D, allow_unicode=True)
os.makedirs(H + '/params', exist_ok=True)
V, A, W, AW = 0.30, 0.5, 1.0, 1.5
# 행동 트리에서 BackUp만 뺀다
x = open('/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml').read()
x, k = re.subn(r'\s*<BackUp [^>]*/>', '', x); assert k == 1; open(H + '/params/no_backup.xml', 'w').write(x)
d = yaml.safe_load(open(T + 'nav2.yaml'))
d['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = L + '/params/no_backup.xml'
d['controller_server']['ros__parameters']['FollowPath'].update(max_vel_x=V, max_speed_xy=V, acc_lim_x=A, decel_lim_x=-A, max_vel_theta=W, acc_lim_theta=AW, decel_lim_theta=-AW, debug_trajectory_details=False)
d['velocity_smoother']['ros__parameters'].update(max_velocity=[V, 0., W], min_velocity=[-V, 0., -W], max_accel=[A, 0., AW], max_decel=[-A, 0., -AW])
save(d, 'nav2.yaml')
save({'/**': {'ros__parameters': yaml.safe_load(open(T + 'localization.yaml'))['amcl']['ros__parameters']}}, 'amcl.yaml')
s = yaml.safe_load(open(T + 'slam.yaml'))['slam_toolbox']['ros__parameters']
s.update(map_frame='slam_map', map_name='slam_grid', scan_topic='scan', enable_interactive_mode=False)   # map은 map_server의 경기장 좌표, slam_map은 SLAM 좌표
save({'/**': {'ros__parameters': dict(s, mode='mapping')}}, 'slam_mapping.yaml')
save({'/**': {'ros__parameters': dict(s, mode='localization', map_file_name=L + '/map/arena', map_start_pose=[0., 0., 0.])}}, 'slam_loc.yaml')
R = dict(name='robot4', type='real', x=2.53, y=8.53, yaw=1.5708, camera=dict(width=32, height=32, hz=1))   # 카메라는 쓰지 않으므로 줄인다
P = [dict(name='robot3_parked', model='turtlebot4_parked', x=1.11, y=8.53, yaw=1.5708)]
save(dict(world='mdf_arena', objects=[], robots=[R]), 'scene_map.yaml')                # 지도 작성: 벽만 (AMCL 지도와 같은 조건)
save(dict(world='mdf_arena', objects=P, robots=[R]), 'scene_ok.yaml')
save(dict(world='mdf_arena', objects=P, robots=[dict(R, wheels=dict(separation=1.05, radius=1.03))]), 'scene_wheel.yaml')
