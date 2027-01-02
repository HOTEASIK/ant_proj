"""비교할 플러그인을 모두 올린 Nav2 설정을 params/에 만든다. 후보와 값은 이 파일에서만 바꾼다.
사용: make_params.py"""
import copy, os, re, yaml
H = os.path.dirname(os.path.abspath(__file__)); L = os.path.expanduser('~/.cache/navstudyP')
T = os.path.expanduser('~/turtlebot4_ws/src/turtlebot4/turtlebot4_navigation/config/')
# Smac Lattice가 쓰는 움직임 모음. 두 바퀴 로봇용
SMAC = '/opt/ros/jazzy/share/nav2_smac_planner/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json'
V, A, W, AW = 0.30, 0.5, 1.0, 1.5                      # 모든 Controller에 같은 한도 (m/s, m/s², rad/s, rad/s²)

PLANNERS = {
    'NavFnDijkstra': dict(plugin='nav2_navfn_planner::NavfnPlanner', use_astar=False, tolerance=0.5, allow_unknown=True),
    'NavFnAstar': dict(plugin='nav2_navfn_planner::NavfnPlanner', use_astar=True, tolerance=0.5, allow_unknown=True),
    'Smac2D': dict(plugin='nav2_smac_planner::SmacPlanner2D'),
    'ThetaStar': dict(plugin='nav2_theta_star_planner::ThetaStarPlanner'),
    'SmacHybrid': dict(plugin='nav2_smac_planner::SmacPlannerHybrid', motion_model_for_search='DUBIN', minimum_turning_radius=0.20),
    'SmacLattice': dict(plugin='nav2_smac_planner::SmacPlannerLattice', lattice_filepath=SMAC, allow_reverse_expansion=False),
}
# MPPI 조정 후보 4개 (2² 요인): vx_std × MPPI 안의 가감속 한도
MPPI_TUNE = {'MPPI_s1a5': (0.1, 0.5), 'MPPI_s2a5': (0.2, 0.5), 'MPPI_s1a30': (0.1, 3.0), 'MPPI_s2a30': (0.2, 3.0)}


# 비교할 Controller들. 속도와 가감속 한도를 모두 같게 맞춘다
def controllers(dwb, mppi):
    dwb = dict(dwb, max_vel_x=V, max_speed_xy=V, acc_lim_x=A, decel_lim_x=-A, max_vel_theta=W, acc_lim_theta=AW,
               decel_lim_theta=-AW, debug_trajectory_details=False)
    out = dict(DWB=dwb)
    for name, (std, ax) in MPPI_TUNE.items():
        out[name] = dict(copy.deepcopy(mppi), vx_max=V, vx_min=0.0, vy_max=0.0, wz_max=W, ax_max=ax, ax_min=-ax, az_max=max(AW, ax),
                         vx_std=std, visualize=False)
    out['RPP'] = dict(plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController', desired_linear_vel=V,
                      lookahead_dist=0.6, use_rotate_to_heading=True, rotate_to_heading_angular_vel=W, max_angular_accel=AW,
                      use_collision_detection=True, max_allowed_time_to_collision_up_to_carrot=1.0,
                      use_regulated_linear_velocity_scaling=True, use_cost_regulated_linear_velocity_scaling=False)
    out['Graceful'] = dict(plugin='nav2_graceful_controller::GracefulController', min_lookahead=0.25, max_lookahead=1.0, k_phi=2.0,
                           k_delta=1.0, beta=0.4, v_linear_min=0.1, v_linear_max=V, v_angular_max=W, v_angular_min_in_place=0.25,
                           slowdown_radius=0.5, initial_rotation=True, initial_rotation_tolerance=0.75, prefer_final_rotation=True,
                           allow_backward=False)
    # Rotation Shim은 혼자 쓰지 못한다. 먼저 제자리에서 돌고 나머지는 안쪽 Controller(DWB)에 맡긴다
    out['ShimDWB'] = dict(dwb, plugin='nav2_rotation_shim_controller::RotationShimController', primary_controller=dwb['plugin'],
                          angular_dist_threshold=0.785, forward_sampling_distance=0.5, rotate_to_heading_angular_vel=W,
                          max_angular_accel=AW, simulate_ahead_time=1.0)
    return out


class Dumper(yaml.SafeDumper):
    ignore_aliases = lambda s, d: True


def save(d, f):
    with open(f'{H}/params/{f}', 'w') as fh: yaml.dump(d, fh, Dumper=Dumper, allow_unicode=True)


def main():
    os.makedirs(H + '/params', exist_ok=True)
    base = yaml.safe_load(open(T + 'nav2.yaml')); up = yaml.safe_load(open('/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml'))
    # 1) 주행 실험. 후진 복구는 뺀다
    x = open('/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml').read()
    x, k = re.subn(r'\s*<BackUp [^>]*/>', '', x); assert k == 1, 'BackUp을 찾지 못함'
    with open(H + '/params/no_backup.xml', 'w') as fh: fh.write(x)
    d = copy.deepcopy(base); d['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = L + '/params/no_backup.xml'
    # 본래 설정에서 DWB를, Nav2 예제에서 MPPI를 가져온다
    c = d['controller_server']['ros__parameters']; C = controllers(c.pop('FollowPath'), up['controller_server']['ros__parameters']['FollowPath'])
    c.update(controller_plugins=['FollowPath', *C], FollowPath=C['DWB'], **C)
    # 속도 제한 노드의 한도도 같게 맞춘다
    d['velocity_smoother']['ros__parameters'].update(max_velocity=[V, 0., W], min_velocity=[-V, 0., -W], max_accel=[A, 0., AW], max_decel=[-A, 0., -AW])
    save(d, 'nav2.yaml')
    save({'/**': {'ros__parameters': yaml.safe_load(open(T + 'localization.yaml'))['amcl']['ros__parameters']}}, 'amcl.yaml')
    save(dict(world='mdf_arena', objects=[dict(name='robot3_parked', model='turtlebot4_parked', x=1.11, y=8.53, yaw=1.5708)],
              robots=[dict(name='robot4', type='real', x=2.53, y=8.53, yaw=1.5708, camera=dict(width=32, height=32, hz=1))]), 'scene.yaml')
    # 2) Planner 비교 (지도만 사용)
    # 팽창 반경 두 가지로 Planner를 비교한다 (0.45 m, 1.00 m)
    for r, s in ((0.45, 4.0), (1.00, 2.0)):
        g = copy.deepcopy(base['global_costmap']); p = g['global_costmap']['ros__parameters']
        p['plugins'] = ['static_layer', 'inflation_layer']; p.pop('obstacle_layer', None)
        p['inflation_layer'].update(inflation_radius=r, cost_scaling_factor=s)
        save({'global_costmap': g, 'planner_server': {'ros__parameters': dict(planner_plugins=list(PLANNERS), **copy.deepcopy(PLANNERS))}}, f'planner_R{r:.2f}.yaml')


if __name__ == '__main__': main()
