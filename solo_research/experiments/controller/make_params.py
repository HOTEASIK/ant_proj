"""TurtleBot 4 기본 설정에 비교할 Controller를 모두 올리고 속도·가속 한도를 같게 맞춘다."""
import os, sys, yaml
V, A, W, AW = 0.30, 0.5, 1.0, 1.5
src = os.path.expanduser('~/turtlebot4_ws/src/turtlebot4/turtlebot4_navigation/config/nav2.yaml')
d = yaml.safe_load(open(src)); up = yaml.safe_load(open('/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml'))
c = d['controller_server']['ros__parameters']; dwb = c.pop('FollowPath')
dwb.update(max_vel_x=V, max_speed_xy=V, acc_lim_x=A, decel_lim_x=-A, max_vel_theta=W, acc_lim_theta=AW, decel_lim_theta=-AW, debug_trajectory_details=False)
mppi = up['controller_server']['ros__parameters']['FollowPath']
mppi.update(vx_max=V, vx_min=0.0, vy_max=0.0, wz_max=W, ax_max=A, ax_min=-A, az_max=AW, vx_std=0.1, visualize=False)
rpp = dict(plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController', desired_linear_vel=V,
           lookahead_dist=0.6, use_rotate_to_heading=True, rotate_to_heading_angular_vel=W, max_angular_accel=AW,
           use_collision_detection=True, max_allowed_time_to_collision_up_to_carrot=1.0,
           use_regulated_linear_velocity_scaling=True, use_cost_regulated_linear_velocity_scaling=False)
c['controller_plugins'] = ['FollowPath', 'DWB', 'MPPI', 'RPP']
c.update(FollowPath=dict(dwb), DWB=dwb, MPPI=mppi, RPP=rpp)
s = d['velocity_smoother']['ros__parameters']
s.update(max_velocity=[V, 0.0, W], min_velocity=[-V, 0.0, -W], max_accel=[A, 0.0, AW], max_decel=[-A, 0.0, -AW])
class Dumper(yaml.SafeDumper):
    ignore_aliases = lambda self, data: True
yaml.dump(d, open(sys.argv[1], 'w'), Dumper=Dumper)
