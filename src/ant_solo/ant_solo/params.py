"""단독 주행의 값. 이름과 값은 docs/기준/변수정의.md, 전체 병합_PC별_상수값.md를 따른다. '제안'은 문서에 없어 여기서 정한 값이다."""
from dataclasses import dataclass, fields


@dataclass
class Params:
    robot: str = 'robot4'
    # 주행과 TIMESTAMP
    max_vel: float = 0.30
    max_vel_theta: float = 1.0
    plan_vel: float = 0.25
    plan_accel: float = 0.5
    plan_step_s: float = 0.02
    plan_vel_theta: float = 0.8          # 제안: 한도 1.0보다 낮춰 따라잡을 여유를 둔다
    plan_accel_theta: float = 1.0        # 제안
    plan_reply_timeout_s: float = 30.0
    plan_send_s: float = 2.0
    plan_goal_tol_m: float = 0.05
    plan_goal_tol_deg: float = 5.0
    goal_fix_max: int = 3                # 제안: 끝에서 오차가 남았을 때 짧은 경로로 다시 맞추는 횟수
    cross_err_warn_m: float = 0.20
    along_err_warn_m: float = 0.20
    cross_err_max_m: float = 0.35
    yaw_err_max_deg: float = 30.0
    err_hold_s: float = 1.0
    slow_ratio: float = 0.5
    track_kx: float = 1.0                # 제안: 앞뒤 오차 이득 (1/s)
    track_ky: float = 16.0               # 제안: 옆 오차 이득 (1/m²). 0.25 m/s에서 진동 없이 약 1초에 줄어듦
    track_kyaw: float = 2.0              # 제안: 방향 오차 이득 (1/s)
    track_timeout_s: float = 0.5         # 제안: drive.py가 조용하면 tracker가 멈춘다
    safety_timer_s: float = 0.05
    # 장애물
    robot_radius: float = 0.189
    path_margin_m: float = 0.06          # 제안: 경로 옆에 더 두는 여유
    path_clear_m: float = 0.30           # min_gap_width의 절반. 경로는 이보다 벽에 가깝지 않다
    path_clear_soft_m: float = 0.50      # 제안: 가능하면 이만큼 띄운다
    look_ahead_m: float = 2.0            # 제안: 경로 위 장애물을 보는 거리
    map_wall_tol_m: float = 0.12         # 제안: 지도 벽에서 이 안의 점은 벽으로 본다
    min_points: int = 4                  # 10 cm 상자가 2 m에서 점 6–10개. 일부만 경로에 걸려도 잡게 4
    cluster_gap_m: float = 0.15
    track_window_s: float = 0.5
    moving_speed_min: float = 0.15
    min_gap_width: float = 0.60
    cloud_range_min: float = 0.8
    cloud_range_max: float = 2.5
    cloud_fov_deg: float = 37.0
    depth_timeout_s: float = 1.0
    scan_timeout_s: float = 1.0
    obstacle_wait_s: float = 5.0
    obstacle_expire_s: float = 30.0
    max_detour_ratio: float = 2.0
    max_blocked_count: int = 3
    retry_wait_s: float = 30.0
    isolated_check_s: float = 30.0
    isolated_timeout_s: float = 600.0
    safe_point_clearance: float = 0.8
    safe_point_interval: float = 1.0
    rotate_clear_m: float = 0.30         # 제안: 기준 문서는 '미정'. 적재함 크기가 정해지면 다시 정한다
    # 출발 전 확인
    depart_clear_m: float = 1.0
    depart_clear_scan_m: float = 0.5
    depart_clear_timeout_s: float = 30.0
    clock_offset_max_s: float = 0.05
    battery_reserve: float = 0.10
    battery_margin: float = 1.3
    battery_current_a: float = 1.15
    battery_capacity_ah: float = 1.78
    # 위치
    pose_timeout_s: float = 0.5
    loc_match_min: float = 0.7
    loc_match_resume: float = 0.8
    loc_match_time_s: float = 1.0
    loc_recover_timeout_s: float = 30.0
    # 안전, 도킹
    heartbeat_timeout_s: float = 1.5
    cmd_vel_timeout_s: float = 0.5
    leg_timeout_s: float = 900.0
    dock_retry_max: int = 3              # 제안: 기준 문서는 '미정'
    dock_timeout_s: float = 60.0         # 제안

    def battery_min(self, seconds):
        """출발에 필요한 배터리 (0–1)"""
        return self.battery_reserve + self.battery_margin * seconds / 3600 * self.battery_current_a / self.battery_capacity_ah


def from_node(node):
    """모든 값을 ROS 파라미터로 선언하고 읽는다."""
    d = Params(); return Params(**{f.name: node.declare_parameter(f.name, getattr(d, f.name)).value for f in fields(d)})
