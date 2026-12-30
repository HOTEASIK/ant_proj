"""TurtleBot 4 기본 nav2.yaml에서 전역 비용 지도만 가져와 Planner 비교용 설정을 만든다."""
import sys, yaml
src, out, radius, scale = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
g = yaml.safe_load(open(src))['global_costmap']
p = g['global_costmap']['ros__parameters']
p['plugins'] = ['static_layer', 'inflation_layer']   # 정적 지도만 사용
p.pop('obstacle_layer', None)
p['inflation_layer'].update(inflation_radius=radius, cost_scaling_factor=scale)
planners = {
    'NavFnDijkstra': {'plugin': 'nav2_navfn_planner::NavfnPlanner', 'use_astar': False},
    'NavFnAstar': {'plugin': 'nav2_navfn_planner::NavfnPlanner', 'use_astar': True},
    'Smac2D': {'plugin': 'nav2_smac_planner::SmacPlanner2D'},
    'ThetaStar': {'plugin': 'nav2_theta_star_planner::ThetaStarPlanner'},
}
yaml.safe_dump({'global_costmap': g, 'planner_server': {'ros__parameters': {
    'planner_plugins': list(planners), **planners}}}, open(out, 'w'))
