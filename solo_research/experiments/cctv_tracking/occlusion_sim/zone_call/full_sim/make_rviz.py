"""실물용 RViz 설정에서 왼쪽 목록을 접고, 경기장 전체를 위에서 보고, 구역과 추적한 사람을 더 그린다. 사용: make_rviz.py <원본> <새 파일>"""
import sys

import yaml

d = yaml.safe_load(open(sys.argv[1])); v = d['Visualization Manager']
for x in v['Displays']:
    if x['Name'] == 'MarkerArray': x['Topic']['Value'] = 'sim/markers'; x['Namespaces'] = {}
    if x['Name'] in ('Amcl Particle Swarm', 'Bumper Hit'): x['Enabled'] = x['Value'] = False
    if x['Class'].endswith('LaserScan'): x['Size (m)'] = 0.05
v['Views']['Current'].update(Angle=0, X=1.52, Y=4.48, Scale=100); d['Window Geometry'].update({'Width': 720, 'Height': 1060, 'X': 60, 'Y': 40, 'Hide Left Dock': True, 'Hide Right Dock': True}); d['Window Geometry'].pop('QMainWindow State', None)
d['Panels'] = []; d['Toolbars'] = {'toolButtonStyle': 0}
yaml.safe_dump(d, open(sys.argv[2], 'w'))
