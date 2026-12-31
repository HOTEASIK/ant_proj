#!/usr/bin/env python3
"""웹캠 2대, 사람 2명, 위에서 보는 카메라가 있는 경기장과, 가제보 웹캠의 보정 파일을 만든다. 사용: ./gzpy.sh make_world.py <폴더>"""
import re
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent; sys.path[:0] = [str(HERE.parent / 'real'), str(HERE.parents[1])]
from camera import RealCamera  # noqa: E402
from person_tracker import Camera  # noqa: E402
from record_sim import make_models  # noqa: E402

SRC = Path.home() / 'claude/arena_world/worlds/mdf_arena_cctv.sdf'
PEOPLE = dict(worker=('orange', 2.3, 5.7, -1.57), mate=('green', 1.9, .9, 1.57))          # 이름: 옷, 처음 자리 x, y, 방향. worker가 호출자
TOP = (480, 1000)                                                                       # 위에서 보는 카메라의 크기

out = Path(sys.argv[1]).resolve(); (out / 'models').mkdir(parents=True); (out / '보정').mkdir(); models = make_models(out / 'models'); s = SRC.read_text()
s = re.sub(r'<update_rate>5</update_rate>', '<update_rate>10</update_rate>', s); add = ''
for n, (look, x, y, yaw) in PEOPLE.items():
    mesh, pose = models[look]
    add += (f'<model name="{n}"><pose>{x} {y} 0 0 0 {yaw}</pose><link name="link"><gravity>false</gravity><inertial><mass>1</mass></inertial>'
            f'<visual name="v"><pose>{pose}</pose><geometry><mesh><uri>file://{mesh}</uri></mesh></geometry></visual></link></model>\n')
add += (f'<model name="top_view"><static>true</static><link name="link"><sensor name="top_view" type="camera"><pose>1.52 4.48 9 0 1.5708 1.5708</pose><topic>/top_view/image_raw</topic><always_on>true</always_on><update_rate>10</update_rate>'
        f'<camera><horizontal_fov>0.51</horizontal_fov><image><width>{TOP[0]}</width><height>{TOP[1]}</height><format>R8G8B8</format></image><clip><near>0.1</near><far>30</far></clip></camera></sensor></link></model>\n')
(out / 'world.sdf').write_text(s.replace('</world>', add + '</world>'))
c = yaml.safe_load((HERE.parents[3] / 'nav2_plugins/params/scene.yaml').read_text()); c['world'] = str(out / 'world.sdf'); (out / 'scene.yaml').write_text(yaml.safe_dump(c))
# 가제보 카메라는 렌즈가 휘지 않고 자리를 정확히 안다. 실물의 보정 오차는 이 시험에 없다
for k in Camera.from_sdf(SRC):
    RealCamera(k.name, [[k.f, 0, k.w / 2], [0, k.f, k.h / 2], [0, 0, 1]], [0.] * 5, (k.w, k.h), k.R, (k.x, k.y, k.z), [0.]).save(out / '보정' / f'{k.name}.json'); (out / '보정' / f'{k.name}_장치.txt').write_text(f'gz:/{k.name}/image_raw')
