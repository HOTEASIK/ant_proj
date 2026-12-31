"""video_session.py와 똑같이 달리고 물건 1~3개만 더 놓는다. objects.py run이 부른다.
물건에 닿으면 바로 멈추고 충돌로 센다 (LiDAR에 안 보이는 물건도 실제 위치로 잰다)."""
import os
import sys

import tune_session
import video_session
import arena
import map_session
import objects
import recorder

CHANGE = [
    ("r = np.vstack([WALLS, c['bar']]) if c.get('bar') else", "r = np.vstack([WALLS, *objects.rects(c['objects'])]) if c.get('objects') else np.vstack([WALLS, c['bar']]) if c.get('bar') else"),
    ("S['rows'].append((t, *g, d))", "S['rows'].append((t, *g, d)); S['hit'] = S['hit'] or d <= 0"),
    ("\nmake('person',", "\nfor _k, _v in objects.KINDS.items(): make('obj_' + _k, f'<box><size>{_v[1]} {_v[2]} {_v[4] - _v[3]}</size></box>', 'false')\nmake('person',"),
    ("        put('box', *(k['box']", "        _on = {_k: _p for _k, *_p in k['objects']}\n        for _k, _v in objects.KINDS.items(): put('obj_' + _k, *(_on.get(_k) or arena.AWAY['obj_' + _k]), z=(_v[3] + _v[4]) / 2 + .01)\n        put('box', *(k['box']"),
]


def source():
    text = video_session.source()
    for old, new in CHANGE:
        assert text.count(old) == 1, f'session.py에서 바꿀 곳을 못 찾음: {old!r}'
        text = text.replace(old, new)
    return text


if __name__ == '__main__':
    arena.condition = objects.condition
    arena.AWAY.update(objects.AWAY)
    map_session.M = 'mdf_arena'
    video = os.path.splitext(sys.argv[3])[0] + '_video'
    os.makedirs(video, exist_ok=True)
    file = os.path.join(tune_session.STUDY, 'session.py')
    exec(compile(source(), file, 'exec'), {'__name__': '__main__', '__file__': file, 'tune': tune_session.Tune(), 'PLUGIN': tune_session.PLUGIN,
                                           'gap_stage': tune_session.gap_stage, 'SCENES': tuple(sys.argv[5].split(',')), 'BARS': [], 'objects': objects,
                                           'recorder': recorder, 'map_session': map_session, 'VID': video})
