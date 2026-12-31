"""tune_session.py와 똑같이 달리고 영상만 더 찍는다. tune.py run ... --video가 부른다.
영상: result/<결과 이름>_video/<묶음>_<상황>_<블록>.mp4. 같은 이름의 rosbag이 result/bags/에 있다."""
import os
import sys

import tune_session
import arena
import map_session
import recorder

BORROW = [c for c in map_session.CHANGE if any(word in c[1] for word in ('recorder.Recorder', 'map_session.camera', 'REC.start', 'REC.stop'))]


def source():
    text = tune_session.source()
    assert len(BORROW) == 4, 'map_session.py에서 영상 부분을 못 찾음'
    for old, new in BORROW:
        assert text.count(old) == 1, f'session.py에서 바꿀 곳을 못 찾음: {old!r}'
        text = text.replace(old, new)
    return text


if __name__ == '__main__':
    scenes = tuple(sys.argv[5].split(','))
    arena.condition = tune_session.condition
    arena.AWAY.update(tune_session.gap_stage.AWAY)
    map_session.M = 'mdf_arena'
    video = os.path.splitext(sys.argv[3])[0] + '_video'
    os.makedirs(video, exist_ok=True)
    file = os.path.join(tune_session.STUDY, 'session.py')
    exec(compile(source(), file, 'exec'), {'__name__': '__main__', '__file__': file, 'tune': tune_session.Tune(), 'PLUGIN': tune_session.PLUGIN,
                                           'gap_stage': tune_session.gap_stage, 'SCENES': scenes, 'BARS': [s for s in scenes if s in tune_session.gap_stage.WIDTH],
                                           'recorder': recorder, 'map_session': map_session, 'VID': video})
