"""삼각대 월드에서 한 블록을 달린다. tripod.py가 부른다. 재는 방법은 조정 때와 같고 월드 이름, 삼각대 거리, 범퍼, 영상만 더한다.
영상: result/cctv_video/<묶음>_<상황>_<블록>.mp4 (위에서 본 모습, 화면 왼쪽이 +y)"""
import os
import sys

import tripod
import tune_session
import arena
import map_session
import recorder

# 맵 단계에서 쓰던 범퍼와 영상 부분만 가져온다
BORROW = [c for c in map_session.CHANGE if any(word in c[1] for word in ('HazardDetectionVector', 'recorder.Recorder', 'map_session.camera', 'REC.start', 'REC.stop'))]
CHANGE = [("'/world/mdf_arena/dynamic_pose/info'", f"'/world/{tripod.MAP}/dynamic_pose/info'"),
          ("GZ('/world/mdf_arena/' + service, req)", f"GZ('/world/{tripod.MAP}/' + service, req)"), *BORROW]


def source():
    text = tune_session.source()
    assert len(BORROW) == 5, 'map_session.py에서 범퍼나 영상 부분을 못 찾음'
    for old, new in CHANGE:
        assert text.count(old) == 1, f'session.py에서 바꿀 곳을 못 찾음: {old!r}'
        text = text.replace(old, new)
    return text


if __name__ == '__main__':
    bars = tripod.tripods()
    arena.WORLD, arena.condition = tripod.WORLD, tripod.condition
    arena.gap = lambda xy, rects, circles=(): min(tripod.plain_gap(xy, rects, circles), tripod.tripod_gap(xy, bars))
    map_session.M = 'mdf_arena'          # 카메라 자리. 두 월드의 크기가 같다
    video = os.path.splitext(sys.argv[3])[0] + '_video'
    os.makedirs(video, exist_ok=True)
    file = os.path.join(tune_session.STUDY, 'session.py')
    exec(compile(source(), file, 'exec'), {'__name__': '__main__', '__file__': file, 'tune': tune_session.Tune(), 'PLUGIN': tune_session.PLUGIN,
                                           'gap_stage': tune_session.gap_stage, 'SCENES': tuple(sys.argv[5].split(',')), 'BARS': [], 'recorder': recorder, 'map_session': map_session, 'VID': video})
