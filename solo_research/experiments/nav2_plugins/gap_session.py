"""가림 단계의 한 세션. 본 실험과 똑같이 재기 위해 session.py를 그대로 쓰고, 막대를 놓는 세 곳만 바꿔 실행한다.
session.py가 바뀌어 바꿀 곳을 못 찾으면 바로 멈춘다."""
import os
import arena, gap_stage
F = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'session.py')
CHANGE = [("r = WALLS if not c['box'] else", "r = np.vstack([WALLS, c['bar']]) if c['bar'] else WALLS if not c['box'] else"),
          ("\nmake('person',", "\nfor _s, _w in gap_stage.WIDTH.items(): make('bar_' + _s, f'<box><size>{_w} {gap_stage.THICK} 0.5</size></box>', 'false')\nmake('person',"),
          ("        put('box', *(k['box']", "        for _s in gap_stage.WIDTH: put('bar_' + _s, *(k['bar'][:2] if _s == scene else arena.AWAY['bar_' + _s]), z=.26)\n        put('box', *(k['box']")]


def source():
    s = open(F, encoding='utf8').read()
    for a, b in CHANGE:
        assert s.count(a) == 1, f'session.py에서 바꿀 곳을 못 찾음: {a!r}'
        s = s.replace(a, b)
    return s


if __name__ == '__main__':
    arena.SCENES, arena.condition = gap_stage.SCENES, gap_stage.condition; arena.AWAY.update(gap_stage.AWAY); exec(compile(source(), F, 'exec'), {'__name__': '__main__', '__file__': F, 'gap_stage': gap_stage})
