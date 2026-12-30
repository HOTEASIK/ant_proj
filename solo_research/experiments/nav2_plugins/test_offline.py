"""시뮬레이터 없이 하는 검사. 사용: /usr/bin/python3 -m unittest test_offline"""
import math, unittest
import numpy as np
import analyze, arena


def rows(ctrl, scene='T2', n=30, **k):
    d = dict(controller=ctrl, scene=scene, status='ok', success='1', collision='0', bumped='0', min_gap='0.30', time_s='30', acc95='0.10', wz_rough='4', cpu_pct='15', vmax='0.30', recov='0')
    return [dict(d, block=str(i), **{a: str(b) for a, b in k.items()}) for i in range(n)]


def full(c, **k): return [r for s in arena.SCENES for r in rows(c, s, **k)]


class Geometry(unittest.TestCase):
    W = arena.walls()
    def test_gap_width(self): self.assertAlmostEqual(arena.gap((2.465, 4.85), self.W), 0.585 - 0.189, 2)
    def test_wall_contact(self): self.assertLess(arena.gap((3.05 - .15, 2.), self.W), 0)
    def test_circle(self): self.assertAlmostEqual(arena.gap((1.5, 2.), self.W, [(1.5, 2.5, .15)]), .5 - .15 - .189, 6)
    def test_box(self): self.assertAlmostEqual(arena.gap((1.5, 2.), np.vstack([self.W, (1.5, 2.6, .2, .2)])), .4 - .189, 6)


class Conditions(unittest.TestCase):
    def test_free_and_same(self):
        W = arena.walls()
        for s in arena.SCENES:
            for b in range(200):
                c = arena.condition(s, b); self.assertEqual(c, arena.condition(s, b))
                r = W if not c['box'] else np.vstack([W, (*c['box'], .2, .2)])
                for p in (c['start'], c['goal']): self.assertGreater(arena.gap(p, r, [(*arena.PARKED, .19)]), .15, (s, b))
                if c['box']: self.assertGreaterEqual(max(c['box'][0] - .2, 3.05 - c['box'][0] - .2), .60)
    def test_person_meets_robot(self):
        p = dict(y=2.8, x0=.35, x1=2.7, v=.5, lead=.7)
        self.assertFalse(arena.person_go(p, (1.5, 1.0, 0))); self.assertTrue(arena.person_go(p, (1.5, 1.45, 0)))


class Verdict(unittest.TestCase):
    def test_collision_out(self):
        r = full('DWB') + full('RPP', min_gap=.5); r[-1]['collision'] = '1'
        self.assertEqual(analyze.judge(r, 'main')[0], ['DWB'])
    def test_success_rate(self):
        r = full('DWB') + full('RPP', min_gap=.5)
        for x in r[-4:]: x['success'] = '0'
        self.assertEqual(analyze.judge(r, 'main')[0], ['DWB'])
    def test_gap_wins(self): self.assertEqual(analyze.judge(full('DWB') + full('MPPI', min_gap=.40), 'main')[0][0], 'MPPI')
    def test_tie_goes_to_smooth(self): self.assertEqual(analyze.judge(full('DWB', acc95=.3) + full('RPP', min_gap=.27), 'main')[0][0], 'RPP')
    def test_full_tie_keeps_dwb(self): self.assertEqual(analyze.judge(full('RPP') + full('DWB') + full('MPPI'), 'main')[0][0], 'DWB')
    def test_all_out(self): self.assertEqual(analyze.judge(full('DWB', collision=1), 'main')[0], [])
    def test_slow_out_in_screen(self): self.assertEqual(analyze.judge(full('DWB', n=4) + full('X', n=4, vmax=.16), 'screen')[0], ['DWB'])
    def test_incomplete(self): self.assertFalse(analyze.complete(full('DWB', n=10), 'main'))
    def test_early_stop(self):
        r = rows('X', 'T1', 3); self.assertFalse(analyze.stopped(r, 'X')); r[0]['collision'] = '1'; self.assertTrue(analyze.stopped(r, 'X'))
    def test_early_stop_failures(self):
        r = rows('X', 'T1', 4, success=0); self.assertTrue(analyze.stopped(r, 'X')); self.assertFalse(analyze.stopped(r[:3], 'X'))


if __name__ == '__main__': unittest.main()
