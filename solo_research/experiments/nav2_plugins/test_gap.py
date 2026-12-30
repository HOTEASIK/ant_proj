import unittest
import numpy as np
import arena, gap_session, gap_stage as G


class T(unittest.TestCase):
    def test_gap_width_measured(self):                                  # 막대와 반대쪽 벽 사이를 실제 벽 모양으로 잰다
        W = arena.walls()
        for s in G.SCENES[1:]:
            for b in range(4):
                bar = G.condition(s, b)['bar']; R = np.vstack([W, bar]); x = np.arange(0, 3.06, .001)
                f = np.array([arena.gap((v, G.Y), R) + arena.R_ROBOT > 1e-9 for v in x]); run = best = 0
                for v in f: run = run + 1 if v else 0; best = max(best, run)
                self.assertAlmostEqual(best * .001, G.GAPS[s], delta=.004)

    def test_same_condition_except_gap(self):
        for b in range(G.BLOCKS):
            c = [G.condition(s, b) for s in G.SCENES]; self.assertEqual(len({(q['start'], q['goal']) for q in c}), 1); self.assertIsNone(c[0]['bar'])

    def test_start_and_goal_free(self):
        W = arena.walls()
        for s in G.SCENES[1:]:
            for b in range(G.BLOCKS):
                c = G.condition(s, b); R = np.vstack([W, c['bar']]); self.assertGreater(arena.gap(c['start'], R), .2); self.assertGreater(arena.gap(c['goal'], R), .2)

    def test_crossed(self): self.assertTrue(G.crossed([(1, 1), (1, 7)])); self.assertFalse(G.crossed([(1, 1), (1, 2.5)])); self.assertFalse(G.crossed([(1, 1), (1, 3.05)]))

    def test_limit(self):
        D = [dict(c='A', s=s, ok=int(not (s == 'G4' and i < 2)), hit=0) for s in G.SCENES for i in range(10)]; self.assertEqual(G.limit(D, 'A'), 'G3')      # G5가 되더라도 G4가 안 되면 G3까지
        D[10]['hit'] = 1; self.assertIsNone(G.limit(D, 'A'))

    def test_session_patch(self): compile(gap_session.source(), 'x', 'exec')
