"""맵 단계의 계산 시험 (ROS 없이). 사용: python3 -m unittest test_maps"""
import math, unittest
import numpy as np
import map_session, map_stage as ms


class T(unittest.TestCase):
    def test_same_condition_for_all(self):
        for m in ms.MAPS:
            for b in range(3000, 3004):
                x, y = (ms.condition(s, b) for s in ms.scenes(m)); self.assertEqual((x['start'], x['goal'], x['dir']), (y['start'], y['goal'], y['dir'])); self.assertIsNone(x['box']); self.assertIsNotNone(y['box'])

    def test_both_directions_and_boxes(self):
        for m in ms.MAPS: k = [ms.condition(m + '_M2', b) for b in range(3000, 3004)]; self.assertEqual({q['dir'] for q in k}, {0, 1}); self.assertEqual({min((0, 1), key=lambda i: math.dist(q['box'], ms.MAPS[m]['box'][i])) for q in k}, {0, 1})

    def test_start_goal_box_are_clear(self):
        for m in ms.MAPS:
            W = ms.Walls(m)
            for b in range(3000, 3004):
                k = ms.condition(m + '_M2', b)
                for q in (k['start'], k['goal']): self.assertGreater(W(q), .45, (m, q)); self.assertGreater(math.dist(q[:2], k['box']), .75, (m, q, k['box']))
                self.assertGreater(W(k['box']), .2, (m, k['box']))

    def test_exact_walls_agree_with_map(self):
        for m in ('mdf_arena', 'arena'):                 # 월드의 상자로 잰 거리와 지도로 잰 거리가 비슷한가
            W = ms.Walls(m); g = np.random.default_rng(0); A, B = ms.MAPS[m]['a'], ms.MAPS[m]['b']; e = []
            for _ in range(300):
                q = (g.uniform(min(A[0], B[0]), max(A[0], B[0])), g.uniform(A[1], B[1])); r, c = W.cell(q); e.append(abs(W(q) - W.d[r, c]))
            self.assertLess(np.median(e), .06, m)

    def test_patch(self): compile(map_session.source(), 'session', 'exec')


if __name__ == '__main__': unittest.main()
