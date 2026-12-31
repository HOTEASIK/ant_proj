"""답을 아는 가짜 자료로 분석이 맞는지 본다. 실행: /usr/bin/python3 test_analyze.py"""
import unittest

import numpy as np

import analyze_tuning as a


def fake(noise=0.02, hit=None):
    rng, rows = np.random.default_rng(1), []
    for scene in ('T2', 'T3', 'G4'):
        for block in range(4):
            hard = rng.normal(0, 5)
            for c, on in a.SETS.items():
                row = dict(controller=c, scene=scene, block=str(block), success='1', collision=str(int(c == hit and block == 0)))
                row['time_s'] = 35 + hard - 4 * ('D' in on) + rng.normal(0, noise)
                row['min_gap'] = 0.2 + 0.05 * ('A' in on) + rng.normal(0, noise / 100)
                row['acc95'] = 0.07 + 0.06 * ('D' in on) + rng.normal(0, noise / 100)
                for k in ('wz_rough', 'goal_err', 'off_95', 'still'):
                    row[k] = 1 + rng.normal(0, noise)
                rows.append({k: str(v) for k, v in row.items()})
    return rows


class T(unittest.TestCase):
    def test_regression_finds_known_effect(self):
        rows = fake()
        fit, r2 = a.regression(rows, a.matrix(rows, ['time_s'])[:, 0])
        self.assertAlmostEqual(fit['D']['effect'], -4, delta=0.05)      # 조건마다 다른 어려움에 흔들리지 않는다
        self.assertAlmostEqual(fit['A']['effect'], 0, delta=0.05)
        self.assertLess(fit['D']['p'], 1e-6)
        self.assertGreater(r2, 0.99)

    def test_pca_finds_trade_off(self):
        rows = fake()
        V, share = a.pca(a.good(rows, list(a.METRICS)))
        k = list(a.METRICS)
        self.assertLess(V[0][k.index('time_s')] * V[0][k.index('acc95')], 0)    # 빨라지면 덜 부드러움
        self.assertAlmostEqual(share.sum(), 1)

    def test_choice(self):
        _, pick, bad = a.choose(fake())
        self.assertEqual(bad, {})
        self.assertIn('D', a.SETS[pick['fast']])
        self.assertIn('A', a.SETS[pick['gap']])
        self.assertEqual(a.choose(fake(hit='f_ad'))[2], {'f_ad': '충돌 3회'})
        self.assertNotIn('f_ad', a.choose(fake(hit='f_ad'))[1].values())

    def test_holm(self):
        np.testing.assert_allclose(a.holm(np.array([0.01, 0.04, 0.03])), [0.03, 0.06, 0.06])

    def test_sets_match_yaml(self):
        import yaml
        page = yaml.safe_load(open(a.os.path.join(a.HERE, 'sets.yaml'), encoding='utf8'))
        for c, on in a.SETS.items():
            self.assertEqual({a.FACTORS[f][0] for f in on}, set(page[c]))


if __name__ == '__main__':
    unittest.main()
