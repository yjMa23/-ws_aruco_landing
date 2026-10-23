"""Small real regression: one strict leaf and the recorded root relaxation floor."""
from fractions import Fraction as F
import json
import lzma
from pathlib import Path
import unittest


class ActualFixture(unittest.TestCase):
    def test_root_floor_and_original_point(self):
        path = Path(__file__).with_name('fixtures')/'actual_root_relaxation.json.xz'
        with lzma.open(path, 'rt') as stream:
            r = json.load(stream)
        m, q, leaf, root = r['model'], r['query'], r['leaf_record'], r['root']
        self.assertEqual((m['id'], m['axis'], q['original_context']['sign']), (95, 2, -1))
        p = m['problem']; n = p['columns']; point = list(map(F, q['point_exact']))
        self.assertEqual(n, 7); self.assertTrue(all(abs(x) <= 1 for x in point))
        for i, b in enumerate(p['b']):
            self.assertLessEqual(sum((F(p['a'][i*n+k])*point[k] for k in range(n)), F(0)), F(b))
        scale = list(map(F, m['scale'])); c, s, t = F(leaf['cosine']), F(leaf['sine']), F(m['shift'])
        z = [F(0)]*7
        z[0] = sum((F(x)*u for x, u in zip(m['q0'], point)), F(0)); z[1] = scale[1]*point[1]
        e, f = scale[4]*point[4], -scale[5]*point[5]
        z[4], z[5] = c*e+s*f, -s*e+c*f
        z[2] = c*scale[2]*point[2]-s*scale[3]*point[3]+t*z[5]
        z[3] = s*scale[2]*point[2]+c*scale[3]*point[3]+t*z[4]; z[6] = point[6]
        for value, (lo, hi) in zip(z, r['node']['box']):
            self.assertLessEqual(F(lo), value); self.assertLessEqual(value, F(hi))
        floor = sum((F(x[0])*value for x, value in zip(root['direction'], z)), F(0))+F(root['constant'])
        self.assertEqual(floor, F(r['diagnosis']['universal_lambda_floor_exact']))
        # The full original group upper is bound to the external 550-proof report, not re-proved by this small fixture.
        excess = floor-F(r['diagnosis']['original_upper_exact'])
        self.assertEqual(excess, F(r['diagnosis']['excess_exact'])); self.assertGreater(excess, F(1e-7))
        self.assertEqual(r['summary']['visits'], 295); self.assertFalse(r['gate']['pass_reduction'])
        self.assertFalse(r['gate']['pass_cost']); self.assertFalse(r['gate']['source_gate_pass'])


if __name__ == '__main__':
    unittest.main()
