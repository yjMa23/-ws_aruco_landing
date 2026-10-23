"""Exact row-rank census and a small original finite-pool counterexample."""
from fractions import Fraction as F
import json
import lzma
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from audit_pool import analyze, rank
from test_readers import toy
from verify_correlated import problem
from wire import frames


class PoolAudit(unittest.TestCase):
    def test_exact_row_rank(self):
        self.assertEqual(rank([[F(1), F(2)], [F(2), F(4)]]), 1)
        self.assertEqual(rank([[F(1), F(2)], [F(0), F(1)]]), 2)
        self.assertEqual(rank([]), 0)

    def test_affine_synthetic_pool_needs_no_own_certificate(self):
        data = toy()
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/'input.json'; path.write_text(json.dumps(data))
            result = subprocess.run([os.environ['CORRELATED_PROBE'], str(path)], capture_output=True, check=True)
        audit = analyze(data, frames(result.stdout))
        self.assertEqual(audit['own_needed_in_final_pool'], 0); self.assertEqual(audit['family_memberships'], 4)

    def test_original_finite_pool(self):
        with lzma.open(Path(__file__).with_name('fixtures')/'finite_pool_counterexample.json.xz', 'rt') as stream:
            r = json.load(stream)
        x = r['counterexample']; q = x['query']; rows, bounds = problem(x['model']); values = []
        point = list(map(F, q['point_exact']))
        self.assertTrue(all(sum((a*b for a, b in zip(row, point)), F(0)) <= rhs for row, rhs in zip(rows, bounds)))
        for pool in x['pools']:
            sparse = [(row, F(w)) for row, w in pool['weights']]; self.assertTrue(all(w > 0 for row, w in sparse))
            residual = [F(v)-sum((w*rows[row][k] for row, w in sparse), F(0)) for k, v in enumerate(q['q'])]
            values.append(F(q['constant_exact'])+sum((w*bounds[row] for row, w in sparse), F(0))+sum(map(abs, residual), F(0)))
        self.assertEqual(list(map(str, values)), x['exact_bounds'])
        without = min(v for v, pool in zip(values, x['pools']) if pool['source'] != x['leaf'])
        gap = without-F(x['original_group_upper']); self.assertEqual(gap, F(x['without_own_gap_exact'])); self.assertGreater(gap, F(1e-7))
        self.assertEqual((x['group'], x['leaf']), (0, 0)); self.assertEqual(r['summary'], dict(visits=227, families=114, own_needed=219))
        self.assertFalse(r['gate']['pass_screen']); self.assertFalse(r['gate']['source_gate_pass'])


if __name__ == '__main__':
    unittest.main()
