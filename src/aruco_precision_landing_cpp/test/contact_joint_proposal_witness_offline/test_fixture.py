"""Three complete real rejection cases; no new candidate or source execution."""
from fractions import Fraction as F
import json
import lzma
from pathlib import Path
import subprocess
import sys
import unittest
from verify import candidate, residuals
from verify_integer import residuals as integer_residuals


class RealRejections(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = json.loads(lzma.decompress((Path(__file__).parent/'fixtures/current_mean_rejections.json.xz').read_bytes()))

    def record(self, kind):
        e = self.data['cases'][kind]['record']
        self.assertFalse(candidate(e, e['source'], e['target'])['valid'])
        return e

    def test_actual_mean_violates_current_P(self):
        e = self.record('outside_current_P'); values = residuals(e['target']['problem'], e['mean'])
        self.assertGreater(max(values), 0)
        integers, exponent = integer_residuals(e['target']['problem'], e['mean'])
        self.assertEqual(F(max(integers), 1 << exponent), max(values))

    def test_interval_rejection_is_not_physical_infeasibility(self):
        e = self.record('interval_only')
        self.assertLessEqual(max(residuals(e['target']['problem'], e['mean'])), 0)
        self.assertGreater(e['maximum_residual'][1], 0)

    def test_missing_cache_is_not_replaced_by_raw_backend(self):
        e = self.record('missing_or_numeric_invalid_cache')
        self.assertTrue(any(not x for x in e['source']['points']))
        partial = [0.]*e['target']['problem']['columns']
        for point in e['source']['points']:
            if not point:
                break
            for k, value in enumerate(point):
                partial[k] += value/len(e['source']['points'])
        self.assertEqual(e['mean'], partial)

    def test_complete_current_P_and_original_input_binding(self):
        self.assertEqual(self.data['proposals_sha256'], 'cf68aa7ae07cb2c367f17a8bb1e25849a1f044d9256709b6ab0fb946ff95e459')
        self.assertTrue(self.data['seen_regression_only'])
        for item in self.data['cases'].values():
            e = item['record']; self.assertEqual(e['target']['frame_id'], 193)
            self.assertEqual(e['source']['key'], e['target']['key'])
            for side in ('source', 'target'):
                p = e[side]['problem']; self.assertGreater(len(p['b']), 300)
                self.assertEqual(len(p['a']), p['columns']*len(p['b']))

    def test_fixed_real_runner_is_stopped(self):
        p = subprocess.run([sys.executable, str(Path(__file__).with_name('run_source.py'))], capture_output=True, text=True)
        self.assertNotEqual(p.returncode, 0); self.assertIn('STOP:', p.stderr)


if __name__ == '__main__':
    unittest.main()
