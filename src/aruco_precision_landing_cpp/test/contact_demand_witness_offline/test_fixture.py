"""Real first-group math plus immutable complete cost failure; no timing rerun."""
import json
import lzma
from pathlib import Path
import subprocess
import sys
import unittest
from reader import certificate, lower, upper
from integer_reader import audit


class ActualCostStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = json.loads(lzma.decompress((Path(__file__).parent/'fixtures/cold_cost_stop.json.xz').read_bytes()))

    def test_real_upper_lower_and_full_original_rows(self):
        f = self.data; q = f['source_group']['queries'][0]; self.assertGreater(len(f['model']['problem']['b']), 300)
        for r in f['records']:
            if r['record'] == 'upper':
                upper(f['model'], q, r)
            elif r['record'] == 'lower':
                lower(f['model'], q, r)
            else:
                self.assertEqual(len(r['proofs']), 1); certificate(f['model'], q, r['proofs'][0])

    def test_independent_integer_current_P_points(self):
        r = audit(dict(models=[self.data['model']]), self.data['records'])
        self.assertTrue(r['pass_independent_integer_points']); self.assertEqual(r['lower_requests_checked'], 1)

    def test_full_cost_gate_failure_cannot_be_relabelled(self):
        f = self.data; self.assertEqual(len(f['all_group_costs']), 132); self.assertEqual(f['summary']['obligations'], 670)
        self.assertGreater(f['summary']['math_ms'], 25.); self.assertFalse(f['gate']['pass_candidate']); self.assertTrue(f['gate']['fixed_cold_oracle_stopped'])
        self.assertAlmostEqual(f['cost_ledger']['frame_setup_ms']+sum(x['math_ms'] for x in f['all_group_costs']), f['summary']['math_ms'])
        self.assertTrue(f['not_a_minimal_timing_reproduction'])

    def test_same_actual_raw_and_upper_without_point(self):
        self.assertEqual(self.data['raw_sha256'], '8098353791dd139fce47be54ed87c421ec474f0508416f1a4e5a62fc5666816f')
        u = next(r for r in self.data['records'] if r['record'] == 'upper'); self.assertNotIn('point_interval', u)
        self.assertEqual(self.data['summary']['lower_calls'], 30); self.assertEqual(self.data['summary']['phases'], 11)

    def test_fixed_real_runner_is_stopped(self):
        p = subprocess.run([sys.executable, str(Path(__file__).with_name('run.py'))], capture_output=True, text=True)
        self.assertNotEqual(p.returncode, 0); self.assertIn('STOP:', p.stderr)


if __name__ == '__main__':
    unittest.main()
