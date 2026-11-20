"""Real valid certificates can still fail the original product and time gates."""
import gzip
import json
from pathlib import Path
from fractions import Fraction as F
import unittest
from verify_working import check_result,prefix_cost
from coverage_caps import contract


class ActualStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.fixture=json.loads(gzip.decompress(Path(__file__).with_name('actual_working_set_stop.json.gz').read_bytes()))

    def test_actual_nonnegative_bounds_do_not_hide_the_product_gate_regression(self):
        c=self.fixture['coefficient_case']
        for q,result in zip(c['queries'],c['results']):self.assertTrue(check_result(c['model'],q,result)['valid'])
        upper=[r['upper']for r in c['results']];candidate=contract(c['spec'],[upper[:2],upper[2:]]);product=min(c['original_product_parents'][0],candidate['beta'][0]);self.assertGreater(F(product)-F(c['original_current_products'][0]),F(1e-9));self.assertLessEqual(F(candidate['amplitude'])-F(c['original_amplitude']),F(1e-9))

    def test_complete_recorded_clock_prefix_already_exceeds50_without_inflight_work(self):
        cost=prefix_cost(self.fixture['clock_only_projection'])[10];self.assertEqual(cost['recorded_queries'],152);self.assertEqual(cost['recorded_native_calls'],465);self.assertEqual(cost['support_wall_lower_bound_ns'],60147797);self.assertGreater(cost['support_wall_lower_bound_ns'],50000000)

    def test_actual_full_fallback_retains_all_nine_native_calls_and_full_row_mapping(self):
        c=self.fixture['full_fallback_case'];r=c['result'];self.assertTrue(check_result(c['model'],c['q'],r)['valid']);self.assertTrue(r['used_full_fallback']);self.assertEqual(len(r['steps']),9);self.assertEqual(sum(s['full_fallback']for s in r['steps']),1);self.assertEqual(r['steps'][-1]['rows'],list(range(len(c['model']['problem']['b']))))
