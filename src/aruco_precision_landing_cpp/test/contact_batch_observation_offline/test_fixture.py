"""Retained real full-batch cost/window counterexample; no native execution."""
import copy
import json
import lzma
from pathlib import Path
import unittest
from reader import timing


class Fixture(unittest.TestCase):
    def setUp(self):
        with lzma.open(Path(__file__).parent/'fixtures/serial_bulk_cost_stop.json.xz', 'rt') as stream:
            self.f = json.load(stream)

    def test_real_bulk_fails_unchanged_25ms(self):
        p = self.f['process']; r = timing(p['summary'], p)
        self.assertFalse(r['pass_bulk_append_25ms']); self.assertTrue(r['stop_fixed_serial_batch'])
        self.assertEqual(r['append_ms'], [149.054635, 43.351659])

    def test_every_axis_all78_samples_and275_leaf_calls_retained(self):
        self.assertEqual(len(self.f['axes']), 12)
        self.assertEqual(sum(e['bulk_leaf_appends'] for e in self.f['axes'] if e['mode'] == 1), 275)
        self.assertTrue(all(e['pending_samples'] == 78 for e in self.f['axes']))

    def test_full_parent_cannot_be_replaced_with_append_kernel(self):
        p = copy.deepcopy(self.f['process']); p['full_parent_s'] = p['summary']['append_s'][1]
        with self.assertRaises(ValueError):
            timing(p['summary'], p)

    def test_ideal_window_already_shorter_than_original_Tc(self):
        self.assertEqual(self.f['ideal_continuous_intervals_s'], [[0., .095]])
        self.assertLess(.095, .1); self.assertLess(.095-.05, .1)
        self.assertIs(self.f['actual_command_chain'], False)

    def test_source_adoption_cannot_be_inferred_from_append(self):
        p = self.f['process']; p['summary']['adoptable'] = True
        with self.assertRaises(ValueError):
            timing(p['summary'], p)


if __name__ == '__main__':
    unittest.main()
