"""The actual allocation-only priority failure cannot qualify source or tightness."""
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import unittest
import reader
import integer_reader as integer

class Actual(unittest.TestCase):
    def setUp(self):
        p=Path(__file__).parent/'fixtures/preparation_is_small.json.xz'
        self.assertEqual(hashlib.sha256(p.read_bytes()).hexdigest(),'e1343f267c5ac842d4ecb6a1e41983481c1c9112faaa7df0c0cd2dd4aa5f63e0')
        self.value=json.loads(lzma.decompress(p.read_bytes()))

    def test_prepare_budget_misses_frozen_fraction_gate(self):
        cost=reader.costs([self.value['totals']]);self.assertFalse(cost['cost_precondition'])
        self.assertGreater(cost['totals']['prepare_s'],.001)
        self.assertLess(cost['prepare_fraction'],.2)
        self.assertFalse(self.value['source_gate_pass']);self.assertFalse(self.value['full_offline_goal_pass'])

    def test_real_full_rows_and_general_exact_points_are_preserved(self):
        for c in self.value['cases']:
            reader.certificate(c['model']['problem'],c['request']['q'],c['raw'])
            integer.certificate(c['model']['problem'],c['request']['q'],c['raw'])
            reader.strict(c['full_augmented_problem'],list(map(F,c['fixed_point_exact'])))
            integer.strict(c['full_augmented_problem'],list(map(integer.point,c['fixed_point_exact'])))

if __name__=='__main__':unittest.main()
