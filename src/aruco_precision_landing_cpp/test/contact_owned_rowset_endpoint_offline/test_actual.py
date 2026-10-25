"""Small actual-P cases protect reader order repair and truthful tightness rejection."""
import gzip
import json
from pathlib import Path
from fractions import Fraction as F
import unittest
from reader import check


class ActualStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.fixture=json.loads(gzip.decompress(Path(__file__).with_name('actual_rowset_stop.json.gz').read_bytes()))

    def test_actual_positive_unsorted_original_rows_are_valid_without_sorting(self):
        a=self.fixture['first_reader_positive_order'];proof=check(a['model'],a['query'],a['rowsets'],a['proof']);self.assertEqual(proof['rows'],[344,49])

    def test_real_complete_heave_certificate_remains_valid_but_far_from_tight(self):
        a=self.fixture['worst_heave'];proof=check(a['model'],a['query'],a['rowsets'],a['proof']);self.assertGreater(F(proof['upper_exact'])-F(a['old_strict_lower']),F('.09'));self.assertEqual(self.fixture['status'],'STOP_DIRECT_ROWSET_PUBLICATION');self.assertEqual(self.fixture['window_s'],0.);self.assertFalse(self.fixture['source_gate_pass'])

    def test_changed_rhs_cannot_reuse_the_old_bound_without_recertification(self):
        a=self.fixture['worst_heave'];model=json.loads(json.dumps(a['model']));model['problem']['b'][a['proof']['rows'][0]]+=1.
        with self.assertRaises(ValueError):check(model,a['query'],a['rowsets'],a['proof'])
