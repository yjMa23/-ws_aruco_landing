"""Two complete original-P counterexamples; no native or solver execution."""
import json
import lzma
from pathlib import Path
import unittest
from audit import predicate, relation
from inputs import matrix_sha
from verify import integer_predicate


class Fixture(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with lzma.open(Path(__file__).parent/'fixtures/phase_point_removed.json.xz', 'rt') as stream:
            cls.examples = json.load(stream)['counterexamples']

    def test_all_original_matrices_bound_to_recorded_sha(self):
        self.assertEqual(len(self.examples), 2)
        for x in self.examples:
            for k in ('source', 'before', 'target'):
                self.assertEqual(matrix_sha(x[k]['problem']), x[k]['matrix_sha256'])

    def test_points_strict_before_but_not_after(self):
        for x in self.examples:
            point = x['phase']['point']
            for k in ('source', 'before'):
                self.assertTrue(predicate(x[k]['problem'], point)['strict'])
            result = predicate(x['target']['problem'], point)
            self.assertEqual(result, integer_predicate(x['target']['problem'], point))
            self.assertFalse(result['strict'])
            for k in ('first_violating_row', 'residual_exact'):
                self.assertEqual(result[k], x['source_audit_result'][k])

    def test_immediate_rhs_counterexample_uses_same_A(self):
        x = self.examples[0]; self.assertEqual(x['kind'], 'immediate_rhs')
        self.assertEqual(x['before']['problem']['a'], x['target']['problem']['a'])
        self.assertEqual(relation(x['before'], x['target']), 'RHS_TIGHTENED')

    def test_later_observation_removes_affine_point_without_rhs_revision_change(self):
        x = self.examples[1]; self.assertEqual(x['kind'], 'later_observations')
        self.assertEqual(x['before']['rhs_revision'], x['target']['rhs_revision'])
        self.assertGreaterEqual(x['source_audit_result']['first_violating_row'], len(x['before']['problem']['b']))


if __name__ == '__main__':
    unittest.main()
