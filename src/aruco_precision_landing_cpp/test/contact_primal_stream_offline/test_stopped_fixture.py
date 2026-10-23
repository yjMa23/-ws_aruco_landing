"""The real fixed-screen rejection stays rejected without running any solver."""
import copy
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import unittest
from verify_joint import check_support, matrix_sha256


class StoppedFixtureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).with_name('fixtures')/'model107_guard_gap.json.xz'
        assert hashlib.sha256(path.read_bytes()).hexdigest() == '6443872def5c3445433999a04e93dda718fc3092b6cebe5cd73bae866d92a19a'
        cls.fixture = json.loads(lzma.decompress(path.read_bytes()))

    def verify(self, support=None):
        x = self.fixture
        return check_support(x['case']['problem'], x['query'], support or x['support'],
                             x['independent_lower']['point_exact'])

    def test_original_complete_model_and_query_identity(self):
        x = self.fixture
        self.assertEqual(x['case']['model_index'], 107)
        self.assertEqual(x['case']['row_count'], 384)
        self.assertEqual(matrix_sha256(x['case']['problem']), x['case']['matrix_sha256'])
        self.assertEqual(x['query']['context'], dict(kind='future', derivative=0, sign=1, tau=.135))
        self.assertEqual(x['case']['origin'], 1009.65)
        self.assertFalse(x['source_gate_pass'])

    def test_valid_nonnegative_upper_still_fails_fixed_tightness(self):
        result = self.verify()
        self.assertTrue(result['certificate_pass'])
        self.assertFalse(result['pass_math'])
        self.assertEqual(result['reason'], 'TIGHTNESS_GAP')
        self.assertEqual(result['gap_exact'], self.fixture['independent_proof']['gap_exact'])
        self.assertGreater(F(result['gap_exact']), F(result['tolerance_exact']))

    def test_negative_fresh_weights_and_single_actual_guard_are_retained(self):
        support = self.fixture['support']
        self.assertLess(min(support['raw_lambda']), 0)
        self.assertTrue(support['guard_backend_attempted'])
        self.assertFalse(support['discovery']['backend_attempted'])
        self.assertEqual(support['accepted_source'], 'GUARD_BACKEND')
        self.assertTrue(all(v >= 0 for v in support['weights']))

    def test_selected_guard_multiplier_cannot_be_made_negative(self):
        support = copy.deepcopy(self.fixture['support'])
        support['weights'][0] = -1e-300
        with self.assertRaises(ValueError):
            self.verify(support)


if __name__ == '__main__':
    unittest.main()
