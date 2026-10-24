"""Small actual failure projection; no replay of the stopped backend."""
from copy import deepcopy
import json
import lzma
from pathlib import Path
import unittest
from audit_live_failure import audit_fixture


class LiveFailure(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with lzma.open(Path(__file__).parent/'fixtures/live_negative_discovery.json.xz', 'rt') as stream:
            cls.fixture = json.load(stream)

    def test_original_negative_and_same_query_old_positive_proof(self):
        result = audit_fixture(self.fixture)
        self.assertEqual((result['leaf'], result['revision'], result['group']), (186, 34, 11))
        self.assertEqual(result['negative_weights'][0]['canonical'], 348)
        self.assertEqual(result['negative_weights'][0]['value'], -2.434551566989025e-11)
        self.assertLess(result['old_nonnegative_gap'], 1e-7)

    def test_cannot_hide_negative_raw(self):
        x = deepcopy(self.fixture); x['failure']['support']['library_weights'][348] = 0.
        with self.assertRaises(ValueError):
            audit_fixture(x)

    def test_old_point_must_satisfy_full_original_rows(self):
        x = deepcopy(self.fixture); x['original_query']['point_exact'][0] = '2'
        with self.assertRaises(ValueError):
            audit_fixture(x)

    def test_old_direction_is_not_a_substitute(self):
        x = deepcopy(self.fixture); x['original_query']['q'][0] += .1
        with self.assertRaises(ValueError):
            audit_fixture(x)


if __name__ == '__main__':
    unittest.main()
