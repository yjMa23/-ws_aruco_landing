"""Keep the actual first-screen failure under the unchanged tightness gate."""
import json
import lzma
from pathlib import Path
import unittest
from verify_direction import verify


class NativeRollRegression(unittest.TestCase):
    def test_actual_feasible_primal_still_does_not_certify_required_gap(self):
        with lzma.open(Path(__file__).parent/'fixtures/native_roll_screen.json.xz', 'rt') as stream:
            result = verify(json.load(stream))
        self.assertFalse(result['pass'])
        self.assertEqual(result['reason'], 'TIGHTNESS_GAP')
        self.assertGreater(result['gap'], 1e-7)
        self.assertIsNotNone(result['lower'])
        self.assertEqual(result['raw_negative_multipliers'], 0)


if __name__ == '__main__':
    unittest.main()
