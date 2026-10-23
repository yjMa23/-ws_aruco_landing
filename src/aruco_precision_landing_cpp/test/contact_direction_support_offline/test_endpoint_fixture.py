"""Retain an actual rejected discovery and certify its original endpoint witness."""
import copy
import json
import lzma
from pathlib import Path
import unittest
from transfer_current_witness import transfer
from verify_direction import verify_support


class EndpointRegression(unittest.TestCase):
    def test_actual_negative_discovery_is_retained_and_original_witness_is_tight(self):
        with lzma.open(Path(__file__).parent/'fixtures/current_endpoint_transfer.json.xz', 'rt') as stream:
            data = json.load(stream)
        raw = copy.deepcopy(data['record'])
        self.assertFalse(raw['result']['valid'])
        self.assertLess(min(raw['result']['dual']), 0.)
        result = transfer(data['record'], data['model'], data['source'])
        self.assertEqual(result['result']['discovery_result'], raw['result'])
        self.assertEqual(data['record'], raw)
        self.assertTrue(all(x >= 0 for x in result['result']['dual']))
        proof = verify_support(data['model']['problem'], result)
        self.assertTrue(proof['pass'])
        self.assertLessEqual(proof['gap'], 1e-7)


if __name__ == '__main__':
    unittest.main()
