"""Real first complete group, unused diagnostic bytes, and full global cost STOP."""
import base64
import copy
import json
import lzma
from pathlib import Path
import unittest
from reader import old, integer, wire, timing_gate


class RealFixture(unittest.TestCase):
    def setUp(self):
        with lzma.open(Path(__file__).parent/'fixtures/live_cost_and_unused_diagnostic.json.xz', 'rt') as stream:
            self.f = json.load(stream)

    def test_global_cost_fails_fixed_gate(self):
        self.assertFalse(timing_gate(self.f['summary'])); self.assertEqual(self.f['summary']['math_ms'], 93.932246)
        self.assertEqual((self.f['summary']['models'], self.f['summary']['groups'], self.f['summary']['obligations']), (275, 132, 670))

    def test_upper_kernel_cannot_replace_complete_transaction(self):
        s = copy.deepcopy(self.f['summary']); s['math_ms'] = self.f['cost']['upper_inclusive_ms']
        with self.assertRaises(ValueError):
            timing_gate(s)

    def test_real_first_group_full_row_certificate(self):
        r = self.f['first_group_records'][-1]; p = r['proofs'][0]
        self.assertEqual(old.certificate(self.f['model'], self.f['query'], p), old.number(r['upper']))

    def test_real_first_group_strict_point_by_independent_integer_arithmetic(self):
        r = integer.audit(dict(models=[self.f['model']]), self.f['first_group_records'])
        self.assertTrue(r['pass_independent_integer_points']); self.assertGreater(r['lower_requests_checked'], 0)

    def test_real_unused_diagnostic_encoding_is_retained(self):
        body = base64.b64decode(self.f['actual_unused_zero_query_cbor_base64']); x = wire.decode(body)
        self.assertEqual(x['record'], 'prefix_event'); self.assertEqual(x['value']['record'], 'current_query_proof')
        self.assertTrue(any(q.get('fallback', {}).get('max_violation', 0) is None for q in x['value']['supports']))

    def test_component_cannot_register_source_success(self):
        s = self.f['summary']; s['source_gate_pass'] = True
        with self.assertRaises(ValueError):
            timing_gate(s)


if __name__ == '__main__':
    unittest.main()
