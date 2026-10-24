"""The old JSON null for an unused zero-query diagnostic cannot mask physical NaN."""
import struct
import unittest
from diagnostic_wire import decode


def cbor(x):
    if isinstance(x, bool):
        return b'\xf5' if x else b'\xf4'
    if isinstance(x, str):
        b = x.encode(); return (bytes([96+len(b)]) if len(b) < 24 else b'\x78'+bytes([len(b)]))+b
    if isinstance(x, (int, float)):
        return b'\xfb'+struct.pack('>d', x)
    if isinstance(x, list):
        return bytes([128+len(x)])+b''.join(cbor(v) for v in x)
    return bytes([160+len(x)])+b''.join(cbor(k)+cbor(v) for k, v in x.items())


class Diagnostic(unittest.TestCase):
    def setUp(self):
        self.x = dict(record='prefix_event', value=dict(record='current_query_proof', supports=[dict(derivative=2, tau=0, backend_attempted=False, q=[0., -0.], fallback=dict(max_violation=float('nan')))]))

    def test_only_original_unused_zero_query_diagnostic_becomes_json_null(self):
        x = decode(cbor(self.x)); self.assertIsNone(x['value']['supports'][0]['fallback']['max_violation'])

    def test_infinity_is_rejected_even_in_diagnostic(self):
        self.x['value']['supports'][0]['fallback']['max_violation'] = float('inf')
        with self.assertRaises(ValueError):
            decode(cbor(self.x))

    def test_nonzero_query_nan_is_rejected(self):
        self.x['value']['supports'][0]['q'][0] = 1.
        with self.assertRaises(ValueError):
            decode(cbor(self.x))

    def test_physical_nonfinite_is_rejected(self):
        self.x['value']['supports'][0]['q'][0] = float('nan')
        with self.assertRaises(ValueError):
            decode(cbor(self.x))

    def test_other_record_does_not_gain_permission(self):
        self.x['record'] = 'upper'
        with self.assertRaises(ValueError):
            decode(cbor(self.x))

    def test_native_backend_query_nan_is_rejected(self):
        self.x['value']['supports'][0]['backend_attempted'] = True
        with self.assertRaises(ValueError):
            decode(cbor(self.x))


if __name__ == '__main__':
    unittest.main()
