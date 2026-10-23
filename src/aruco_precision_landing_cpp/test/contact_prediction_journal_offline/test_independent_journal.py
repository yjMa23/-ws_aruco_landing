import io
import json
import math
import struct
import unittest
import independent_journal as j


def packet(tag, payload):
    return j.MAGIC + bytes([tag]) + len(payload).to_bytes(4, "little") + payload


class IndependentJournalTest(unittest.TestCase):
    def test_float_widths_negative_zero_and_integer_limits(self):
        for code, fmt, number in [(25, ">e", -0.0), (26, ">f", 1.25), (27, ">d", 1e-300)]:
            value = j.Cbor(bytes([224 + code]) + struct.pack(fmt, number)).value()
            self.assertEqual(struct.pack(">d", value), struct.pack(">d", number))
        self.assertEqual(j.Cbor(b"\x1b" + b"\xff" * 8).value(), (1 << 64) - 1)
        self.assertEqual(j.Cbor(b"\x3b\x7f" + b"\xff" * 7).value(), -(1 << 63))
        self.assertEqual(j.Cbor(b"\x63\xe7\x94\xb2").value(), "甲")

    def test_known_cbor_record_and_literal_trajectory(self):
        proof = b"\xa2\x66record\x65proof\x61x\xf9\x80\x00"
        tag, payload, result = next(j.records(io.BytesIO(packet(0, proof))))
        self.assertEqual((tag, payload), (0, proof))
        self.assertEqual(result["record"], "proof")
        self.assertTrue(math.copysign(1., result["x"]) < 0)
        frame = b'{"record":"frame","x":0.0}'
        self.assertEqual(next(j.records(io.BytesIO(packet(1, frame))))[2], json.loads(frame))

    def test_truncation_lengths_tags_magic(self):
        wire = packet(1, b'{"record":"frame"}')
        for cut in list(range(8)) + list(range(9, len(wire))):
            with self.assertRaises(ValueError):
                list(j.records(io.BytesIO(wire[:cut])))
        for wire in [b"WRONG001", packet(2, b"x"), packet(0, b""),
                     j.MAGIC + b"\x00" + (j.MAX_PAYLOAD + 1).to_bytes(4, "little")]:
            with self.assertRaises(ValueError):
                list(j.records(io.BytesIO(wire)))
        self.assertEqual(list(j.records(io.BytesIO(j.MAGIC))), [])

    def test_reject_nonproducer_cbor_and_malformed_values(self):
        for value in [b"\xff", b"\x5f\xff", b"\x40", b"\xc0\x00", b"\xf7", b"\xf9\x7c\x00",
                      b"\xa2\x61a\x00\x61a\x00", b"\xa1\x00\x00", b"\x61\xff", b"\x81", b"\x3b" + b"\xff" * 8]:
            with self.assertRaises((ValueError, UnicodeError)):
                j.Cbor(value).value()
        for tag, payload in [(0, b"\xa0\x00"), (1, b"[]"), (1, b'{"record":"proof"}'),
                             (0, b"\xa1\x66record\x65frame"), (1, b'{"record":"frame","x":NaN}'),
                             (1, b'{"record":"frame","x":1e999}'),
                             (1, b'{"record":"frame","record":"summary"}')]:
            with self.assertRaises(ValueError):
                j.payload_value(tag, payload)

    def test_depth_guard_before_cbor_recursion(self):
        value = j.Cbor(b"\x81" * 64 + b"\x00").value()
        self.assertEqual(j.shape(value), 64)
        for count in [65, 10000]:
            with self.assertRaises(ValueError):
                j.Cbor(b"\x81" * count + b"\x00").value()
            with self.assertRaises(ValueError):
                j.payload_value(1, b"[" * count + b"0" + b"]" * count)

    def test_type_bits_order_and_missing_fields_are_not_masked(self):
        for a, b in [(True, 1), (1, 1.), (-0., 0.), ({"x": 1}, {}),
                     ({"a": 1, "b": 2}, {"b": 2, "a": 1}), ([1], [1, 2])]:
            with self.assertRaises(ValueError):
                j.exact(a, b)
        j.exact({"a": [None, False, -0., 2]}, {"a": [None, False, -0., 2]})


if __name__ == "__main__":
    unittest.main()
