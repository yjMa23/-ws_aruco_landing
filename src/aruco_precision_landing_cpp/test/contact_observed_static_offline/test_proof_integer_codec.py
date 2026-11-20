"""The compact representation preserves exact proof bytes and rejects malformed packs."""
from hashlib import sha256
import json
import lzma
from pathlib import Path
import struct
import unittest

import proof_integer_codec as codec


def packed(layout, count, columns, lower_width=1, gap_width=1):
    return struct.pack('>IIBB', len(layout), count, lower_width, gap_width)+layout+columns


class ProofIntegerCodecTest(unittest.TestCase):
    def test_exact_plain_integer_columns(self):
        raw = b'{"pairs":[["-0x1","0x2","0x3","0x4"],["0x0","0x1","0x0","0x1"]],"tag":"kept"}'
        layout = b'{"pairs":[{"$proof_interval":0},{"$proof_interval":0}],"tag":"kept"}'
        plain = packed(layout, 2, b'\x02\x00\x03\x00\x05\x00')
        payload = lzma.compress(plain, preset=3)
        self.assertEqual(codec.CODEC, 'XZ3_DYADIC_INTEGER_COLUMNS_CANONICAL_JSON_V1')
        self.assertEqual(codec.compress(raw), payload)
        self.assertEqual(codec.decompress(payload), raw)

    def test_saved_observed_frame_roundtrips_exact_proof_coordinates(self):
        saved = Path(__file__).with_name('defect_inactive_side_original_fixture.json')
        frame = json.loads(saved.read_bytes())['frame']
        raw = json.dumps(frame, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
        restored = codec.decompress(codec.compress(raw))
        self.assertEqual(restored, raw)
        self.assertEqual(sha256(restored).hexdigest(), 'dc209d99ca0c30b2eeb28550ba2c88095a4ec26b9ca61197f153eb2df19a6511')

    def test_rejects_malformed_layout_and_interval_columns(self):
        marker = b'{"$proof_interval":0}'
        good_columns = b'\x02\x03\x05'
        rejected = (
            packed(marker, 1, good_columns)[:-1],
            packed(marker, 1, good_columns)+b'\x00',
            packed(marker, 2**32-1, good_columns),
            packed(marker, 1, good_columns, lower_width=0),
            packed(marker, 1, b'\x02\x03\x00\x05', lower_width=2),
            packed(marker, 1, b'\x71\x03\x05'),
            packed(marker, 1, b'\x02\x04\x02'),
            packed(marker, 0, b''),
            packed(b'[]', 1, good_columns),
            packed(b'{"$proof_interval":false}', 1, good_columns),
            packed(b'{"$proof_interval":1}', 1, good_columns),
            packed(b'{"$proof_interval":0,"extra":0}', 1, good_columns),
            packed(b'{ "$proof_interval":0}', 1, good_columns),
            packed(b'["0x0","0x1","0x0","0x1"]', 0, b''),
        )
        for plain in rejected:
            with self.subTest(plain=plain), self.assertRaises(ValueError):
                codec.decompress(lzma.compress(plain, preset=3))

    def test_rejects_noncanonical_proof_bytes(self):
        rejected = (b'', b'{"b":1,"a":0}', b'{"a":0,"a":0}', b'{}\n', b'NaN',
                    b'{"$proof_interval":0}', b'["-0x0","0x1","0x0","0x1"]',
                    b'["0x2","0x4","0x1","0x1"]', b'["0x2","0x1","0x1","0x1"]',
                    b'["0x1","0x3","0x1","0x1"]')
        for raw in rejected:
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                codec.compress(raw)

    def test_rejects_multiple_truncated_or_oversize_xz_streams(self):
        legal = packed(b'{}', 0, b'')
        payload = lzma.compress(legal, preset=3)
        rejected = (payload+payload, payload+b'\0'*4, payload[:-1], b'not-xz',
                    lzma.compress(legal, format=lzma.FORMAT_ALONE), lzma.compress(legal, preset=9),
                    lzma.compress(b'x'*(2**20+1), preset=3))
        for changed in rejected:
            with self.subTest(length=len(changed)), self.assertRaises(ValueError):
                codec.decompress(changed)

    def test_checks_both_transformed_and_restored_byte_limits(self):
        limit = 2**20
        exact = b'"'+b'x'*(limit-12)+b'"'
        payload = codec.compress(exact)
        self.assertEqual(len(lzma.decompress(payload)), limit)
        self.assertEqual(codec.decompress(payload), exact)
        with self.assertRaises(ValueError):
            codec.compress(b'"'+b'x'*(limit-11)+b'"')
        with self.assertRaises(ValueError):
            codec.compress(b'"'+b'x'*limit+b'"')

        count = 18000
        layout = b'['+b','.join([b'{"$proof_interval":0}']*count)+b']'
        columns = bytes([112])*count+bytes([1])*count+bytes([2])*count
        plain = packed(layout, count, columns)
        self.assertLess(len(plain), limit)
        with self.assertRaises(ValueError):
            codec.decompress(lzma.compress(plain, preset=3))
