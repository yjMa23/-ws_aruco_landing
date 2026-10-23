import io
import struct
import unittest
from independent_replay import record


class QualifiedRecordGuards(unittest.TestCase):
    def test_full_201_and_final_value_are_read(self):
        raw=struct.pack('<II',600,201)+struct.pack('<4824d',*range(4824))
        data=record(io.BytesIO(raw),600,24,{0,201})
        self.assertEqual(data.shape,(201,24));self.assertEqual(data[-1,-1],4823)

    def test_bad_count_identity_truncation_and_nan_rejected(self):
        for raw in [b'',struct.pack('<II',0,200),struct.pack('<II',1,201),
                    struct.pack('<II',0,201)+bytes(201*24*8-1),
                    struct.pack('<II',0,201)+struct.pack('<d',float('nan'))+bytes(201*24*8-8)]:
            with self.assertRaises(ValueError):record(io.BytesIO(raw),0,24,{0,201})


if __name__=='__main__':unittest.main()
