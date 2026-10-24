"""Only declared computation clocks may differ; physical values remain literal."""
import re
import unittest
from verify import unchanged_events


TOKEN = re.compile(rb'("whole_s":)([0-9.]+)')
ORIGINAL = b'{"origin":1005.0,"H_s":0,"rhs_revision":0,"a":[-0.0,1.0],"whole_s":0.1}\n'


class Literal(unittest.TestCase):
    def reject(self, value):
        with self.assertRaises(ValueError):
            unchanged_events([ORIGINAL], [value], TOKEN)

    def test_computation_duration_can_change(self):
        unchanged_events([ORIGINAL], [ORIGINAL.replace(b'0.1}', b'3.0}')], TOKEN)

    def test_observation_clock_cannot_change(self):
        self.reject(ORIGINAL.replace(b'1005.0', b'1008.0'))

    def test_H_cannot_change(self):
        self.reject(ORIGINAL.replace(b'"H_s":0', b'"H_s":1'))

    def test_current_RHS_version_cannot_change(self):
        self.reject(ORIGINAL.replace(b'"rhs_revision":0', b'"rhs_revision":1'))

    def test_original_row_signed_zero_is_not_numeric_equality(self):
        self.reject(ORIGINAL.replace(b'-0.0', b'0.0'))

    def test_missing_final_event_is_not_complete(self):
        with self.assertRaises(ValueError):
            unchanged_events([ORIGINAL], [], TOKEN)


if __name__ == '__main__':
    unittest.main()
