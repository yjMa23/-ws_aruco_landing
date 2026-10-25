"""The final L and a future point must not appear in an earlier request."""
from fractions import Fraction as F
import unittest
from coverage_availability import lower_from_available


class Availability(unittest.TestCase):
    def test_empty_ledger_is_unknown_not_zero_or_final_lower(self):
        q=[dict(q=[1.,-2.],constant_interval=[.1,.1])];self.assertIsNone(lower_from_available(q,{}));self.assertEqual(lower_from_available(q,{(0,0):[[.2,.3],[.4,.5]]}),F(.1)+F(.2)-2*F(.5))

    def test_past_point_is_revalued_only_in_current_direction(self):
        points={(0,0):[[.2,.3],[.4,.5]]};self.assertEqual(lower_from_available([dict(q=[-1.,0.],constant_interval=[0.,0.])],points),-F(.3))

    def test_mismatched_dimension_or_nonfinite_cannot_create_lower(self):
        with self.assertRaises(ValueError):lower_from_available([dict(q=[1.],constant_interval=[0.,0.])],{(0,0):[[0,0],[0,0]]})
        with self.assertRaises((ValueError,OverflowError)):lower_from_available([dict(q=[float('nan')],constant_interval=[0.,0.])],{(0,0):[[0,0]]})
