import math,unittest
from fractions import Fraction as F
import numpy as np
from independent_intervals import I,sincos,machin_bounds


class IndependentMath(unittest.TestCase):
    def test_rational_machin_bracket(self):
        low,high=machin_bounds();pi2=float.fromhex('0x1.921fb54442d18p+0')
        self.assertLess(F(pi2),low/2);self.assertLess(high/2,F(math.nextafter(pi2,math.inf)))
    def test_vector_interval_trig_and_bad_divisor(self):
        values=np.linspace(-93,93,2049);a,b=sincos(I(values));self.assertTrue(np.all(a.lo<=np.sin(values)));self.assertTrue(np.all(a.hi>=np.sin(values)));self.assertTrue(np.all(b.lo<=np.cos(values)));self.assertTrue(np.all(b.hi>=np.cos(values)))
        with self.assertRaises(AssertionError):I(1.)/I(-1.,1.)


if __name__=='__main__':unittest.main()
