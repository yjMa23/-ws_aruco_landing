from fractions import Fraction as F
import unittest
from make_inputs import shifted_error,I
class Alignment(unittest.TestCase):
    def test_world_addition_roundoff(self):
        lo,hi=shifted_error(['0','0'],I(.01)+I(.03),.04);actual=F(.01)+F(.03)-F(.04)
        self.assertLessEqual(F(lo),actual);self.assertGreaterEqual(F(hi),actual)
    def test_exact_clock_reference_shift(self):
        t=F(1000.)+F(.05)-F(999.);nominal=I(.01)+I(.2)*(I(1000.)+I(.05)-I(999.));stored=.01+.2*float(t);lo,hi=shifted_error(['-1/1000','1/500'],nominal,stored);shift=F(.01)+F(.2)*t-F(stored)
        self.assertLessEqual(F(lo),F(-1,1000)+shift);self.assertGreaterEqual(F(hi),F(1,500)+shift)

class RateFrame(unittest.TestCase):
    def test_original_guard_angular_envelope_is_preserved(self):
        from make_inputs import deck_rate_radius
        radius=deck_rate_radius([.1,.1,.1,.2],[.3,-.4,0.])
        import math
        self.assertGreaterEqual(radius,.2+2*math.sin(.05)*.5)

if __name__=='__main__':unittest.main()
