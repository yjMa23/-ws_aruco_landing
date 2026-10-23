import unittest
from fractions import Fraction as F
from verify_forest_recurrence import trig,iv,bounds,mp
class Recurrence(unittest.TestCase):
    def test_contains_direct80_digit_interval_grid_and_offgrid(self):
        for w in [.1,1.55,3.]:
            cache={}
            for s in [0.,.05,.25,1.,3.03,15.,30.,31.,-1.]:
                actual=trig(w,F(s),cache);direct=[mp.iv.sin(iv(w)*iv(s)),mp.iv.cos(iv(w)*iv(s))]
                for a,b in zip(actual,direct):
                    lo,hi=bounds(a);x,y=bounds(b);self.assertLessEqual(lo,x);self.assertGreaterEqual(hi,y)
if __name__=='__main__':unittest.main()
