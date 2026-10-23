import copy,unittest
from fractions import Fraction as F
from verify_forest import cert,faces,verify_extra,iv,bounds
class Reader(unittest.TestCase):
    def test_support_residual_and_phase_normalization(self):
        pool={0:([F(1)],F(-.5)),1:([F(-1)],F(-.5))}
        self.assertEqual(cert({'rows':[0,1],'weights':[1.,1.],'bound':.5},pool,[0.],True),1)
        self.assertEqual(cert({'rows':[0],'weights':[1.],'bound':-.5},pool,[1.]),1)
        with self.assertRaises(AssertionError):cert({'rows':[0,1],'weights':[1.,1.],'bound':.6},pool,[0.],True)
    def test_negative_and_duplicate_weights_rejected(self):
        for ids,weights in [([0],[-1]),([0,0],[1,1])]:
            with self.assertRaises(AssertionError):cert({'rows':ids,'weights':weights,'bound':2.},{0:([F(1)],F(1))},[1.])
    def test_local_faces_exact_and_rhs_damage(self):
        ranges=[[-.5,.5],[-.25,.25]];pairs=faces(ranges,.5);a=[float(v)for q,b in pairs for v in q];b=[float(b)for q,b in pairs];verify_extra(a,b,ranges,.5);bad=b.copy();bad[0]-=.001
        with self.assertRaises(AssertionError):verify_extra(a,bad,ranges,.5)
    def test_high_precision_exact_rational_enclosure(self):
        for v in [F(1,3),F(-1,3),F(2**200+1,2**250+3)]:
            lo,hi=bounds(iv(v));self.assertLessEqual(lo,v);self.assertGreaterEqual(hi,v)
if __name__=='__main__':unittest.main()
