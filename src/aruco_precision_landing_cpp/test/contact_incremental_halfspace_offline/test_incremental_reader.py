import unittest
from fractions import Fraction as F
from verify_incremental import certify,iv,bounds

class ExactReader(unittest.TestCase):
    def test_stable_box_and_appended_row_ids(self):
        a=[[F(1)],[F(1)],[F(-1)],[F(1)]];b=[F(.8),F(1),F(1),F(.2)]
        self.assertEqual(certify(a,b,[1],[3],[1]),F(.2))
        self.assertEqual(certify(a,b,[-1],[2],[1]),F(1))

    def test_residual_and_empty_sparse_certificate(self):
        self.assertEqual(certify([],[],[2,-3],[],[]),F(5))
        self.assertEqual(certify([[F(1),F(0)]],[F(.2)],[1,2],[0],[1]),F(.2)+2)

    def test_negative_duplicate_invalid_row_rejected(self):
        for rows,weights in [([0],[-1]),([0,0],[1,1]),([1],[1])]:
            with self.assertRaises(AssertionError):certify([[F(1)]],[F(1)],[1],rows,weights)

    def test_exact_iv_conversion_contains_rational(self):
        for x in [F(1,3),F(-1,3),F(2**70+1,2**100+3)]:
            lo,hi=bounds(iv(x));self.assertLessEqual(lo,x);self.assertGreaterEqual(hi,x)

if __name__=='__main__':unittest.main()
