import unittest
from fractions import Fraction as F
from independent_reference import KIND,ANCHORS,coefficients,interval,scalar,evaluate

class IndependentReference(unittest.TestCase):
    def curve(self,values):return {'kind':KIND,'anchors':[.05,.25,1.],'reference':1000.,'centers':values}
    def test_exact_endpoint_system_proves_C2(self):
        c=self.curve([[1.,2.,-.5],[-.25,.5,.125],[.25,-.75,.5]]);values=tuple(tuple(map(F,r))for r in c['centers'])
        for piece in range(2):
            for d in range(3):
                for side in range(2):self.assertEqual(evaluate(coefficients(values,piece,d),ANCHORS[piece+side]),values[d][piece+side])
        for d in range(3):self.assertEqual(evaluate(coefficients(values,0,d),ANCHORS[1]),evaluate(coefficients(values,1,d),ANCHORS[1]))
    def test_constant_and_affine_have_exact_ranges(self):
        c=self.curve([[5.,5.,5.],[0.,0.,0.],[0.,0.,0.]])
        self.assertEqual(interval(c,0,0,1),(F(5),F(5)))
        for d in range(1,7):self.assertEqual(interval(c,d,0,1),(F(0),F(0)))
        c=self.curve([[.05,.25,1.],[1.,1.,1.],[0.,0.,0.]])
        self.assertEqual(interval(c,0,0,1),(F(0),F(1)))
        self.assertEqual(scalar(c,1,F(1,1000)),1)
    def test_high_join_is_one_sided_union(self):
        c=self.curve([[0.,0.,1.],[0.,0.,0.],[0.,0.,0.]])
        lo,hi=interval(c,4,F(.25),F(.25));self.assertLess(lo,-100);self.assertEqual(hi,0)
        self.assertEqual(interval(c,6,0,1),(F(0),F(0)))
    def test_invalid_domain_and_kind_are_rejected(self):
        c=self.curve([[0.]*3]*3)
        for d,left,right in [(7,0,1),(0,-F(1,1000),0),(0,1,0),(0,0,2)]:
            with self.assertRaises(AssertionError):interval(c,d,left,right)
        c['kind']='unregistered'
        with self.assertRaises(AssertionError):scalar(c,0,0)
if __name__=='__main__':unittest.main()
