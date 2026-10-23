import unittest
from fractions import Fraction as F
import numpy as np
from verify_capture_exclusion import down,leverage,normal,solve


class CaptureExclusionTest(unittest.TestCase):
    def test_exact_linear_witness(self):
        matrix=[[2,1],[1,3]];error=[F(1,10),F(2,10)];result=solve(matrix,error)
        self.assertEqual(result,[F(1,50),F(3,50)])
        self.assertEqual(sum((a*b for a,b in zip(error,result)),F(0)),F(7,500))
    def test_unit_normal_is_exact_and_sign_invariant(self):
        q=[.3,.4,-.2,.7];n=normal(q);self.assertEqual(sum(x*x for x in n),1);self.assertEqual(n,normal([-v for v in q]))
    def test_leverage_matches_linear_prediction_variance(self):
        times=np.linspace(1000,1002,41);now=1002.;x=np.c_[np.ones(41),times-1001.];query=np.array([1.,1.])
        expected=query@np.linalg.inv(x.T@x)@query
        self.assertAlmostEqual(float(leverage(times,now)),expected,places=13)
        self.assertGreater(leverage(times,1003),leverage(times,now))
    def test_downward_certificate(self):
        value=F(1,10);lower=down(value);self.assertLessEqual(F(lower),value)
        self.assertGreater(F(np.nextafter(lower,np.inf)),value)


if __name__=='__main__':unittest.main()
