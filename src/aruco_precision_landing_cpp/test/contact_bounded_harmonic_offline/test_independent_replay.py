import unittest
from fractions import Fraction
import numpy as np
from bounded_harmonic import solve_channel
from independent_replay import exact,channel_replay

class IndependentReplayTest(unittest.TestCase):
    def test_nonstationary_and_corrupt_dual(self):
        a=np.array([[1.],[-1.]]);b=np.array([2.,0.])
        self.assertGreaterEqual(exact(a,b,[3.],[[0,.5]],np.array([1.])),Fraction(2))
        with self.assertRaises(AssertionError):exact(a,b,[3.],[[2,1.]],np.array([1.]))
        with self.assertRaises(AssertionError):exact(a,b,[3.],[[0,-1.]],np.array([1.]))
    def test_valid_linear_and_tightened_support_rejected(self):
        times=np.arange(12)*.05;values=.2+.1*times
        result=solve_channel(times.tolist(),values.tolist(),.01,0,float(times[-1]))
        channel_replay(times.tolist(),values.tolist(),float(times[-1]),result,0.)
        result['nodes'][0]['support'][0]['upper']-=.01
        with self.assertRaises(AssertionError):channel_replay(times.tolist(),values.tolist(),float(times[-1]),result,0.)
    def test_false_prune_rejected(self):
        times=np.arange(12)*.05;values=np.zeros(12)
        result=solve_channel(times.tolist(),values.tolist(),.01,0,float(times[-1]))
        result['nodes'][0].update(kind='EXACT_DUAL_PRUNED',dual=[[0,1.]],lower=.1)
        with self.assertRaises(AssertionError):channel_replay(times.tolist(),values.tolist(),float(times[-1]),result,0.)

if __name__=='__main__':unittest.main()
