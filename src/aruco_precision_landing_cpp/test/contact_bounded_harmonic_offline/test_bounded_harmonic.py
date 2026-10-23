"""Small mathematical counterexamples; no calibration/controller data."""
import math
import unittest
from fractions import Fraction as Q
import numpy as np
from bounded_harmonic import angles,bound,basis,constraints,solve_channel,trajectory

class BoundedHarmonicTest(unittest.TestCase):
    def test_dual_box_residual_covers_nonstationary_candidate(self):
        a=np.array([[1.],[-1.]]);b=np.array([2.,0.])
        self.assertGreaterEqual(bound(a,b,[3.],[[0,.9]],[1.]),Q(2))
        self.assertLessEqual(bound(a,np.array([-1.,-1.]),[3.],[[0,1.],[1,1.]]),Q(1))
        self.assertEqual(bound(a,np.array([-1.,-1.]),[3.],[[0,1.],[1,1.]]),Q(1))
        with self.assertRaises(ValueError):bound(a,b,[3.],[[0,-1.]],[1.])
        with self.assertRaises(ValueError):bound(a,b,[3.],[[0,1.],[0,1.]],[1.])
    def test_linear_truth_and_causal_rejection(self):
        t=np.arange(20)*.05;v=.1+.2*t
        out=solve_channel(t.tolist(),v.tolist(),.01,0,float(t[-1]))
        self.assertTrue(out['complete'])
        for k,tau in enumerate([.05,.25,1.]):
            self.assertLessEqual(out['lower'][0][k],.1+.2*(t[-1]+tau))
            self.assertGreaterEqual(out['upper'][0][k],.1+.2*(t[-1]+tau))
        with self.assertRaises(ValueError):solve_channel(t.tolist(),v.tolist(),.01,0,.5)
        with self.assertRaises(ValueError):solve_channel([0.,.1,.1,.2],[0.]*4,.01,0,.2)
    def test_frequency_outer_set_and_budget(self):
        t=np.linspace(0.,2.,20);y=.1*np.sin(.73*t+.4)
        out=solve_channel(t.tolist(),y.tolist(),.03,2,2.,max_depth=3)
        self.assertTrue(out['complete'])
        for k,tau in enumerate([.05,.25,1.]):
            self.assertLessEqual(out['lower'][0][k],.1*math.sin(.73*(2.+tau)+.4))
            self.assertGreaterEqual(out['upper'][0][k],.1*math.sin(.73*(2.+tau)+.4))
        tiny=solve_channel(t.tolist(),y.tolist(),.03,2,2.,max_nodes=1)
        self.assertFalse(tiny['complete']);self.assertEqual(tiny['reason'],'BUDGET_EXHAUSTED')
    def test_actual_pose_order_and_chart(self):
        r,p=.12,-.08;sr,cr=math.sin(r/2),math.cos(r/2);sp,cp=math.sin(p/2),math.cos(p/2)
        np.testing.assert_allclose(angles([-sr*cp,cr*cp,-sr*sp,cr*sp]),[r,p],atol=1e-15)
        with self.assertRaises(ValueError):angles([2.,0.,0.,0.])
    def test_rotation_rate_ball(self):
        channels=[]
        for i in range(5):
            mean=np.zeros((3,3));mean[0]=.1*i;mean[1]=.02*i
            channels.append(dict(complete=True,mean=mean.tolist(),lower=(mean-.001).tolist(),upper=(mean+.001).tolist()))
        out=trajectory(channels)
        self.assertEqual(len(out),3);self.assertAlmostEqual(np.linalg.norm(out[0]['q']),1.)
        self.assertGreaterEqual(out[0]['bounds'][3],.00208-1e-15)

if __name__=='__main__':unittest.main()
