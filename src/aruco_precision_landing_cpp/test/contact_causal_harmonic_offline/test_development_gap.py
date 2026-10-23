import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from development_gap import budget,terms


class JointGapTest(unittest.TestCase):
    def test_exact_rotations_on_ellipsoid_boundary(self):
        generator=np.random.default_rng(4821);a=generator.normal(size=(12,12));a=np.diag([.0003]*3+[.002]*3+[.0005]*3+[.002]*3)@a
        shape=a@a.T;rotation=Rotation.from_euler('ZXY',[.8,.15,-.2]);q=np.roll(rotation.as_quat(),1)
        linear,quadratic=terms(shape,q);scale=2.;bound=budget(scale,linear,quadratic)
        for _ in range(240):
            direction=generator.normal(size=12);error=scale*a@(direction/np.linalg.norm(direction));normal=Rotation.from_rotvec(error[6:9]).apply([0,0,1])
            for x,y in [(-.125,-.132),(-.125,.132),(.125,-.132),(.125,.132)]:
                gap=normal@(np.array([x,y,.005])-rotation.inv().apply(error[:3]))
                self.assertLessEqual(abs(gap-.005),bound)
    def test_linear_support_matches_exact_gap_differential(self):
        rotation=Rotation.from_euler('ZXY',[.7,.1,-.2]);shape=np.eye(12)*1e-6
        linear,_=terms(shape,np.roll(rotation.as_quat(),1));normal=rotation.apply([0,0,1]);rows=[]
        for x,y in [(-.125,-.132),(-.125,.132),(.125,-.132),(.125,.132)]:
            h=np.zeros(12);h[:3]=-normal;h[6:9]=np.cross([0,0,1],[x,y,.005]);rows.append(h)
            for j in [0,1,2,6,7,8]:
                error=np.zeros(12);error[j]=1e-7;n=Rotation.from_rotvec(error[6:9]).apply([0,0,1]);g=n@(np.array([x,y,.005])-rotation.inv().apply(error[:3]))
                self.assertAlmostEqual((g-.005)/1e-7,h[j],places=6)
        self.assertAlmostEqual(linear,max(np.sqrt(h@shape@h)for h in rows),places=14)
    def test_zero_scale_and_invalid_data(self):
        self.assertEqual(budget(0.,1.,2.),0.)
        with self.assertRaises(ValueError):budget(-1.,1.,2.)
        with self.assertRaises(ValueError):terms(np.eye(12),[2.,0,0,0])


if __name__=='__main__':unittest.main()
