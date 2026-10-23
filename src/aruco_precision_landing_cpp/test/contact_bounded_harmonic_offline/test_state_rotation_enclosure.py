import copy,itertools,unittest
from fractions import Fraction as F
import numpy as np
from scipy.spatial.transform import Rotation
from bounded_harmonic import angles,bound
from lifted_enclosure import solve
from state_rotation_enclosure import RHO,angle_noise,combined_dual,predict,update_support
from verify_forecast_consistency import check


class StateRotationEnclosureTest(unittest.TestCase):
    def test_original_cube_corners_and_state_dependence(self):
        level=Rotation.from_quat([1.,0.,0.,0.]);rho=np.sqrt(3)*.003
        for r,p in itertools.product([-.35,0.,.35],repeat=2):
            truth=level*Rotation.from_rotvec([r,0,0])*Rotation.from_rotvec([0,p,0])
            for noise in itertools.product([-rho,0.,rho],repeat=3):
                measured=Rotation.from_rotvec(noise)*truth;q=measured.as_quat();observed=angles(np.roll(q,1))
                epsilon=angle_noise(*observed)
                self.assertLessEqual(abs(observed[0]-r),epsilon[0]+2e-10)
                self.assertLessEqual(abs(observed[1]-p),epsilon[1]+2e-10)
                self.assertTrue(all(0<e<.010 for e in epsilon))
        self.assertLess(angle_noise(0.,0.)[0],angle_noise(.3,.3)[0])
        self.assertGreaterEqual(F(RHO)**2,3*F(.003)**2)
    def test_invalid_domain_rejected(self):
        for pair in [(float('nan'),0.),(.4,0.),(0.,.4)]:
            with self.assertRaises(ValueError):angle_noise(*pair)
    def test_rhs_update_keeps_analytic_support(self):
        proof=dict(lower=-1.,upper=1.,dual=[[[1,1.]],[[0,1.]]])
        new=update_support(proof,[1.,1.],[.5,.25])
        self.assertEqual(new['lower'],-.25);self.assertEqual(new['upper'],.5)
        self.assertEqual(proof['upper'],1.)
    def test_empty_rhs_needs_exact_combined_certificate(self):
        dual=combined_dual([[[0,.5]],[[1,.5]]]);a=np.array([[1.],[-1.]])
        self.assertEqual(bound(a,np.array([-.1,-.1]),[2.],dual),F(.1))
        self.assertLessEqual(bound(a,np.array([1.,1.]),[2.],dual),0)
    def test_full_curve_and_original_parent_unchanged(self):
        times=np.linspace(0.,1.,12).tolist();values=[.03*np.sin(.7*t)for t in times]
        job=dict(times=times,values=[values]*5,noise=[.01]*5,origin=1.)
        channels=[solve(times,values,.01,i,1.,max_depth=1)for i in range(5)];snapshot=copy.deepcopy(channels)
        result=predict(job,channels);self.assertTrue(result['complete']);self.assertEqual(channels,snapshot)
        for k,point in enumerate(result['forecast']):check(result['channels'],point,k)
        for old,new in zip(channels[:3],result['channels'][:3]):
            self.assertEqual(old['lower'],new['lower']);self.assertEqual(old['upper'],new['upper'])


if __name__=='__main__':unittest.main()
