import unittest
import numpy as np
from evaluate_development import truth,motion,errors


class Evaluation(unittest.TestCase):
    def test_truth_coasting_and_analytic_derivatives(self):
        profile={'scene':'combined','vx':.1,'vy':-.2,'vz':.03}
        for name in ['heave','roll','pitch']:profile.update({name+'_amp':.02,name+'_freq':1.2,name+'_phase':.3})
        job={'first_body':[1.,2.,-3.],'first_velocity':[.2,.1,-.1],'first_time':1000.05};h=1e-4;t=1001.;left=truth(profile,t-h,job);middle=truth(profile,t,job);right=truth(profile,t+h,job);np.testing.assert_allclose((right[:,0]-left[:,0])/(2*h),middle[:,1],atol=1e-9,rtol=0);np.testing.assert_allclose((right[:,1]-left[:,1])/(2*h),middle[:,2],atol=1e-9,rtol=0);self.assertAlmostEqual(middle[0,0],.1-1.-.2*.95)

    def test_ideal_matching_curve_and_containment(self):
        value=np.array([[0.,0.,0.]]*3+[[.2,.1,.03],[.1,-.2,.04],[-.15,.25,-.02]]);point={'native_mean_value_d1_d2':value.tolist(),'native_lower_value_d1_d2':(value-.01).tolist(),'native_upper_value_d1_d2':(value+.01).tolist()};error,slack,metrics,feet,alpha=errors(point,value);np.testing.assert_array_equal(error,np.zeros((6,3)));self.assertGreater(slack.min(),0.);np.testing.assert_allclose(metrics,[0.]*4,atol=1e-15);np.testing.assert_allclose(feet,[0.]*4,atol=1e-15);self.assertEqual(alpha,0.)


if __name__=='__main__':unittest.main()
