import unittest
from fractions import Fraction as F
import numpy as np
from evaluate_development import truth,measure


class Evaluation(unittest.TestCase):
    def test_exact_clock_truth_and_derivatives(self):
        profile={'scene':'combined','vx':.1,'vy':-.2,'vz':.03}
        for name in ['heave','roll','pitch']:profile.update({name+'_amp':.02,name+'_freq':1.2,name+'_phase':.3})
        job={'first_body':[1.,2.,-3.],'first_velocity':[.2,.1,-.1],'first_time':1000.05};t=F(1001.2);h=F(1,10000);left=truth(profile,t-h,job);middle=truth(profile,t,job);right=truth(profile,t+h,job);np.testing.assert_allclose((right[:,0]-left[:,0])/float(2*h),middle[:,1],atol=1e-10,rtol=0);np.testing.assert_allclose((right[:,1]-left[:,1])/float(2*h),middle[:,2],atol=1e-10,rtol=0)

    def test_matching_hypothetical_pose_has_zero_errors(self):
        mean=np.array([[0.,0.,0.]]*3+[[.7,.1,.02],[.2,-.3,.04],[-.1,.2,-.03]]);metrics,feet,alpha=measure(mean,mean);np.testing.assert_allclose(metrics,[0.]*4,atol=1e-15);np.testing.assert_allclose(feet,[0.]*4,atol=1e-15);self.assertEqual(alpha,0.)

    def test_combined_vertical_translation_is_added_to_heave(self):
        profile={'scene':'combined','vx':0.,'vy':0.,'vz':.03}
        for name in ['heave','roll','pitch']:profile.update({name+'_amp':.02,name+'_freq':1.2,name+'_phase':.3})
        job={'first_body':[0.,0.,0.],'first_velocity':[0.,0.,0.],'first_time':1000.};with_drift=truth(profile,F(1001.2),job);profile['vz']=0.;without_drift=truth(profile,F(1001.2),job);np.testing.assert_allclose(with_drift[2]-without_drift[2],[.03*1.2,.03,0.],atol=1e-14,rtol=0)


if __name__=='__main__':unittest.main()
