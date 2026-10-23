import unittest
import numpy as np
from evaluate_development import ideal_foot_errors,truth


class Evaluation(unittest.TestCase):
    def test_first_available_time_is_not_the_global_task_epoch(self):
        profile={'scene':'constant','vx':'.4','vy':'-.2','vz':'.1'};job={'first_body':[1.,2.,-5.],'first_velocity':[.1,.2,.3],'first_time':1000.05};actual=truth(profile,1000.05,job);expected=np.array([.4,-.2,.1])*(1000.05-1000.)-np.array(job['first_body']);np.testing.assert_allclose(actual[:3],expected,rtol=0,atol=1e-15)
        future=truth(profile,1000.55,job);np.testing.assert_allclose(future[:3]-actual[:3],(np.array([.4,-.2,.1])-np.array(job['first_velocity']))*.5,rtol=0,atol=1e-14)

    def test_rigid_foot_geometry_identity_and_pure_translation(self):
        zero=np.zeros(6);self.assertTrue(all(abs(x)<1e-16 for x in ideal_foot_errors(zero,zero)));actual=zero.copy();actual[2]=.002;np.testing.assert_allclose(ideal_foot_errors(zero,actual),[.002]*4,atol=1e-16,rtol=0)


if __name__=='__main__':unittest.main()
