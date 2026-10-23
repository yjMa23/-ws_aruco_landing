import unittest
import numpy as np
from evaluate_development import truth,coefficients


class EvaluationReference(unittest.TestCase):
    def setUp(self):
        self.profile={'scene':'constant','vx':'.15','vy':'-.05','vz':'0'}
        self.first={'first_time':1000.05,'reference':1000.05,'first_body':np.array([.01,-.005,-5.]),'first_velocity':np.array([.2,-.1,0.])}
    def test_coasting_origin_is_first_available_observation(self):
        x,_,_=truth(self.profile,np.array([.5]),self.first)
        np.testing.assert_allclose(x[0,:2,0],[-.025,.025],atol=2e-14,rtol=0)
    def test_parameter_intercept_includes_deck_motion_before_reference(self):
        values,_=coefficients(self.profile,0,self.first)
        self.assertAlmostEqual(float(values[0]),-.0025,delta=2e-14)


if __name__=='__main__':unittest.main()
