import copy,unittest
import numpy as np
from bounded_harmonic import trajectory
from verify_forecast_consistency import check


class ForecastConsistencyTest(unittest.TestCase):
    def setUp(self):
        self.channels=[]
        for i in range(5):
            mean=np.array([[.03*i]*3,[.02*(i+1)]*3,[-.01*(i+1)]*3])
            self.channels.append(dict(complete=True,mean=mean.tolist(),lower=(mean-.001).tolist(),upper=(mean+.001).tolist()))
        self.forecast=trajectory(self.channels)[0]
    def test_matrix_derivatives_match_full_nominal_state(self):check(self.channels,self.forecast,0)
    def test_position_and_velocity_injection_rejected(self):
        for field in ['p','v']:
            bad=copy.deepcopy(self.forecast);bad[field][0]+=.01
            with self.assertRaises(AssertionError):check(self.channels,bad,0)
    def test_attitude_rate_and_acceleration_injection_rejected(self):
        for field in ['q','w','alpha']:
            bad=copy.deepcopy(self.forecast);bad[field][1]+=.01
            with self.assertRaises(AssertionError):check(self.channels,bad,0)
    def test_nonunit_quaternion_rejected_before_normalization(self):
        bad=copy.deepcopy(self.forecast);bad['q']=[2.*v for v in bad['q']]
        with self.assertRaises(AssertionError):check(self.channels,bad,0)


if __name__=='__main__':unittest.main()
