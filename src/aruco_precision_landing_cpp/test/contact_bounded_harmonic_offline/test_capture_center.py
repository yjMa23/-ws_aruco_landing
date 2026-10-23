import copy,unittest
from fractions import Fraction as F
import numpy as np
from bounded_harmonic import solve_channel
from capture_center import centered_channel,forecast,square_root_up
from verify_forecast_consistency import check


class CaptureCenterTest(unittest.TestCase):
    def channel(self):
        times=np.arange(12)*.05
        return solve_channel(times.tolist(),(.2+.1*times).tolist(),.01,0,float(times[-1]))
    def test_only_intercept_changes_and_derivatives_remain_identical(self):
        old=self.channel();old_copy=copy.deepcopy(old);new=centered_channel(old,.55)
        self.assertEqual(old,old_copy)
        self.assertEqual(new['nominal']['coefficient'][1:],old['nominal']['coefficient'][1:])
        np.testing.assert_array_equal(new['mean'][1:],old['mean'][1:])
        self.assertAlmostEqual(new['mean'][0][0],(old['lower'][0][0]+old['upper'][0][0])/2,places=13)
        for k in range(3):self.assertAlmostEqual(new['mean'][0][k]-old['mean'][0][k],new['offset'],places=13)
    def test_exact_square_root_is_never_rounded_inward(self):
        for value in [F(0),F(1,10**20),F(2),F(1234567,2**67)]:
            result=square_root_up(value);self.assertGreaterEqual(F(result)**2,value)
    def test_full_trajectory_and_exact_box_cover(self):
        channels=[]
        for i in range(5):
            c=self.channel();c['channel']=i
            if i<3:c.update(centered_channel(c,.55))
            channels.append(c)
        output=forecast(channels)
        for k,row in enumerate(output):
            check(channels,row,k)
            radius=[max(abs(F(c['lower'][0][k])-F(c['mean'][0][k])),abs(F(c['upper'][0][k])-F(c['mean'][0][k])))for c in channels[:3]]
            self.assertGreaterEqual(F(row['bounds'][0])**2,sum((r*r for r in radius),F(0)))
    def test_invalid_or_incomplete_translation_rejected(self):
        c=self.channel();c['complete']=False
        with self.assertRaises(ValueError):centered_channel(c,.55)
        c['complete']=True;c['channel']=3
        with self.assertRaises(ValueError):centered_channel(c,.55)


if __name__=='__main__':unittest.main()
