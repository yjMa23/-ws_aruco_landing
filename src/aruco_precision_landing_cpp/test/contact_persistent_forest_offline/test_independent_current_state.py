import copy
import unittest
from fractions import Fraction as F
import independent_current_state as m

class IndependentCurrentState(unittest.TestCase):
    def axis(self):
        return dict(curve=dict(kind=m.KIND,reference=1009.65,mean_pva=[1.,.125,.25]),current_time=1009.65,current_lower=[.99,.12,.24],current_upper=[1.01,.13,.26],physical_jerk_cap=.5)
    def test_exact_polynomial_and_both_signed_remainders(self):
        a=self.axis();c=a['curve'];t=F(1,4)
        self.assertEqual(m.reference(c,1009.65,0,(t,t)),(1+F(1,8)*t+F(1,8)*t*t,)*2)
        for d in range(3):
            lo,hi=m.error(a,1009.65,d,(0,1));self.assertLess(lo,0);self.assertGreater(hi,0)
    def test_non_aligned_age_and_age_one_plus_horizon_one(self):
        a=self.axis();h=m.elapsed(a['curve'],1009.72337,(0,1));self.assertEqual(h[0],F(1009.72337)-F(1009.65))
        self.assertEqual(m.elapsed(a['curve'],1010.65,(1,1)),(F(2),F(2)))
        for d in range(3):self.assertLess(m.error(a,1010.65,d,(0,1))[0],m.error(a,1010.65,d,(0,1))[1])
    def test_zero_jerk_and_zero_initial_error(self):
        a=self.axis();a['current_lower']=a['curve']['mean_pva'][:];a['current_upper']=a['current_lower'][:];a['physical_jerk_cap']=0.
        for d in range(3):self.assertEqual(m.error(a,1009.65,d,(0,1)),(0,0))
    def test_invalid_domain_kind_and_age_are_rejected(self):
        a=self.axis()
        for origin,period in [(1009.,(0,1)),(1010.651,(0,1)),(1009.65,(-.1,0)),(1009.65,(1,0))]:
            with self.assertRaises(AssertionError):m.reference(a['curve'],origin,0,period)
        a['curve']['kind']='unknown'
        with self.assertRaises(AssertionError):m.means(a['curve'])
    def test_wrong_center_bounds_jerk_and_clock_are_rejected(self):
        changes=[('current_time',1009.),('physical_jerk_cap',-.1),('current_lower',[2.,.12,.24]),('current_upper',[1.02,.13,.26])]
        for key,value in changes:
            a=self.axis();a[key]=value
            with self.assertRaises(AssertionError):m.error(a,1009.65,0,(0,1))
        a=self.axis();a['curve']['mean_pva'][0]=float('nan')
        with self.assertRaises(AssertionError):m.error(a,1009.65,0,(0,1))
if __name__=='__main__':unittest.main()
