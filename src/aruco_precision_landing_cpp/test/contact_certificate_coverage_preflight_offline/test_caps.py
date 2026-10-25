"""An effective source requires cap/product consequences, not merely valid cheap proposals."""
from copy import deepcopy
from fractions import Fraction as F
import math
import unittest
from coverage_caps import contract,comparison


def spec():return dict(harmonic=True,amplitude=.5,radius=.2,scale=[1.,1.,1.,1.,2.,2.,1.])


class Caps(unittest.TestCase):
    def test_original_hypotenuse_and_product_formula_are_outward_not_replaced_by_box(self):
        r=contract(spec(),[[.1,.1],[.15,.15]]);self.assertGreaterEqual(F(r['amplitude'])**2,F(.1)**2+F(.15)**2);self.assertLess(r['amplitude'],.181);self.assertGreaterEqual(F(r['beta'][0]),F(.2)*F(.1)/2);self.assertGreaterEqual(F(r['beta'][1]),F(.2)*F(.15)/2)

    def test_valid_unitbox_can_weaken_both_amplitude_and_future_product_rhs(self):
        r=comparison(spec(),[[.1,.1],[.1,.1]],[[1.,1.],[1.,1.]]);self.assertFalse(r['not_weaker']);self.assertGreater(F(r['amplitude_increase_exact']),0);self.assertTrue(all(F(v)>0 for v in r['beta_increase_exact']));self.assertIsNone(r['real_new_producer_encoding_cost']);self.assertFalse(r['all_causal_P_RHS_updates_qualified'])

    def test_amplitude_clip_does_not_hide_product_weakening(self):
        s=spec();s['amplitude']=.01;r=comparison(s,[[.1,.1],[.1,.1]],[[.2,.2],[.2,.2]]);self.assertEqual(F(r['amplitude_increase_exact']),0);self.assertFalse(r['not_weaker'])

    def test_same_current_P_and_identical_bounds_remain_neutral_with_zero_and_subnormal_inputs(self):
        for bound in (0.,math.nextafter(0.,1.),.1,1.):
            r=comparison(spec(),[[bound,bound]]*2,[[bound,bound]]*2);self.assertTrue(r['not_weaker']);self.assertTrue(r['candidate']['not_original_causal_pre_cap_P'])

    def test_ranges_are_clipped_to_original_unitbox_and_no_parent_state_is_invented(self):
        r=contract(spec(),[[2.,3.],[4.,5.]]);self.assertEqual(r['ranges'],[[-1.,1.],[-1.,1.]]);self.assertEqual(r['amplitude'],.5)

    def test_bad_ranges_nonfinite_scale_or_physical_prior_are_rejected(self):
        for key,value in (('harmonic',False),('radius',-.1),('amplitude',math.nan),('scale',[1.]*6)):
            s=spec();s[key]=value
            with self.assertRaises((ValueError,OverflowError)):contract(s,[[.1,.1]]*2)
        for values in ([[math.nan,.1],[.1,.1]],[[-2.,-2.],[.1,.1]]):
            with self.assertRaises((ValueError,OverflowError)):contract(spec(),values)
