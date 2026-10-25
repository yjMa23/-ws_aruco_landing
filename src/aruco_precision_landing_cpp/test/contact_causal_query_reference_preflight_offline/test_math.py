"""Published rounding, true whole-cell stationary points and a common-time baseline."""
from fractions import Fraction as F
import math
import unittest
from causal_reference_math import affine,maximum,baseline


class ReferenceMath(unittest.TestCase):
    def test_fixed_binary64_midpoint_and_secant_order(self):
        b=[[4.9,5.1],[4.91,5.15]];r=affine(b);self.assertEqual(r,[4.9/2.+5.1/2.,((4.91/2.+5.15/2.)-(4.9/2.+5.1/2.))/.16,0.]);self.assertEqual(b,[[4.9,5.1],[4.91,5.15]])

    def test_bad_endpoint_shape_order_nonfinite_and_slope_overflow(self):
        for b in ([],[[1.,0.],[0.,1.]],[[math.nan,1.],[0.,1.]],[[-1e308,-1e308],[1e308,1e308]]):
            with self.assertRaises((ValueError,OverflowError)):affine(b)

    def test_constant_linear_quadratic_and_original_boundary(self):
        self.assertEqual(maximum([2],(0,1)),2);self.assertEqual(maximum([0,-1],(0,1)),0);self.assertEqual(maximum([0,1,-1],(0,1)),F(1,4));self.assertEqual(maximum([0,F(.32),-1],(0,F(.16))),F(.32)*F(.16)-F(.16)**2)

    def test_cubic_interior_maximum_is_enclosed_not_just_endpoints(self):
        value=maximum([0,1,0,-1],(0,1));self.assertGreater(value,F('.3849001794597504'));self.assertLess(value,F('.3849001794597506'));self.assertGreater(value,0)

    def test_double_root_negative_discriminant_and_degree_drop(self):
        self.assertEqual(maximum([-F(1,8),F(3,4),-F(3,2),1],(0,1)),F(1,8));self.assertEqual(maximum([0,1,0,1],(0,1)),2);self.assertEqual(maximum([0,1,-1,0],(0,1)),F(1,4))

    def test_negative_values_narrow_cells_and_nonfinite_domain(self):
        self.assertEqual(maximum([-2,1],(F(1,4),F(1,2))),-F(3,2))
        for c,t in (([math.nan],(0,1)),([0],(-1,1)),([0],(1,0)),([1,2,3,4,5],(0,1))):
            with self.assertRaises((ValueError,OverflowError)):maximum(c,t)

    def test_same_time_reference_cancels_exactly_without_minkowski_duplicate_time(self):
        axis=dict(current_lower=[1.,2.,3.],current_upper=[1.,2.,3.],physical_jerk_cap=0.)
        result=baseline([axis]*6,[[1.,2.,3.]]*6);self.assertEqual(len(result),200);self.assertTrue(all(pair==(F(0),F(0))for cell in result for a in cell for pair in a))

    def test_original_absolute_state_corners_and_jerk_are_kept_for_all200_cells(self):
        axis=dict(current_lower=[-.1,-.2,-.3],current_upper=[.2,.3,.4],physical_jerk_cap=.5);mean=[.05,.07,0.];cells=baseline([axis]*6,[mean]*6)
        for k,cell in enumerate(cells):
            for t in (F(k/200.),F((k+.5)/200.),F((k+1)/200.)):
                for bits in range(8):
                    x=[F(axis['current_upper'if(bits>>j)&1 else'current_lower'][j])for j in range(3)]
                    for sign in (-1,1):
                        truth=[x[0]+x[1]*t+x[2]*t*t/2+sign*F(.5)*t**3/6-F(mean[0])-F(mean[1])*t,x[1]+x[2]*t+sign*F(.5)*t*t/2-F(mean[1]),x[2]+sign*F(.5)*t]
                        for d in range(3):self.assertLessEqual(cell[0][d][0],truth[d]);self.assertGreaterEqual(cell[0][d][1],truth[d])


class EndpointTransport(unittest.TestCase):
    def test_exact_common_constant_shift_keeps_both_endpoint_widths_and_full_models(self):
        from causal_reference_math import transported,nominal,H
        models=[dict(id=a,axis=a)for a in range(6)];original={a:[[-F('.001'),F('.002')],[-F('.003'),F('.004')]]for a in range(6)};old=[[1.,2.,3.]]*6;new=[[.5,1.,0.]]*6;changed=transported(original,models,old,new)
        for a in range(6):
            for k,t in enumerate((F(0),H)):
                before=original[a][k];after=changed[a][k];self.assertEqual(after[1]-after[0],before[1]-before[0]);self.assertEqual(after[0]-before[0],nominal(old[a],t)-nominal(new[a],t))

    def test_missing_endpoint_nonfinite_or_duplicate_identity_cannot_create_transport(self):
        from causal_reference_math import transported
        models=[dict(id=0,axis=0)];old=[[1.,2.,3.]]*6
        for original,pool in (({0:[[0,1]]},models),({0:[[0,1],[0,1]]},models*2),({0:[[0,math.nan],[0,1]]},models)):
            with self.assertRaises(ValueError):transported(original,pool,old,old)
