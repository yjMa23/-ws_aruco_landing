"""Exact function-range and secant tests with independent interval trajectories."""
from fractions import Fraction as F
import math
import unittest
from physical import restricted,secant,constants,errors,snapshot,outward,old,H


class Physical(unittest.TestCase):
    def test_restricted_stationary_point_and_cell_endpoints(self):
        self.assertEqual(restricted(0,0,2,(0,1),F(1)),F(1,4))
        self.assertEqual(restricted(0,0,2,(0,F(1,4)),F(1)),F(3,16))
        self.assertEqual(restricted(-2,3,0,(F(1,4),F(1,2)),F(1)),F(1,2))

    def test_linear_degeneracy_and_fixed_span_boundaries(self):
        for k in range(32):
            a,b=F(k/200.),F((k+1)/200.)
            expected=max(1+2*t/H for t in (a,b));self.assertEqual(restricted(1,3,0,(a,b)),expected)
        self.assertEqual(restricted(-1,2,0,(H,H)),2)

    def test_secant_contains_all_constant_acceleration_extrema(self):
        for M in (F(0),F(1,8),F(2)):
            for acceleration in (-M,M):
                f=lambda t:F(1,100)+F(1,10)*t+acceleration*t*t/2
                for k in range(32):
                    period=(F(k/200.),F((k+1)/200.));a,b=secant((f(0),f(0)),(f(H),f(H)),M,period)
                    for t in period+((period[0]+period[1])/2,):self.assertLessEqual(a,F(1,10)+acceleration*t);self.assertGreaterEqual(b,F(1,10)+acceleration*t)

    def test_independent80digit_harmonic_position_velocity_and_acceleration(self):
        g=old.geometry;v=g.iv;A=F(1,100);w=F(2);ref_acc=F(1,1000);M=A*w*w+abs(ref_acc)
        function=lambda t:v(A)*g.mp.iv.sin(v(w*t))-v(ref_acc*t*t/2)
        E0=g.bounds(function(0));EH=g.bounds(function(H))
        for k in range(32):
            period=(F(k/200.),F((k+1)/200.));p=(-restricted(-E0[0],-EH[0],M,period),restricted(E0[1],EH[1],M,period));vel=secant(E0,EH,M,period)
            for t in period+((period[0]+period[1])/2,):
                lo,hi=g.bounds(function(t));self.assertLessEqual(p[0],lo);self.assertGreaterEqual(p[1],hi)
                lo,hi=g.bounds(v(A*w)*g.mp.iv.cos(v(w*t))-v(ref_acc*t));self.assertLessEqual(vel[0],lo);self.assertGreaterEqual(vel[1],hi)
                lo,hi=g.bounds(-v(A*w*w)*g.mp.iv.sin(v(w*t))-v(ref_acc));self.assertGreaterEqual(hi,-A*w*w-ref_acc);self.assertLessEqual(lo,A*w*w-ref_acc)

    def test_bad_domains_nonfinite_and_reversed_intervals_fail(self):
        for args in ((0,0,-1,(0,H)),(0,0,1,(-1,H)),(0,0,1,(H,0)),(0,0,1,(0,1))):
            with self.assertRaises(ValueError):restricted(*args)
        with self.assertRaises(ValueError):secant((1,0),(0,1),1,(0,H))
        with self.assertRaises((ValueError,OverflowError)):restricted(math.nan,0,1,(0,H))
        with self.assertRaises(ValueError):restricted(0,0,1,(0,0),0)

    def test_original_physical_caps_and_reference_are_not_shrunk(self):
        model=dict(spec=dict(harmonic=True,amplitude=.2),interval=[-2.,1.]);M,acc,J=constants(model,[0.,0.,.1]);self.assertEqual(M,F(.2)*4+F(.1));self.assertEqual(J,F(.2)*8);self.assertEqual(acc,(-F(.2)*4-F(.1),F(.2)*4-F(.1)))
        model['spec']['harmonic']=False;model['interval']=None;M,acc,J=constants(model,[0.,0.,.1]);self.assertEqual((M,acc,J),(F(.1),(-F(.1),-F(.1)),0))

    def fixture(self):
        models=[];endpoint={};means=[[0.,0.,0.]for _ in range(6)]
        for axis in range(6):models.append(dict(id=axis,axis=axis,spec=dict(harmonic=False,amplitude=0.),interval=[0.,0.]));endpoint[axis]=[[-.001,.001],[-.001,.001]]
        return models,endpoint,means

    def test_complete200_cells_preserve_conditional_union_and_original_geometry(self):
        models,endpoints,means=self.fixture();intervals=errors(models,endpoints,means);self.assertEqual(len(intervals),200);self.assertEqual(intervals[0][0][0],(-F(.001),F(.001)));self.assertGreater(intervals[32][0][0][1],F(.001))
        data=dict(origin=1009.65,reference_axes=[dict(curve=dict(kind='current_state_taylor',reference=1009.65,mean_pva=m))for m in means]);out=snapshot(data,intervals);self.assertEqual(len(out['cells']),200);self.assertGreaterEqual(F(out['longest_exact']),F('.16'));self.assertEqual(out['H_s'],0);self.assertTrue(out['not_reachable_window'])
        models.append({**models[0],'id':99});endpoints[99]=[[-.002,.003],[-.002,.003]];self.assertEqual(errors(models,endpoints,means)[0][0][0],(-F(.002),F(.003)))

    def test_missing_axis_duplicate_bad_bounds_cannot_create_window(self):
        models,endpoints,means=self.fixture()
        with self.assertRaises(ValueError):errors(models[:-1],endpoints,means)
        with self.assertRaises(ValueError):errors(models+[models[0]],endpoints,means)
        endpoints[0]=[[2.,1.],[-.001,.001]]
        with self.assertRaises(ValueError):errors(models,endpoints,means)
        with self.assertRaises(ValueError):snapshot(dict(origin=1009.65),[])

    def test_outward_binary64_conversion_never_inverts_rational_bound(self):
        for value in (F(1,3),F(-1,3),F(1,10**100),F(0)):
            self.assertLessEqual(F(outward(value,False)),value);self.assertGreaterEqual(F(outward(value)),value)
