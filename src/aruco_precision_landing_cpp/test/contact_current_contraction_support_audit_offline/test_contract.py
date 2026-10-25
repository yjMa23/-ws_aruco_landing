"""Full matrix changes, parent product bounds and actual numerical loop counts."""
from copy import deepcopy
from fractions import Fraction as F
import math
import unittest
from contraction_math import budget,canonical,rhs_update,check_certificate,context


def problem(n=2):
    return dict(id=3,revision=1,problem=dict(columns=n,a=[s if j==k else 0. for k in range(n)for s in (1.,-1.)for j in range(n)],b=[.5]*(2*n)))


def support(cached=False,pivots=0,native=False):
    r=dict(cached=cached,backend_attempted=native,backend=dict(valid=True,status=0)if native else None)
    if not cached:r['fallback']=dict(pivots=pivots,stop=1)
    return r


class Counters(unittest.TestCase):
    def test_loop_lower_bound_counts_pivots_not_unrecorded_final_iteration(self):
        self.assertEqual(budget(support(False,100,True))['minimum_certificate_attempts'],101);self.assertEqual(budget(support(True))['minimum_certificate_attempts'],1);self.assertEqual(budget(support(False,0))['minimum_certificate_attempts'],0)
        for stop in range(5):
            r=support(False,7,True);r['fallback']['stop']=stop;self.assertEqual(budget(r)['minimum_certificate_attempts'],8)

    def test_invalid_cached_fallback_nonfinite_or_out_of_profile_metadata_are_rejected(self):
        for r in (support(False,101),support(False,-1),support(False,math.nan),support(True,0,True)):
            with self.assertRaises(ValueError):budget(r)
        r=support(False,4,True);r['backend']['valid']=False
        with self.assertRaises(ValueError):budget(r)

    def test_only_frozen_computation_fields_are_masked_not_observed_seconds_or_H_s(self):
        a=dict(total_s=.1,observed=1009.65,H_s=0.,bound=.5,backend=dict(solve_s=.2,status=0));b=deepcopy(a);b['total_s']=10.;b['backend']['solve_s']=20.;self.assertEqual(canonical(a),canonical(b))
        for key in ('observed','H_s','bound'):
            b=deepcopy(a);b[key]+=.1;self.assertNotEqual(canonical(a),canonical(b))


class Certificates(unittest.TestCase):
    def test_two_and_seven_dimensional_original_rows_and_unitbox_residual_are_paid(self):
        for n in (2,7):
            m=problem(n);c=context(m);q=[1.]*n;p=check_certificate(c,q,[0],[1.],n);self.assertEqual(F(p['upper_exact']),F(n)-F(1,2));self.assertEqual(F(p['residual_exact'][0]),0)

    def test_bound_or_negative_mass_nonfinite_duplicate_and_wrong_rows_cannot_pass(self):
        c=context(problem())
        for ids,weights,bound in (([0],[-1.],2.),([0,0],[1.,1.],2.),([99],[1.],2.),([0],[1.],.4),([0],[math.nan],2.)):
            with self.assertRaises((ValueError,OverflowError)):check_certificate(c,[1.,0.],ids,weights,bound)


class Rhs(unittest.TestCase):
    def sample(self):
        n=7;initial=30;rows=[[0.]*n for _ in range(initial+2*n+2)];b=[2.]*len(rows)
        for j in range(n):
            for k,s in enumerate((1.,-1.)):rows[initial+2*j+k]=[s if a==j else 0. for a in range(n)];b[initial+2*j+k]=1.
        for j in range(2):
            for k,s in enumerate((1.,-1.)):rows[initial-4+2*j+k]=[s if a==4+j else 0. for a in range(n)];b[initial-4+2*j+k]=.6
        source=dict(samples=2,spec=dict(amplitude=.5,radius=.01,reference=0.),problem=dict(columns=7,a=sum(rows,[]),b=b))
        return source,dict(initial_rows=initial,initial_samples=1)

    def test_parent_products_min_and_stable_box_observation_mapping_are_preserved(self):
        s,i=self.sample();r=rhs_update(s,i,[0.,1.],.4,[.8,.2]);self.assertEqual(r[26:30],[.6,.6,.2,.2]);self.assertEqual(r[30:44],[1.]*14);self.assertEqual(r[12],2.);self.assertLess(r[44],2.);self.assertEqual(r[14],2.)

    def test_zero_amplitude_change_only_updates_products_without_loosening_observation_rhs(self):
        s,i=self.sample();r=rhs_update(s,i,[0.,1.],.5,[.3,.8]);self.assertEqual(r[44:],s['problem']['b'][44:]);self.assertEqual(r[26:30],[.3,.3,.6,.6])

    def test_bad_sample_count_box_order_product_symmetry_and_nonmonotone_cap_fail(self):
        for kind in ('sample','box','product','cap'):
            s,i=self.sample();times=[0.,1.];A=.4
            if kind=='sample':times=[0.]
            if kind=='box':s['problem']['a'][30*7]=0.
            if kind=='product':s['problem']['b'][27]=.5
            if kind=='cap':A=.7
            with self.assertRaises(ValueError,msg=kind):rhs_update(s,i,times,A,[.2,.2])
