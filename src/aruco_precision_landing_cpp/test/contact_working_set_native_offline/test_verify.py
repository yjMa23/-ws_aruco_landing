"""Whole-P certificates cannot inherit acceptance from a failed restricted solve."""
from copy import deepcopy
from fractions import Fraction as F
import unittest
from verify_working import check_result


class FullPProof(unittest.TestCase):
    def sample(self):
        m=dict(id=0,revision=2,problem=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.],b=[.5]*4));raw=dict(valid=True,status=0,iterations=4,dual=[1.,1.],primal=[.5,.5],bound=1.);step=dict(rows=[0,2],raw=raw,full_numeric=True);r=dict(valid=True,steps=[step],rows=[0,2],weights=[1.,1.],upper=1.,residual=[[0.,0.],[0.,0.]]);return m,[1.,1.],r

    def test_restricted_certificate_is_checked_against_all_original_rows(self):
        m,q,r=self.sample();p=check_result(m,q,r);self.assertTrue(p['valid']);self.assertEqual(F(p['certificate']['upper_exact']),1)

    def test_full_P_numeric_gate_rejects_a_restricted_primal_violating_an_omitted_face(self):
        m,q,r=self.sample();m['problem']['a'] += [1.,1.];m['problem']['b'] += [.5]
        with self.assertRaises(ValueError):check_result(m,q,r)
        r['valid']=False;r['steps'][0]['full_numeric']=False;self.assertFalse(check_result(m,q,r)['valid'])

    def test_native_failure_cannot_borrow_an_earlier_safe_bound(self):
        m,q,r=self.sample();r['steps'][0]['raw']['valid']=False;r['steps'][0]['raw']['status']=1
        with self.assertRaises(ValueError):check_result(m,q,r)
        r['valid']=False;self.assertTrue(check_result(m,q,r)['raw_failure_or_negative'])

    def test_negative_native_mass_or_bad_row_mapping_cannot_pass(self):
        m,q,r=self.sample();r['steps'][0]['raw']['dual'][0]=-1e-20
        with self.assertRaises(ValueError):check_result(m,q,r)
        m,q,r=self.sample();r['steps'][0]['rows'][0]=99
        with self.assertRaises(ValueError):check_result(m,q,r)

    def test_final_full_rhs_and_residual_are_paid_even_if_native_was_valid(self):
        m,q,r=self.sample();r['weights']=[.5,.5]
        with self.assertRaises(ValueError):check_result(m,q,r)
        m,q,r=self.sample();r['upper']=.9
        with self.assertRaises(ValueError):check_result(m,q,r)


class PrefixClocks(unittest.TestCase):
    def test_only_complete_sequential_whole_query_clocks_form_a_lower_bound(self):
        from verify_working import prefix_cost
        records=[dict(record='model',owner=2,coefficient=[dict(whole_s=.03,steps=[{}])],position=[dict(whole_s=.021,steps=[])])];result=prefix_cost(records)[2];self.assertGreater(result['support_wall_lower_bound_ns'],50000000);self.assertEqual(result['recorded_native_calls'],1);self.assertEqual(result['recorded_queries'],2)

    def test_nonfinite_or_negative_whole_clocks_cannot_be_dropped(self):
        from verify_working import prefix_cost
        for value in (float('nan'),float('inf'),-.1):
            with self.assertRaises(ValueError):prefix_cost([dict(record='model',owner=0,coefficient=[dict(whole_s=value,steps=[])],position=[])])
