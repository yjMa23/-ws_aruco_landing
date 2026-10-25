"""Certificate validity never borrows signed mass, a different row or an unpaid lower."""
from copy import deepcopy
from fractions import Fraction as F
import unittest
from reader import check


class Proofs(unittest.TestCase):
    def sample(self):
        m=dict(id=0,revision=1,problem=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.],b=[.5]*4))
        q=dict(q=[-1.,-1.],constant_exact='0');p=dict(family=0,rows=[1,3],weights=[1.,1.],signed_weights=[-1.,-1.],residual=[[0.,0.],[0.,0.]],upper=1.);return m,q,[[0,2]],p

    def test_negative_signed_coefficients_expand_to_positive_actual_rows(self):
        m,q,s,p=self.sample();self.assertEqual(F(check(m,q,s,p)['upper_exact']),1)

    def test_negative_published_weights_and_truncation_are_rejected(self):
        m,q,s,p=self.sample()
        for weights in ([-1.,-1.],[0.,0.],[float('nan'),1.]):
            a=deepcopy(p);a['weights']=weights
            with self.assertRaises((ValueError,OverflowError)):check(m,q,s,a)

    def test_wrong_reverse_rows_or_inward_residual_cannot_pass(self):
        m,q,s,p=self.sample();p['rows']=[0,2]
        with self.assertRaises(ValueError):check(m,q,s,p)
        m,q,s,p=self.sample();q['q']=[-1.1,-1.];p['upper']=2.
        with self.assertRaises(ValueError):check(m,q,s,p)

    def test_full_rhs_and_unitbox_remainder_are_always_paid(self):
        m,q,s,p=self.sample();m['problem']['b'][1]=.7
        with self.assertRaises(ValueError):check(m,q,s,p)
        m,q,s,p=self.sample();p=dict(family=-1,rows=[],weights=[],signed_weights=[],residual=[[-1.,-1.],[-1.,-1.]],upper=2.);self.assertEqual(F(check(m,q,s,p)['upper_exact']),2)

    def test_positive_coefficients_preserve_original_unsorted_row_order(self):
        m,q,s,p=self.sample();q['q']=[1.,1.];s=[[2,0]];p.update(rows=[2,0],weights=[1.,1.],signed_weights=[1.,1.]);self.assertEqual(F(check(m,q,s,p)['upper_exact']),1)
