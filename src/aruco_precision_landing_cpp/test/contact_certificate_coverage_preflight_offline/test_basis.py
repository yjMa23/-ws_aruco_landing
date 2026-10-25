"""Exact nonnegative certificates, full residuals and the fixed original 1/3-row identities."""
from copy import deepcopy
from fractions import Fraction as F
import subprocess
import unittest
from unittest.mock import patch
from coverage_basis import prepare,certificate,check,opposites


def model(n=2):
    a=[]
    for k in range(n):
        for s in (1.,-1.):a += [s if j==k else 0. for j in range(n)]
    return dict(id=7,axis=2,revision=3,problem=dict(columns=n,a=a,b=[.5]*(2*n)))


def family(m,rows):return dict(axis=m['axis'],columns=m['problem']['columns'],original_rows=len(m['problem']['b']),rows=rows)
def query(m,q):return dict(id=m['id'],revision=m['revision'],q=q,constant_exact='0')


class Basis(unittest.TestCase):
    def test_two_and_seven_dimensional_selected_family_certificates_are_full_original_bounds(self):
        for n in (2,7):
            m=model(n);ctx=prepare(m,family(m,list(range(0,2*n,2))));q=query(m,[1.]*n)
            with patch.object(subprocess,'Popen',side_effect=AssertionError('NO_LP')):p=certificate(ctx,q);value=check(m,q,p)
            self.assertEqual(value,F(n,2));self.assertTrue(p['basis_eligible']);self.assertFalse(p['LP_tight_or_health']);self.assertEqual(p['residual_exact'],['0']*n)

    def test_negative_multiplier_is_expanded_into_original_opposite_row_not_clipped(self):
        m=model();ctx=prepare(m,family(m,[0,2]));q=query(m,[-1.,0.]);p=certificate(ctx,q);self.assertEqual(p['rows'],[1]);self.assertEqual(p['weights_exact'],['1']);self.assertEqual(check(m,q,p),F(1,2))

    def test_three_row_identity_has_no_global_opposite_and_uses_all_negative_mass(self):
        rows=[[1,1,1,0,0,0,0],[1,-1,-1,0,0,0,0],[-1,1,-1,0,0,0,0],[-1,-1,1,0,0,0,0]];m=dict(id=7,axis=2,revision=3,problem=dict(columns=7,a=sum(rows,[]),b=[.125]*4));ctx=prepare(m,family(m,[0]));self.assertEqual(opposites(ctx,0),[1,2,3]);q=query(m,[-1.,-1.,-1.,0.,0.,0.,0.]);p=certificate(ctx,q);self.assertEqual(p['rows'],[1,2,3]);self.assertEqual(check(m,q,p),F(3,8));self.assertTrue(all(F(v)>=0 for v in p['weights_exact']))

    def test_rank_deficiency_missing_family_and_noncompetitive_family_use_real_unitbox(self):
        m=model();m['problem']['a'] += [1.,0.];m['problem']['b'].append(2.)
        for rows in (None,[0,4],[4]):
            ctx=prepare(m,None if rows is None else family(m,rows));q=query(m,[1.,0.]);p=certificate(ctx,q);self.assertEqual(check(m,q,p),1);self.assertEqual(p['selected'],'unit_box')

    def test_exact_residual_pays_for_unrepresented_coordinate(self):
        m=model();ctx=prepare(m,family(m,[0]));q=query(m,[1.,1.]);p=certificate(ctx,q);self.assertEqual(check(m,q,p),F(3,2));self.assertEqual(list(map(F,p['residual_exact'])),[0,1])

    def test_wrong_P_family_version_q_or_nonfinite_cannot_create_certificate(self):
        m=model()
        for key,value in (('axis',4),('columns',7),('original_rows',99)):
            f=family(m,[0]);f[key]=value
            with self.assertRaises(ValueError):prepare(m,f)
        ctx=prepare(m,family(m,[0,2]))
        for q in (dict(query(m,[1.,0.]),revision=4),query(m,[1.]),query(m,[float('nan'),0.])):
            with self.assertRaises((ValueError,OverflowError)):certificate(ctx,q)
        q=query(m,[1.,0.]);p=certificate(ctx,q)
        for kind in ('negative','residual','upper','version'):
            bad=deepcopy(p)
            if kind=='negative':bad['weights_exact'][0]='-1'
            if kind=='residual':bad['residual_exact']=[]
            if kind=='upper':bad['upper_exact']='0'
            if kind=='version':bad['revision']=99
            with self.assertRaises(ValueError,msg=kind):check(m,q,bad)
