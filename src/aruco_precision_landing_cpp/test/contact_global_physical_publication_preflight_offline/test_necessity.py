"""Full-P primal witnesses and global-vs-local necessity, no producer or solver."""
from copy import deepcopy
from fractions import Fraction as F
from pathlib import Path
import sys
import unittest
from unittest import mock
from audit import global_bracket,vertex,old
from physical import outward


def model(n):
    a=[]
    for k in range(n):
        for sign in (1.,-1.):a += [sign if j==k else 0. for j in range(n)]
    return dict(id=42,axis=2,revision=7,problem=dict(columns=n,a=a,b=[.5]*(2*n)))


def proof(m,q,ids,weights):
    rows,b=old.row.demand.original(m);r=[F(x)-sum((F(w)*rows[i][k]for i,w in zip(ids,weights)),F(0))for k,x in enumerate(q['q'])];U=F(q['constant_exact'])+sum((F(w)*b[i]for i,w in zip(ids,weights)),F(0))+sum(map(abs,r),F(0))
    return dict(rows=ids,weights=weights,residual=[[outward(x,False),outward(x)]for x in r],upper=outward(U))


class Necessity(unittest.TestCase):
    def group(self,U,L,**kw):return dict(axis=4,tau=0.,derivative=0,sign=1,upper=U,lower=L,**kw)

    def test_locally_failed_owner_can_be_globally_dominated_without_relabeling(self):
        a=self.group(.4,.39,tight=False);before=deepcopy(a);result=global_bracket([(0,a),(1,self.group(.6,.6))],[0,1]);self.assertTrue(result['tight']);self.assertEqual(result['upper_owner'],1);self.assertEqual(a,before);self.assertFalse(a['tight'])

    def test_globally_decisive_failed_bracket_remains_failed(self):
        result=global_bracket([(0,self.group(.6,.5)),(1,self.group(.4,.4))],[0,1]);self.assertFalse(result['tight']);self.assertEqual(result['upper_owner'],0)

    def test_missing_duplicate_wrong_direction_and_null_or_nonfinite_lower_fail(self):
        for kind in ('missing','duplicate','axis','tau','derivative','sign','null','nan'):
            values=[(0,self.group(.4,.4)),(1,self.group(.6,.6))]
            if kind=='missing':values.pop()
            if kind=='duplicate':values[1]=(0,values[1][1])
            if kind in ('axis','tau','derivative','sign'):values[1][1][kind]=99
            if kind=='null':values[0][1]['lower']=None
            if kind=='nan':values[0][1]['lower']=float('nan')
            with self.assertRaises(ValueError,msg=kind):global_bracket(values,[0,1])

    def test_two_and_seven_dimension_actual_nonnegative_certificates_have_full_row_witness(self):
        for n in (2,7):
            m=model(n);q=dict(q=[1.]*n,constant_exact='0',revision=7);p=proof(m,q,list(range(0,2*n,2)),[1.]*n)
            with mock.patch('subprocess.Popen',side_effect=AssertionError('NO_LP')):result=vertex(m,q,p)
            self.assertTrue(result['eligible']);self.assertTrue(result['strict_primal']);self.assertEqual(result['point_exact'],['1/2']*n);self.assertTrue(result['not_UAV_state'])

    def test_non_dyadic_exact_point_is_not_coerced_into_old_double_witness(self):
        m=dict(id=42,axis=2,revision=7,problem=dict(columns=2,a=[3.,0.,0.,1.,-3.,0.],b=[1.,.25,-1.]));q=dict(q=[1.,1.],constant_exact='0',revision=7);p=proof(m,q,[0,1],[1./3.,1.]);result=vertex(m,q,p);self.assertTrue(result['eligible']);self.assertEqual(result['point_exact'],['1/3','1/4'])

    def test_basis_point_must_satisfy_all_original_rows_and_box_not_only_active_rows(self):
        m=model(7);m['problem']['a'] += [1.]*7;m['problem']['b'].append(3.);q=dict(q=[1.]*7,constant_exact='0',revision=7);p=proof(m,q,list(range(0,14,2)),[1.]*7);result=vertex(m,q,p);self.assertFalse(result['eligible']);self.assertFalse(result['strict_primal']);self.assertEqual(result['max_violation'],'1/2');self.assertIsNone(result['lower'])

    def test_rank_deficiency_free_dimension_and_zero_weights_do_not_trigger_search(self):
        m=model(2);q=dict(q=[1.,0.],constant_exact='0',revision=7)
        for ids,weights in (([0],[1.]),([0,2],[1.,0.]),([0,1],[2.,1.])):
            result=vertex(m,q,proof(m,q,ids,weights));self.assertFalse(result['eligible']);self.assertIsNone(result['strict_primal'])

    def test_wrong_version_negative_multipliers_and_missing_residual_rejected(self):
        m=model(2);q=dict(q=[1.,1.],constant_exact='0',revision=7);p=proof(m,q,[0,2],[1.,1.])
        for kind in ('version','negative','residual'):
            a,b=deepcopy(q),deepcopy(p)
            if kind=='version':a['revision']=8
            if kind=='negative':b['weights'][0]=-1.
            if kind=='residual':b['residual']=[]
            with self.assertRaises(ValueError,msg=kind):vertex(m,a,b)
