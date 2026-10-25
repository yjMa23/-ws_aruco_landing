"""A retained dual certificate is not the old primal, current health or controller state."""
from copy import deepcopy
from fractions import Fraction as F
import math
import unittest
from lifecycle_math import signature,selected,reuse


def example(n=2):
    a=[]
    for j in range(n):a.extend([1. if k==j else 0. for k in range(n)])
    rows=[a[j*n:(j+1)*n]for j in range(n)]
    for j in range(n):
        for s in (1.,-1.):rows.append([s if k==j else 0. for k in range(n)])
    rows.append([-1.]+[0.]*(n-1));spec=dict(first=0.,reference=0.,offset=0.,frequency=1.,radius=.01,harmonic=n==7,product_factor=.5,scale=[1.]*n,amplitude=.5)
    m=dict(id=7,key=[0,2,0,9],axis=2,revision=3,samples=5,spec=spec,problem=dict(columns=n,a=sum(rows,[]),b=[.5]*n+[1.]*(2*n)+[.3]))
    saved=dict(key=m['key'],signature=signature(spec),frame=3,revision=2,samples=4,initial_rows=n,q=[1.]+[0.]*(n-1),rows=[0],weights=[1.],a=[rows[0]],b=[.7],original_bound=.7,source='sparse')
    return m,saved


class Lifecycle(unittest.TestCase):
    def test_two_and_seven_dimensions_pay_current_rhs_and_box_residual(self):
        for n in (2,7):
            m,s=example(n);p=reuse(m,s,4);self.assertEqual(F(p['upper_exact']),F(.5));self.assertFalse(p['model_health']);self.assertEqual(p['whole_previous_P_monotonicity'],'UNKNOWN')

    def test_stable_box_stays_in_middle_and_appended_original_row_keeps_index(self):
        m,s=example();s.update(rows=[3],a=[[-1.,0.]],b=[1.],weights=[1.],q=[-1.,0.],original_bound=1.);self.assertEqual(F(reuse(m,s,4)['upper_exact']),1)
        s.update(rows=[6],a=[[-1.,0.]],b=[.4],original_bound=.4);self.assertEqual(F(reuse(m,s,4)['upper_exact']),F(.3))
        for badrow in (2,4,7):
            bad=deepcopy(s);bad['rows']=[badrow]
            with self.assertRaises(ValueError):reuse(m,bad,4)

    def test_new_observation_can_cut_old_primal_without_invalidating_nonnegative_certificate(self):
        m,s=example();s['old_numeric_primal']=[.7,0.];self.assertGreater(s['old_numeric_primal'][0],m['problem']['b'][0]);p=reuse(m,s,4);self.assertEqual(F(p['upper_exact']),F(.5));self.assertFalse(p['LP_tight'])

    def test_unrepresented_coordinate_is_paid_even_with_old_small_bound(self):
        m,s=example();s['q']=[1.,1.];s['original_bound']=1.7;self.assertEqual(F(reuse(m,s,4)['upper_exact']),F(.5)+1)

    def test_future_same_frame_wrong_epoch_coordinates_or_rhs_growth_are_rejected(self):
        m,s=example()
        for key,value in [('frame',4),('frame',5),('key',[0,2,1,9]),('revision',4),('samples',6),('signature',('wrong',)),('b',[.4]),('rows',[1]),('weights',[-1.])]:
            bad=deepcopy(s);bad[key]=value
            with self.assertRaises(ValueError,msg=key):reuse(m,bad,4)

    def test_nonfinite_shape_or_changed_A_cannot_create_valid_proof(self):
        m,s=example()
        for key,value in [('q',[math.nan,0.]),('a',[[math.inf,0.]]),('weights',[math.inf]),('weights',[]),('a',[[1.]]),('a',[[0.,1.]])]:
            bad=deepcopy(s);bad[key]=value
            with self.assertRaises((ValueError,OverflowError),msg=key):reuse(m,bad,4)

    def test_sparse_and_adopted_backend_indices_are_distinct(self):
        r=dict(q=[-1.,0.],rows=[3],weights=[1.],bound=1.,sparse_bound=1.,backend_attempted=False,backend=None,used_backend=False)
        self.assertEqual(selected(r,2)['rows'],[3])
        r.update(bound=.3,backend_attempted=True,used_backend=True,backend=dict(valid=True,status=0,bound=.3,dual=[0.,0.,1.]))
        p=selected(r,2);self.assertEqual(p['rows'],[6]);self.assertEqual(p['source'],'adopted_backend')
        r['backend']['valid']=False
        with self.assertRaises(ValueError):selected(r,2)

    def test_unadopted_failed_backend_is_not_cached_as_success(self):
        r=dict(q=[1.,0.],rows=[],weights=[],bound=1.,sparse_bound=1.,backend_attempted=True,backend=dict(valid=False,status=3,bound=None,dual=[1.]),used_backend=False)
        with self.assertRaises(ValueError):selected(r,2)
