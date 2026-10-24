"""Raw native failure/certificate/type and conditional cost guards."""
import copy
from fractions import Fraction as F
import math
import unittest
from common import physical,same
import reader
import integer_reader as integer

class Rows(unittest.TestCase):
    def model(self):
        rows=[[0.,0.]]*186+[[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]]+[[0.,0.]]*156
        return dict(samples=171,problem=dict(columns=2,a=[v for r in rows for v in r],b=[1.]*346))

    def test_full_current_box_is_removed_and_every_other_row_preserved(self):
        m=self.model();before=copy.deepcopy(m);p=physical(m)
        self.assertEqual(m,before);self.assertEqual(len(p['b']),342);self.assertEqual(len(p['a']),684)
        self.assertEqual(p['a'],[0.]*684)

    def test_wrong_sample_shape_box_or_nonfinite_rejected(self):
        for modify in (lambda m:m.update(samples=170),lambda m:m['problem']['a'].pop(),lambda m:m['problem']['b'].__setitem__(186,.9),lambda m:m['problem']['a'].__setitem__(0,math.nan)):
            m=self.model();modify(m)
            with self.assertRaises(ValueError):physical(m)

    def test_signed_zero_boolean_and_float_types_are_bound(self):
        self.assertFalse(same(dict(x=0.),dict(x=-0.)))
        self.assertFalse(same(dict(x=True),dict(x=1)))
        self.assertFalse(same(dict(x=1.),dict(x=1)))

class Proof(unittest.TestCase):
    def setUp(self):
        self.problem=dict(columns=2,a=[1.,0.],b=[.25]);self.raw=dict(primal=[.25,0.],dual=[1.],bound=.25)

    def test_fraction_and_integer_check_exact_same_rows(self):
        d=reader.certificate(self.problem,[1.,0.],self.raw);self.assertEqual(d['certificate_slack'],'0')
        integer.certificate(self.problem,[1.,0.],self.raw)

    def test_underestimated_bound_or_bad_dual_shape_rejected(self):
        r=copy.deepcopy(self.raw);r['bound']=.24
        for check in (reader.certificate,integer.certificate):
            with self.assertRaises(ValueError):check(self.problem,[1.,0.],r)
        r=copy.deepcopy(self.raw);r['dual']=[]
        with self.assertRaises(ValueError):reader.certificate(self.problem,[1.,0.],r)

    def test_negative_raw_dual_is_kept_and_box_residual_paid(self):
        r=copy.deepcopy(self.raw);r['dual']=[-1.];r['bound']=1.
        out=reader.certificate(self.problem,[1.,0.],r);self.assertEqual(r['dual'],[-1.]);self.assertEqual(out['negative_mass'],'1');self.assertEqual(out['exact_unit_box_residual'],'1')
        integer.certificate(self.problem,[1.,0.],r)

    def test_nonfinite_cannot_disappear_in_negative_clamp(self):
        for value in (math.nan,math.inf,-math.inf):
            r=copy.deepcopy(self.raw);r['dual']=[value]
            for check in (reader.certificate,integer.certificate):
                with self.assertRaises(ValueError):check(self.problem,[1.,0.],r)

    def test_all_point_rows_and_box_checked(self):
        reader.strict(self.problem,[F(.25),F(0)]);integer.strict(self.problem,[(1,4),(0,1)])
        with self.assertRaises(ValueError):reader.strict(self.problem,[F(.25000000000000006),F(0)])
        with self.assertRaises(ValueError):integer.strict(self.problem,[(1,4),(2,1)])

class RawFailure(unittest.TestCase):
    def record(self):return dict(id=0,phase=False,valid=False,status=1,iterations=100,bound=None,primal=[None,None],dual=[None])

    def test_failed_raw_cannot_supply_a_bound(self):
        r=self.record();self.assertFalse(reader.result_state(dict(id=0),r,dict(columns=2,b=[1.])))
        r['bound']=0.
        with self.assertRaises(ValueError):reader.result_state(dict(id=0),r,dict(columns=2,b=[1.]))

    def test_wrong_order_shape_status_or_boolean_id_rejected(self):
        for key,val in [('id',1),('id',False),('phase',True),('iterations',101),('dual',[])]:
            r=self.record();r[key]=val
            with self.assertRaises(ValueError):reader.result_state(dict(id=0),r,dict(columns=2,b=[1.]))
        r=self.record();r.update(valid=True,bound=1.)
        with self.assertRaises(ValueError):reader.result_state(dict(id=0),r,dict(columns=2,b=[1.]))

class GeneralRational(unittest.TestCase):
    def test_original_fixed_points_need_not_be_dyadic(self):
        self.assertEqual(integer.point('7/21'),(1,3))
        integer.strict(dict(columns=1,a=[1.],b=[.5]),[integer.point('1/3')])
        with self.assertRaises(ValueError):integer.strict(dict(columns=1,a=[1.],b=[.25]),[integer.point('1/3')])

    def test_exact_add_multiply_and_invalid_denominator(self):
        self.assertEqual(integer.add((1,3),(1,6)),(1,2))
        self.assertEqual(integer.mul((2,3),(3,4)),(1,2))
        with self.assertRaises(ValueError):integer.point('1/0')

class Clock(unittest.TestCase):
    def test_frozen_prepare_priority_gate(self):
        good=dict(prepare_s=.002,solve_s=.006,certify_s=.001,total_s=.009)
        self.assertTrue(reader.costs([good])['cost_precondition'])
        small=dict(prepare_s=.0001,solve_s=.006,certify_s=.001,total_s=.0071)
        self.assertFalse(reader.costs([small])['cost_precondition'])

    def test_negative_nonfinite_or_incomplete_clock_rejected(self):
        for val in (-.1,math.nan,math.inf):
            with self.assertRaises(ValueError):reader.costs([dict(prepare_s=val,solve_s=.1,certify_s=.1,total_s=.2)])
        with self.assertRaises(ValueError):reader.costs([dict(prepare_s=.1,solve_s=.1,certify_s=.1,total_s=.2)])

if __name__=='__main__':unittest.main()
