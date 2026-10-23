"""Fixed evaluation worklist tests; mock LP only, no SciPy/native imports."""
import copy
from fractions import Fraction as F
import unittest
from unittest.mock import patch

import prepare_full_lowers as p


def case():
    return dict(id=0,matrix_sha256='synthetic',problem=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.],b=[.5]*4))


def query():return dict(id=0,q=[1.,1.],context=dict(kind='coefficient',derivative=0))


class Array:
    def tolist(self):return [.5,.5]


class FixedLowerTests(unittest.TestCase):
    def test_selection_uses_old_flags_and_preserves_all_tags(self):
        legacy=dict(cases=[dict(case_id=0,supports=[dict(query_id=0,pass_math=True),dict(query_id=1,pass_math=False)]),
                          dict(case_id=1,supports=[dict(query_id=0,pass_math=False)])])
        self.assertEqual(p.selected_tags(legacy),[(0,1),(1,0)])
        legacy['cases'][1]['case_id']=0
        with self.assertRaises(ValueError):p.selected_tags(legacy)

    def test_wrong_query_order_or_nonboolean_flag_refused(self):
        for support in(dict(query_id=1,pass_math=False),dict(query_id=0,pass_math=0)):
            with self.assertRaises(ValueError):p.selected_tags(dict(cases=[dict(case_id=0,supports=[support])]))

    def test_one_call_exact_original_input_and_raw_before_reconstruction(self):
        c,q=case(),query();saved=copy.deepcopy((c,q));events=[];calls=[]
        def solver(objective,**kwargs):
            calls.append((objective,kwargs));return dict(success=True,status=0,nit=1,x=Array())
        def persist(a):
            events.append('raw');self.assertEqual(a['raw']['x'],[.5,.5]);return dict(path='mock',sha256='mock')
        original=p.existing.lower_vertex
        def reconstruct(*args):events.append('reconstruct');return original(*args)
        with patch.object(p.existing,'lower_vertex',reconstruct):result=p.evaluate_one(c,q,solver,dict(attempt_id=0),persist)
        self.assertEqual(len(calls),1);self.assertEqual(calls[0][0],[-1.,-1.])
        kwargs=calls[0][1];self.assertEqual(kwargs['A_ub'],[[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]])
        self.assertEqual(kwargs['b_ub'],c['problem']['b']);self.assertEqual(kwargs['bounds'],[(-1.,1.)]*2)
        self.assertEqual(kwargs['method'],'highs-ds');self.assertEqual(kwargs['options'],p.existing.OPTIONS)
        self.assertEqual(events,['raw','reconstruct']);self.assertEqual(F(result['lower_exact']),1)
        self.assertEqual((c,q),saved)

    def test_failed_status_overbudget_nonfinite_and_exception_are_retained_no_retry(self):
        raws=[dict(success=False,status=1,nit=100,x=None),dict(success=True,status=0,nit=101,x=[.5,.5]),
              dict(success=True,status=0,nit=1,x=[float('nan'),.5]),RuntimeError('mock failure')]
        for raw in raws:
            calls=[];saved=[];attempts=[]
            def solver(*args,**kwargs):
                calls.append(1)
                if isinstance(raw,Exception):raise raw
                return raw
            witnesses,failures=p.evaluate([(case(),query())],solver,attempts.append,lambda a:saved.append(copy.deepcopy(a))or{})
            self.assertEqual((len(calls),len(saved),len(attempts),len(failures)),(1,1,1,1));self.assertFalse(witnesses)
            self.assertFalse(attempts[0]['pass_lower'])

    def test_exact_infeasible_problem_cannot_create_lower(self):
        c=case();c['problem']=dict(columns=2,a=[1.,0.,-1.,0.],b=[-.5,-.5])
        saved=[];attempt={}
        with self.assertRaises(ValueError):p.evaluate_one(c,query(),lambda *a,**kw:dict(success=True,status=0,nit=1,x=[0.,0.]),attempt,lambda a:saved.append(1)or{})
        self.assertEqual(saved,[1])

    def test_raw_write_error_stops_before_next_solver(self):
        calls=[]
        def solver(*a,**kw):calls.append(1);return dict(success=True,status=0,nit=1,x=[.5,.5])
        def fail(a):raise OSError('mock full disk')
        with self.assertRaises(OSError):p.evaluate([(case(),query())]*2,solver,lambda a:None,fail)
        self.assertEqual(calls,[1])


if __name__=='__main__':unittest.main()
