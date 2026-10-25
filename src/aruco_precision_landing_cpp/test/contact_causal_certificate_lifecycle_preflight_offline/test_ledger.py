"""Missing, stale or overwritten rows must not acquire a current certificate identity."""
from copy import deepcopy
import unittest
from lifecycle_math import apply_pool
from test_lifecycle import example


def event():
    m,s=example();return dict(record='current_query_proof',episode=0,axis=2,axis_generation=0,leaf=9,spec=m['spec'],rhs_revision=0,row_pool_incremental=True,row_pool=[dict(id=0,a=[1.,0.],b=.7)])


class Ledger(unittest.TestCase):
    def test_same_A_rhs_refresh_requires_explicit_ordered_revision(self):
        e=event();states={};apply_pool(states,e);rhs={**e,'record':'rhs_event','previous_revision':0,'rhs_revision':1};apply_pool(states,rhs);e.update(rhs_revision=1,row_pool=[dict(id=0,b=.5)]);s=apply_pool(states,e);self.assertEqual(s['rows'][0]['a'],[1.,0.]);self.assertEqual(s['rows'][0]['b'],.5)

    def test_duplicate_A_stale_rhs_and_unknown_refresh_are_rejected(self):
        for change in ('duplicate_A','stale','unknown','growth'):
            e=event();states={};apply_pool(states,e)
            if change=='stale':e['row_pool']=[dict(id=0,b=.6)]
            if change in ('unknown','growth'):
                apply_pool(states,{**e,'record':'rhs_event','previous_revision':0,'rhs_revision':1});e['rhs_revision']=1;e['row_pool']=[dict(id=4 if change=='unknown'else 0,b=.8)]
            with self.assertRaises(ValueError,msg=change):apply_pool(states,e)

    def test_new_generation_cannot_refresh_old_generation_A(self):
        e=event();states={};apply_pool(states,e);e.update(axis_generation=1,row_pool=[dict(id=0,b=.5)])
        with self.assertRaises(ValueError):apply_pool(states,e)

    def test_rhs_without_context_or_skipped_revision_is_rejected(self):
        e=event();rhs={**e,'record':'rhs_event','previous_revision':0,'rhs_revision':2}
        with self.assertRaises(ValueError):apply_pool({},rhs)
        states={};apply_pool(states,e)
        with self.assertRaises(ValueError):apply_pool(states,rhs)
