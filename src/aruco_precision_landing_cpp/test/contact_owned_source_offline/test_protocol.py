"""Clock/coverage refusal checks without rerunning the fixed actual experiment."""
import math
import unittest
import run

class Protocol(unittest.TestCase):
    def cohort(self):
        return {k: dict(id=193, scheduled_ns=100, axis=k[0], owner=k[1], count=k[2],
                        source_gate_pass=False, generation=0, value=dict(owner_complete=True)) for k in run.OWNERS}

    def test_current_full_coverage(self):
        self.assertTrue(run.ready(self.cohort(), 100, 101))
        self.assertFalse(run.ready(self.cohort(), 100, 99))
        self.assertFalse(run.ready(self.cohort(), 100, 100+run.PERIOD))

    def test_missing_stale_invalid_mixed_generation(self):
        for key, value in [('id',192), ('generation',1), ('scheduled_ns',99), ('axis',4), ('source_gate_pass',True)]:
            c=self.cohort(); c[run.OWNERS[0]][key]=value
            self.assertFalse(run.ready(c,100,101))
        c=self.cohort();c.pop(run.OWNERS[0]);self.assertFalse(run.ready(c,100,101))
        c=self.cohort();c[run.OWNERS[0]]['value']['owner_complete']=False;self.assertFalse(run.ready(c,100,101))

    def complete(self):
        results={k:dict(complete=True,groups=[]) for k in run.OWNERS}
        results[run.OWNERS[0]]['groups']=[dict(id=0,tight=True,lower=1.,upper=1.,proofs=[dict(leaf=0)])]
        return results,dict(groups=[dict(queries=[dict(leaf=0)])])

    def test_aggregate_all_members(self):
        r,d=self.complete();self.assertEqual(run.aggregate(r,d),[dict(id=0,lower=1.,upper=1.)])
        r.pop(run.OWNERS[-1]);self.assertIsNone(run.aggregate(r,d))

    def test_failure_missing_duplicate_nonfinite_untight(self):
        for key,val in [('lower',math.nan),('upper',math.inf),('upper',2.),('tight',False)]:
            r,d=self.complete();r[run.OWNERS[0]]['groups'][0][key]=val;self.assertIsNone(run.aggregate(r,d))
        r,d=self.complete();r[run.OWNERS[1]]['complete']=False;self.assertIsNone(run.aggregate(r,d))
        r,d=self.complete();r[run.OWNERS[0]]['groups'][0]['proofs']=[];self.assertIsNone(run.aggregate(r,d))
        r,d=self.complete();r[run.OWNERS[0]]['groups'][0]['proofs']*=2;self.assertIsNone(run.aggregate(r,d))

    def test_fixed_topology_and_publication_reserve(self):
        self.assertEqual(len(run.OWNERS),12)
        self.assertEqual([sum(k[0]==a for k in run.OWNERS) for a in range(6)],[1,1,3,1,3,3])
        self.assertEqual(run.PERIOD,50_000_000)
        self.assertEqual(run.RESERVE,1_000_000)

if __name__=='__main__':unittest.main()
