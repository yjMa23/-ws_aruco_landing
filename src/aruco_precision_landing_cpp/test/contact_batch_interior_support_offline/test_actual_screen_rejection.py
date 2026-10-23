"""Read-only real failure projection; never run the solver on actual data again."""
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import struct
import unittest
import verify_synthetic as v


class ActualScreenRejection(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path=Path(__file__).parent/'fixtures/actual_screen_rejection.json.xz'
        assert hashlib.sha256(path.read_bytes()).hexdigest()=='292a3eedfb9cced4756cc7cf8f6d45d21e87dd8f6a86ac52d7371858cf486d77'
        cls.fixture=json.loads(lzma.decompress(path.read_bytes()))

    def test_both_actual_input_literals_and_full_matrix_identity(self):
        for id,c in enumerate(self.fixture['cases']):
            r=c['result'];literal=r['input_literal'].encode();p=json.loads(literal)['problem']
            self.assertEqual(hashlib.sha256(literal).hexdigest(),c['literal_sha256'])
            self.assertEqual(r['id'],id);self.assertFalse(r['valid'])
            sha=hashlib.sha256(b''.join(struct.pack('<d',x)for x in p['a']+p['b'])).hexdigest()
            self.assertEqual(sha,json.loads(literal)['matrix_sha256'])

    def test_lltfailure_retains_twenty_unreturned_obligations(self):
        r=self.fixture['cases'][0]['result'];self.assertEqual(r['reason'],'LLT_FAILURE');self.assertEqual(len(r['supports']),20)
        self.assertTrue(all(not s['valid']and not s['returned']and s['reason']=='BATCH_UNRETURNED:LLT_FAILURE'for s in r['supports']))

    def test_all_forty_frozen_lowers_still_prove_original_nonempty(self):
        count=0
        for c in self.fixture['cases']:
            case=json.loads(c['result']['input_literal']);rows,bounds=v.problem(case)
            for w in c['lowers']:
                point=[F(x)for x in w['point_exact']]
                self.assertTrue(all(sum((a*x for a,x in zip(row,point)),F(0))<=b for row,b in zip(rows,bounds)))
                self.assertEqual(sum((F(a)*x for a,x in zip(w['q'],point)),F(0)),F(w['lower_exact']));count+=1
        self.assertEqual(count,40)

    def test_final_budget_points_seven_are_exactly_outside(self):
        c=self.fixture['cases'][1];case=json.loads(c['result']['input_literal']);rows,bounds=v.problem(case);bad=0;budget=[]
        for s in c['result']['supports']:
            if s['reason']!='ITERATION_BUDGET':continue
            self.assertFalse(s['valid']);self.assertTrue(s['returned']);self.assertEqual(s['iterations'],60);budget.append(s['query_id'])
            point=list(map(F,s['point']));violation=max(sum((a*x for a,x in zip(row,point)),F(0))-b for row,b in zip(rows,bounds));bad+=violation>0
        self.assertEqual(budget,list(range(8)));self.assertEqual(bad,7)

    def test_final_nonnegative_bounds_do_not_change_rejected_status(self):
        c=self.fixture['cases'][1];case=json.loads(c['result']['input_literal']);rows,bounds=v.problem(case)
        for s in c['result']['supports'][:8]:
            weights=list(map(F,s['weights']));self.assertTrue(all(x>=0 for x in weights));self.assertEqual(len(weights),len(rows))
            rhs=sum((w*b for w,b in zip(weights,bounds)),F(0));columns=[sum((w*row[j]for w,row in zip(weights,rows)),F(0))for j in range(2)]
            q=case['queries'][s['query_id']]['q'];upper=rhs+sum((abs(F(a)-b)for a,b in zip(q,columns)),F(0));lower=F(c['lowers'][s['query_id']]['lower_exact'])
            self.assertGreaterEqual(upper,lower);self.assertLessEqual(upper-lower,F(1e-7)*max(F(1),abs(lower)))
            self.assertFalse(s['valid']);self.assertEqual(s['reason'],'ITERATION_BUDGET')

    def test_all_projection_scope_stays_unadoptable(self):
        self.assertIn('not a new native minimal reproduction',self.fixture['scope'])
        for c in self.fixture['cases']:
            self.assertFalse(c['result']['adoptable']);self.assertFalse(c['result']['source_gate_pass']);self.assertFalse(c['timing']['adoptable'])


if __name__=='__main__':unittest.main()
