"""Read-only known-data regression; no LP, linear step, timing or GT rerun."""
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import unittest
import verify_synthetic as v
import verify_newton as n

ROOT=Path(__file__).parent


def fixture(name):return json.loads(lzma.decompress((ROOT/'fixtures'/name).read_bytes()))


class ActualProjectionTests(unittest.TestCase):
    def test_actual_120_math_success_is_still_cost_stop(self):
        r=fixture('screen_cost_stop.json.xz');receipt=json.loads(r['execution_literal'])
        self.assertEqual(r['full_raw_sha256'],'8979c08ff8874e964a49c50ad6eb0bf5585fa99903af46351df9f6e255bb2aea')
        self.assertEqual(hashlib.sha256(r['execution_literal'].encode()).hexdigest(),'6e70f0b814ec659961b2e3b33dd4d40375677c47b5136ac7e1f497e675319851')
        self.assertEqual(receipt['exit_code'],0);self.assertTrue(receipt['protected_unchanged'])
        self.assertTrue(r['all_120_original_math_pass']);self.assertFalse(r['pass_screen']);self.assertFalse(r['source_gate_pass']);self.assertFalse(r['full_offline_goal_pass'])
        self.assertEqual(receipt['parent_outer_ns'],66794145);self.assertGreater(receipt['parent_outer_ns'],25000000)
        math=sum(map(F,r['case_math_s']),F(0));self.assertGreater(math,F(.025));self.assertLess(math,F(receipt['parent_outer_ns'],10**9))

    def test_selected_real_witnesses_weights_full_P_and_fixed_L(self):
        r=fixture('screen_cost_stop.json.xz');self.assertEqual(len(r['selected']),4)
        for item in r['selected']:
            case=json.loads(item['input_literal']);p=case['problem'];rows,bounds=v.problem(case);s=item['support'];q=s['q'];old=item['lower']
            self.assertEqual(q,case['queries'][s['query_id']]['q']);self.assertEqual(old['q'],q);self.assertEqual(old['matrix_sha256'],case['matrix_sha256'])
            self.assertTrue(s['valid']);self.assertTrue(s['returned']);self.assertTrue(s['numeric_gate'])
            lower=v.lower_witness(p,q,s['point'],s['witness']);v.inside(lower,s['L']);w,b,c=v.sums(rows,bounds,s);self.assertGreater(min(w),0)
            exact=b+sum((abs(F(x)-y)for x,y in zip(q,c)),F(0));self.assertGreaterEqual(F(s['U'][1]),exact)
            point=list(map(F,old['point_exact']));v.strict_point_exact(rows,bounds,point)
            frozen=sum((F(x)*y for x,y in zip(q,point)),F(0));self.assertEqual(frozen,F(old['lower_exact']))
            self.assertLessEqual(F(s['U'][1])-frozen,F(1e-7)*max(F(1),abs(frozen)))
            self.assertLessEqual(F(s['U'][1])-F(s['L'][0]),F(1e-9*max(1.,abs(s['L'][0]))))

    def test_actual_original_Gram_breakdown_affine_step_exact_KKT(self):
        r=fixture('recorded_affine.json.xz')
        old=json.loads(lzma.decompress((ROOT.parent/'contact_batch_interior_diagnostic_offline/fixtures/case0_llt_failure.json.xz').read_bytes()))
        data={name:value.encode()for name,value in r['raw'].items()}
        for name,value in data.items():self.assertEqual(hashlib.sha256(value).hexdigest(),r['sha256'][name])
        trace=old['raw']['stderr'].encode();report=n.verify(data['input.jsonl'],data['stdout.jsonl'],trace)
        self.assertTrue(report['pass_newton']);self.assertEqual(report['LP_iterations'],0);self.assertFalse(report['source_gate_pass'])

    def test_corrupted_actual_step_or_original_trace_rejected(self):
        r=fixture('recorded_affine.json.xz')
        with self.assertRaises(ValueError):n.verify(r['raw']['input.jsonl'].encode(),r['raw']['stdout.jsonl'].encode(),b'{}\n')


if __name__=='__main__':unittest.main()
