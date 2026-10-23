"""Known-data failure regression only; no native or map replay."""
from fractions import Fraction as F
import json
import lzma
from pathlib import Path
import unittest
import verify_joint as v


class ActualRejectionTests(unittest.TestCase):
    def setUp(self):self.r=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/actual_rejection.json.xz').read_bytes()))
    def test_original_identity_and_dual_sign_failure_are_preserved(self):
        case=json.loads(self.r['input_literal']);s=self.r['failed'];anchor=self.r['anchor']
        self.assertEqual(case['model_index'],268);self.assertEqual(case['frame_id'],193);self.assertEqual(case['rhs_revision'],21)
        self.assertEqual(case['origin'],1009.65);self.assertEqual(s['query_id'],1);self.assertEqual(s['anchor_query_id'],4)
        self.assertEqual(case['queries'][1]['context']['tau'],.13);self.assertEqual(case['queries'][4]['context']['tau'],.145)
        self.assertFalse(s['valid']);self.assertTrue(s['numeric_gate']);self.assertTrue(s['transferred']);self.assertEqual(s['point'],anchor['point'])
        self.assertEqual([(i,w)for i,w in enumerate(s['weights'])if w<0],[(210,-.00020552715804606284)])
        rows,bounds=v.v.problem(case)
        with self.assertRaisesRegex(ValueError,'NEGATIVE_MULTIPLIER'):v.v.sums(rows,bounds,s)
    def test_actual_P_has_a_certified_feasible_anchor_not_physical_impossibility(self):
        case=json.loads(self.r['input_literal']);anchor=self.r['anchor'];v.support(case['problem'],anchor['q'],anchor)
        self.assertTrue(self.r['readonly_report']['original_numeric_gate']);self.assertFalse(self.r['readonly_report']['conditioning_or_shared_face_impossibility_proved'])
    def test_simple_positive_part_still_violates_original_tightness(self):
        case=json.loads(self.r['input_literal']);s=self.r['failed'];rows,bounds=v.v.problem(case);weights=[max(F(0),F(x))for x in s['weights']]
        b=sum((w*h for w,h in zip(weights,bounds)),F(0));c=[sum((w*row[j]for w,row in zip(weights,rows)),F(0))for j in range(7)]
        upper=b+sum((abs(F(q)-cj)for q,cj in zip(s['q'],c)),F(0));lower=F(self.r['fixed_L']['lower_exact']);gap=upper-lower
        self.assertEqual(gap,F(self.r['readonly_report']['hypothetical_gap_exact']));self.assertGreater(gap,F(1e-7)*max(F(1),abs(lower)))
        self.assertTrue(self.r['readonly_report']['no_runtime_weights_or_status_changed']);self.assertEqual(self.r['readonly_report']['candidate_status'],'STOP')
    def test_complete_cost_alone_stops_candidate(self):
        receipt=json.loads(self.r['execution_literal']);self.assertEqual(receipt['exit_code'],1);self.assertTrue(receipt['protected_unchanged'])
        self.assertEqual(receipt['parent_outer_ns'],39507920);self.assertGreater(receipt['parent_outer_ns'],25000000)
        self.assertGreater(sum(map(F,self.r['case_math_s']),F(0)),F(.025));self.assertFalse(receipt['source_gate_pass'])
        self.assertEqual(self.r['actual_raw_sha256'],'7ad02741ba7cd2bfe82bbaed21418d9f25b37d7d3463ef0c27f9f418a1ce5d5f')
    def test_same_failed_query_has_an_existing_tight_positive_certificate(self):
        case=json.loads(self.r['input_literal']);reference=self.r['existing_positive_reference'];q=self.r['failed']['q']
        self.assertEqual(reference['q'],q);v.support(case['problem'],q,reference);self.assertGreater(min(reference['weights']),0.)
        self.assertLess(F(reference['U'][1])-F(self.r['fixed_L']['lower_exact']),F(1e-7))
        self.assertTrue(self.r['existing_positive_report']['no_old_or_new_native_replayed'])
        self.assertFalse(self.r['existing_positive_report']['source_gate_pass'])


if __name__=='__main__':unittest.main()
