"""One actual rounding counterexample; no solver, producer, QR or GT execution."""
import copy
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import unittest

import verify_exact as exact

HERE=Path(__file__).resolve().parent
PARENT=HERE.parent/'contact_primal_stream_offline/fixtures/model107_guard_gap.json.xz'
FIXTURE=HERE/'fixtures/model107_exact_certificate.json.xz'
PARENT_SHA='6443872def5c3445433999a04e93dda718fc3092b6cebe5cd73bae866d92a19a'
FIXTURE_SHA='2246247432f328c4f302298710c1ed4eaf217d92fc6e5acfb9d7a55097e0c0d0'


class ActualExactCertificateRegression(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        assert hashlib.sha256(PARENT.read_bytes()).hexdigest()==PARENT_SHA
        assert hashlib.sha256(FIXTURE.read_bytes()).hexdigest()==FIXTURE_SHA
        cls.old=json.loads(lzma.decompress(PARENT.read_bytes()))
        cls.new=json.loads(lzma.decompress(FIXTURE.read_bytes()))

    def test_original_guard_certificate_stays_valid_but_tightness_fails(self):
        old=self.old
        result=exact.old.check_support(old['case']['problem'],old['query'],old['support'],
                                       old['independent_lower']['point_exact'])
        self.assertTrue(result['certificate_pass'])
        self.assertFalse(result['pass_math'])
        self.assertEqual(result['reason'],'TIGHTNESS_GAP')
        self.assertEqual(result['gap_exact'],old['independent_proof']['gap_exact'])
        self.assertTrue(old['candidate_stopped'])

    def test_actual_exact_certificate_passes_the_same_full_problem_and_lower(self):
        old,new=self.old,self.new
        source=new['source']
        self.assertEqual(set(new),{'support','source'})
        self.assertEqual(source['parent_fixture']['sha256'],PARENT_SHA)
        self.assertEqual((source['case_id'],source['model_index'],source['query_id']),(4,107,2))
        for field in ('matrix_sha256','key','rhs_revision','frame_id','samples'):
            self.assertEqual(source[field],old['case'][field])
        self.assertEqual(source['protocol_sha256'],exact.PROTOCOL_SHA)
        self.assertTrue(source['retained_from_actual_output'])
        self.assertFalse(source['certificate_recomputed_during_extraction'])
        self.assertTrue(source['old_candidate_STOP_unchanged'])
        result=exact.check_support(old['case']['problem'],old['query'],new['support'],
                                   old['independent_lower']['point_exact'])
        self.assertTrue(result['certificate_pass'])
        self.assertTrue(result['pass_math'])
        self.assertTrue(result['exact']['actual_transpose_equations_pass'])
        self.assertTrue(result['exact']['integer_floor_verified'])
        self.assertEqual(result['lower_exact'],old['independent_lower']['lower_exact'])
        self.assertLess(F(result['gap_exact']),F(old['independent_proof']['gap_exact']))
        self.assertEqual(source['H_s'],0)
        self.assertFalse(source['source_gate_pass'])
        self.assertFalse(source['full_offline_goal_pass'])

    def test_negative_raw_is_preserved_and_clipping_cannot_replace_new_weights(self):
        support=self.new['support']
        self.assertTrue(exact.old.bits_equal(support['raw_lambda'],self.old['support']['raw_lambda']))
        self.assertEqual([i for i,v in enumerate(support['raw_lambda'])if v<0],[2])
        self.assertEqual(support['raw_rows'],support['exact']['rows'])
        self.assertEqual(support['exact']['lambda_exact'][2],'0')
        self.assertEqual(support['weights'][2],0.)
        clipped=[max(0.,v)for v in support['raw_lambda']]
        self.assertFalse(exact.old.bits_equal(support['weights'],clipped))
        changed=copy.deepcopy(support)
        changed['weights']=changed['exact']['weights']=clipped
        with self.assertRaisesRegex(ValueError,'NOT_INTEGER_FLOOR_BINARY64_WEIGHT'):
            exact.check_support(self.old['case']['problem'],self.old['query'],changed,
                                self.old['independent_lower']['point_exact'])


if __name__=='__main__':
    unittest.main()
