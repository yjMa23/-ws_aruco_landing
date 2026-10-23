"""Seen rejected history projection; pure replay, never calls native or LP."""
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import unittest

import verify_full as reader


class FullHistoryRegression(unittest.TestCase):
    def setUp(self):
        data=(Path(__file__).parent/'fixtures/persistent_full_history_negative.json.xz').read_bytes()
        self.assertEqual(hashlib.sha256(data).hexdigest(),'c0e2efa3629dfd3149c3c1857bf648f7eecbb6e4f5e011f6ecd73fa72dc612cc')
        self.data=json.loads(lzma.decompress(data));self.cases=[];self.raw=[]
        for item in self.data['history']:
            self.assertEqual(hashlib.sha256(item['input_literal'].encode()).hexdigest(),item['input_literal_sha256'])
            self.assertEqual(hashlib.sha256(item['raw_literal'].encode()).hexdigest(),item['raw_literal_sha256'])
            case=json.loads(item['input_literal']);raw=json.loads(item['raw_literal'])
            self.assertEqual(raw['case_sha256'],item['input_literal_sha256']);self.cases.append(case);self.raw.append(raw)

    def test_original_history_identity_and_failure_are_preserved(self):
        self.assertIs(self.data['seen_regression_only'],True)
        self.assertEqual(self.data['raw_sha256'],'81e75c0e3fd56ce4510862f459df759b1f5bdfed51e3fbd16b3bcedf1971f42d')
        self.assertEqual([c['id']for c in self.cases],[528,529,838,1467])
        for case in self.cases:
            self.assertEqual(case['key'],[0,4,0,27]);self.assertEqual(reader.old.matrix_sha256(case['problem']),case['matrix_sha256'])
        case=self.cases[-1];raw=self.raw[-1];self.assertEqual((case['model_index'],case['frame_id']),(107,100))
        failed=raw['supports'][0];self.assertFalse(failed['valid']);self.assertTrue(failed['native_called'])
        self.assertEqual((failed['status'],failed['reason']),(0,'RAW_WEIGHTS_OR_POINT'))
        self.assertEqual(min(failed['library_weights']),-3.594040824259965e-13)

    def test_strict_nonempty_witness_does_not_turn_raw_failure_into_pass(self):
        case=self.cases[-1];rows,bounds,n=reader.core.augmented(case['problem'])
        point=list(map(F,self.data['independent_nonempty_point']));self.assertEqual(len(point),n)
        self.assertTrue(all(sum((F(a)*x for a,x in zip(row,point)),F(0))<=F(b)for row,b in zip(rows,bounds)))
        self.assertEqual(self.data['independent_point_source']['matrix_sha256'],case['matrix_sha256'])
        failed=self.raw[-1]['supports'][0]
        with self.assertRaises(ValueError):
            reader.core.check_proof(case['problem'],case['queries'][0]['q'],failed,case['id'],failed['library_to_canonical'])

    def test_invalidation_after_negative_has_no_hidden_retry(self):
        life=reader.Lifecycle()
        for case,raw in zip(self.cases,self.raw):
            state=life.synchronize(case,raw['update'])
            if raw['phase']is not None:
                phase=raw['phase'];mapping=life.mapping(state,phase,True)
                self.assertTrue(reader.core.check_proof(case['problem'],[],phase,case['id'],mapping,phase=True)['certificate_pass'])
                life.after(state,phase)
            for query,support in zip(case['queries'],raw['supports']):
                mapping=life.mapping(state,support,False)
                if support['valid']:
                    self.assertTrue(reader.core.check_proof(case['problem'],query['q'],support,case['id'],mapping)['certificate_pass'])
                else:
                    with self.assertRaises(ValueError):reader.core.check_proof(case['problem'],query['q'],support,case['id'],mapping)
                life.after(state,support)
        following=self.raw[-1]['supports'][1:];self.assertEqual(len(following),19)
        self.assertTrue(all(not s['valid']and not s['native_called']and s['reason']=='STALE_OR_INVALID_REVISION'for s in following))


if __name__=='__main__':unittest.main()
