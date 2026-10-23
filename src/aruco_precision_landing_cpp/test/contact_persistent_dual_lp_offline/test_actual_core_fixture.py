"""Seen model107 regression: only read the original new certificate, no solver."""
import copy
import hashlib
import json
import lzma
from pathlib import Path
import unittest

import verify_core as c


class ActualCoreRegression(unittest.TestCase):
    def setUp(self):
        p=Path(__file__).parent/'fixtures/model107_persistent_certificate.json.xz'
        data=p.read_bytes();self.assertEqual(hashlib.sha256(data).hexdigest(),'bd96b1cb3feea0655e0a310bf99ef1c273ba768ade3d6c0e346d078e6324eb4c')
        self.data=json.loads(lzma.decompress(data))

    def test_original_full_p_three_directions_and_fixed_independent_lowers(self):
        self.assertIs(self.data['seen_regression_only'],True)
        self.assertEqual(self.data['actual_raw_sha256'],'9c30b95c7243a4355f9c3a5803506bb56c5a08a8d62fee3c8748d4bab1bd2a80')
        case=self.data['case'];self.assertEqual(case['model_index'],107)
        lowers={x['query_id']:x for x in self.data['lowers']}
        for raw in self.data['results']:
            q=case['queries'][raw['query_id']];self.assertIn(q['context']['tau'],(.135,.14,.145))
            proof=c.check_proof(case['problem'],q['q'],raw,4,list(range(len(case['problem']['b'])+14)),lower=lowers[q['id']]['point_exact'])
            self.assertTrue(proof['certificate_pass']and proof['tight'])

    def test_micro_negative_and_forged_interval_stay_rejected(self):
        case=self.data['case'];original=self.data['results'][0];q=case['queries'][original['query_id']]
        for field in('library_weights','U'):
            raw=copy.deepcopy(original)
            if field=='U':raw['certificate']['U'][1]=-1.
            else:raw[field][0]=-1e-300
            with self.assertRaises(ValueError):
                c.check_proof(case['problem'],q['q'],raw,4,list(range(len(case['problem']['b'])+14)))


if __name__=='__main__':unittest.main()
