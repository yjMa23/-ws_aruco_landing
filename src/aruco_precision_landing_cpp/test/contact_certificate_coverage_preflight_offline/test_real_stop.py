"""Small retained full-P counterexamples; no archive can qualify a producer."""
from copy import deepcopy
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import subprocess
import unittest
from unittest.mock import patch
from coverage_math import old
from coverage_basis import prepare,certificate,check
from coverage_caps import comparison


class RealStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        raw=(Path(__file__).parent/'fixtures/single_family_stop.json.xz').read_bytes()
        if hashlib.sha256(raw).hexdigest()!='4a4921504abaac8c43e788d05f116a9b004f761480775d57baa4ce1460194b1c':raise ValueError('FROZEN_REAL_COUNTEREXAMPLES')
        cls.data=json.loads(lzma.decompress(raw))

    def test_all_four_retained_models_reproduce_full_original_nonnegative_certificates_and_weakening(self):
        for item in self.data['examples']:
            m=item['model'];expected=item['expected'];ctx=prepare(m,item['families'][str(expected['selected_family_id'])]);candidate=[]
            with patch.object(subprocess,'Popen',side_effect=AssertionError('NO_PRODUCER_OR_LP')):
                for p in expected['proofs']:
                    actual=certificate(ctx,p['query']);self.assertEqual(actual,p['certificate']);candidate.append(check(m,p['query'],actual))
            old_upper=[]
            for r in item['baseline_proposals']:
                q=dict(q=r['q'],constant_exact='0');p=r['proofs'][0]
                if p['family']>=0:old.completed.family(m,q,item['families'][str(p['family'])],p)
                self.assertEqual(old.row.demand.certificate(m,q,p),F(r['upper']));old_upper.append(r['upper'])
            result=comparison(m['spec'],[old_upper[:2],old_upper[2:]],[candidate[:2],candidate[2:]])
            self.assertEqual(result,expected['comparison']);self.assertFalse(result['not_weaker'])

    def test_first_counterexample_has_two_unitbox_fallbacks_and_does_not_preserve_product_shrinkage(self):
        x=self.data['examples'][0]['expected'];self.assertEqual(x['id'],2);self.assertEqual(x['selected_family_id'],19);self.assertEqual([p['certificate']['selected']for p in x['proofs']],['single_recorded_position_family','unit_box','unit_box','single_recorded_position_family']);self.assertGreater(F(x['comparison']['amplitude_increase_exact']),0);self.assertTrue(all(F(v)>0 for v in x['comparison']['beta_increase_exact']))

    def test_real_certificates_reject_changed_rhs_query_version_and_negative_mass(self):
        item=self.data['examples'][0];m=item['model'];v=item['expected']['proofs'][0];p=v['certificate']
        bad=deepcopy(m);bad['problem']['b'][p['rows'][0]]+=.125
        with self.assertRaises(ValueError):check(bad,v['query'],p)
        for kind in ('q','revision','negative'):
            q=deepcopy(v['query']);proof=deepcopy(p)
            if kind=='q':q['q'][2]=1.
            if kind=='revision':q['revision']+=1
            if kind=='negative':proof['weights_exact'][0]='-1'
            with self.assertRaises(ValueError,msg=kind):check(m,q,proof)

    def test_unknown_causal_coverage_and_missing_adoption_clocks_do_not_become_zero_or_success(self):
        x=self.data;self.assertEqual(x['input_sha256'],old.INPUT_SHA);self.assertEqual(x['owner_sha256'],old.OWNER_SHA);self.assertEqual(x['aggregate']['weakened_models'],272);self.assertEqual(x['aggregate']['fixed_route_status'],'STOP');self.assertEqual(x['coverage_status'],'UNKNOWN');self.assertIsNone(x['workload_gate_85_percent']);self.assertTrue(x['physical']['all200_exact_intervals_equal']);self.assertTrue(x['physical']['quarter_gate']);self.assertEqual(x['audit_native_solver_calls'],0)
        for k in ('allow_new_complete_candidate','source_gate_pass','adoptable','full_offline_goal_pass'):self.assertIs(x[k],False)
        for k in ('observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(x[k])
