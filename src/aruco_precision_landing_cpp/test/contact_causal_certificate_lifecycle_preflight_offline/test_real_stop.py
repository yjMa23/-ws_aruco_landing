"""Real same-q past certificates stay valid while 123 next-contraction proposals weaken."""
from copy import deepcopy
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import unittest
from lifecycle_math import reuse,caps


class RealPastStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        raw=(Path(__file__).parent/'fixtures/past_certificate_stop.json.xz').read_bytes()
        if hashlib.sha256(raw).hexdigest()!='ee7e0425a9fb958d095e4cee0364bb248b64a34e191c7f4619f805ad856908a3':raise ValueError('ORIGINAL_REAL_PAST_CERTIFICATE_FAILURES')
        cls.data=json.loads(lzma.decompress(raw))

    def test_all_retained_real_models_reproduce_full_current_proofs_and_business_consequences(self):
        for item in self.data['examples']:
            m=item['model'];x=item['expected'];proofs=[reuse(m,p,193)for p in x['past_certificates']];self.assertEqual(proofs,x['proofs']);upper=[p['upper_exact']for p in proofs];self.assertEqual(caps.comparison(m['spec'],x['comparison']['baseline']['upper_binary64'],[upper[:2],upper[2:]]),x['comparison'])

    def test_149_neutral_models_do_not_cancel_123_real_weakening_failures(self):
        x=self.data;self.assertEqual(x['status_counts'],dict(STOP=123,PASS_NECESSARY_ONLY=149));self.assertEqual(x['fixed_strategy_status'],'STOP');first=x['examples'][0]['expected'];self.assertEqual(first['id'],2);self.assertTrue(all(p['frame']==190 for p in first['past_certificates']));self.assertGreater(F(first['comparison']['amplitude_increase_exact']),0);self.assertTrue(all(F(x)>0 for x in first['comparison']['beta_increase_exact']));self.assertEqual(x['examples'][1]['expected']['status'],'PASS_NECESSARY_ONLY')

    def test_real_stable_middle_box_is_not_moved_or_replaced_by_reader_tail_box(self):
        item=self.data['examples'][0];p=item['model']['problem'];n=p['columns'];self.assertEqual(n,7)
        for j in range(n):
            for k,sign in enumerate((1.,-1.)):
                row=214+2*j+k;self.assertEqual(p['a'][row*n:(row+1)*n],[sign if i==j else 0. for i in range(n)]);self.assertEqual(p['b'][row],1.)
        for past,proof in zip(item['expected']['past_certificates'],item['expected']['proofs']):self.assertEqual(past['rows'],proof['rows'])

    def test_actual_generation_change_and_nonfinite_unconsumed_current_row_are_rejected_without_health_or_clocks(self):
        item=self.data['examples'][0];saved=item['expected']['past_certificates'][0];m=deepcopy(item['model']);m['key'][2]+=1
        with self.assertRaises(ValueError):reuse(m,saved,193)
        m=deepcopy(item['model']);m['problem']['b'][-1]=float('nan')
        with self.assertRaises(ValueError):reuse(m,saved,193)
        x=self.data;self.assertEqual(x['whole_previous_P_monotonicity'],'UNKNOWN')
        for k in ('source_gate_pass','adoptable','full_offline_goal_pass'):self.assertIs(x[k],False)
        for k in ('complete_causal_source_cost','observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(x[k])
