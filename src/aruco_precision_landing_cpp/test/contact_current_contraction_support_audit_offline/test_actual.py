"""Real current-P records retain raw native mass, clocks and unchanged contractions."""
from copy import deepcopy
import gzip
import hashlib
import json
from pathlib import Path
import unittest
from audit_contraction import transaction


class ActualContraction(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path=Path(__file__).with_name('current_contraction_fixture.json.gz');cls.raw=gzip.decompress(path.read_bytes());cls.fixture=json.loads(cls.raw)
        assert hashlib.sha256(cls.raw).hexdigest()=='d817330b39edabbda7033e3b75a6c29b65008987fb37fe100f53f7104a28163e'

    def check(self,c):
        return transaction(c['model'],c['source'],c['target'],c['initial'],self.fixture['times'])

    def test_complete_native_and_unchanged_real_transactions(self):
        results={c['model']['id']:self.check(c)for c in self.fixture['cases']}
        self.assertEqual(results[158]['budget']['native'],4);self.assertEqual(results[158]['budget']['pivots'],16);self.assertEqual(results[158]['changed_rows'],344)
        self.assertEqual(results[86]['changed_rows'],0);self.assertEqual(results[86]['budget']['cached'],4)
        self.assertFalse(self.fixture['source_gate_pass']);self.assertFalse(self.fixture['full_offline_goal_pass'])

    def test_wrong_current_version_clock_sample_and_gate_are_rejected(self):
        original=next(c for c in self.fixture['cases']if c['model']['id']==158)
        for key,value in (('rhs_revision',-1),('observed',-1.),('samples',170),('queries_accepted',False)):
            c=deepcopy(original);c['target'][key]=value
            with self.assertRaises(ValueError,msg=key):self.check(c)

    def test_wrong_full_matrix_or_q_cannot_be_hidden_by_valid_sparse_rows(self):
        original=next(c for c in self.fixture['cases']if c['model']['id']==158)
        for kind in ('matrix','rhs','direction'):
            c=deepcopy(original)
            if kind=='matrix':c['source']['problem']['a'][0]+=.1
            if kind=='rhs':c['target']['problem']['b'][0]+=.1
            if kind=='direction':c['source']['results'][0]['q'][0]=1.
            with self.assertRaises(ValueError,msg=kind):self.check(c)

    def test_signed_native_mass_and_raw_solver_failure_cannot_be_clipped_to_success(self):
        original=next(c for c in self.fixture['cases']if c['model']['id']==158)
        for kind in ('negative','nonfinite','invalid','status'):
            c=deepcopy(original);b=c['source']['results'][0]['backend']
            if kind=='negative':b['dual'][0]=-1e-20
            if kind=='nonfinite':b['dual'][0]=float('nan')
            if kind=='invalid':b['valid']=False
            if kind=='status':b['status']=1
            with self.assertRaises((ValueError,OverflowError),msg=kind):self.check(c)
