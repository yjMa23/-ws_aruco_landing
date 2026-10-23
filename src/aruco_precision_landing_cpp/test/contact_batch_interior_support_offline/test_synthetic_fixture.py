"""Immutable eight-request actual synthetic output, no producer re-execution."""
import copy
import hashlib
import json
import lzma
from pathlib import Path
import unittest
import verify_synthetic as v


class SyntheticActualRegression(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        raw=lzma.decompress((Path(__file__).parent/'fixtures/synthetic_batch.jsonl.xz').read_bytes())
        assert hashlib.sha256(raw).hexdigest()=='8890bbf2b94149acc7b5bf762479e65d24a056cb85ff1e36983dd8efe7ff8757'
        cls.records=[json.loads(line)for line in raw.splitlines()]

    def test_actual_all_support_and_phase_math(self):
        r=v.verify(self.records);self.assertTrue(r['pass_synthetic_math']);self.assertEqual(len(r['nonzero_support_proofs']),21)

    def test_actual_negative_raw_not_clipped(self):
        r=copy.deepcopy(self.records);r[0]['supports'][0]['weights'][0]=-1e-300
        with self.assertRaises(ValueError):v.verify(r)

    def test_fake_outer_and_loose_bound_refused(self):
        for value in(0.,2.):
            r=copy.deepcopy(self.records);r[0]['supports'][0]['U']=[value,value]
            with self.assertRaises(ValueError):v.verify(r)

    def test_stale_and_changed_physical_inputs_refused(self):
        for field in('revision','problem','queries'):
            r=copy.deepcopy(self.records)
            if field=='revision':r[0][field]=2
            elif field=='problem':r[0][field]['b'][0]=.4
            else:r[0][field][0][0]=-1.
            with self.assertRaises(ValueError):v.verify(r)

    def test_scope_and_eof_refused(self):
        for r in(self.records[:-1],self.records+[self.records[-1]]):
            with self.assertRaises(ValueError):v.verify(r)
        r=copy.deepcopy(self.records);r[0]['source_gate_pass']=True
        with self.assertRaises(ValueError):v.verify(r)

    def test_full_point_and_fused_identity_refused(self):
        r=copy.deepcopy(self.records);r[2]['phase']['point']=[0.,0.]
        with self.assertRaises(ValueError):v.verify(r)
        r=copy.deepcopy(self.records);r[2]['phase']['support_index']=88
        with self.assertRaises(ValueError):v.verify(r)

    def test_empty_physical_sum_not_rounded_to_one(self):
        r=copy.deepcopy(self.records);r[4]['phase']['S_I']=[2.,2.]
        with self.assertRaises(ValueError):v.verify(r)

    def test_zero_has_complete_weights_and_no_nonempty_authority(self):
        r=copy.deepcopy(self.records);r[6]['supports'][0]['weights']=[]
        with self.assertRaises(ValueError):v.verify(r)
        r=copy.deepcopy(self.records);r[6]['phase']['state']=1
        with self.assertRaises(ValueError):v.verify(r)

    def test_nonfinite_certificate_refused(self):
        r=copy.deepcopy(self.records);r[0]['supports'][0]['B'][1]=float('inf')
        with self.assertRaises(ValueError):v.verify(r)


if __name__=='__main__':unittest.main()
