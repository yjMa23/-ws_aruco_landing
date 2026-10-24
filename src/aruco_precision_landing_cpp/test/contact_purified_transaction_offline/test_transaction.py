"""Current live callback, exact certificate adversaries and full synthetic causal output."""
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import verify_transaction as verify
old=verify.module('purified_old_synthetic',Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline/test_physical.py')
chord=verify.module('purified_endpoint_fixture',Path(__file__).resolve().parent.parent/'contact_continuous_row_chord_offline/test_row_chord.py')


def certificate():
    data,groups,records=chord.endpoints();model=data['models'][0];query=groups[1][0];r=records[5]
    r['full_backend_certificate']=True;r['raw'].update(backend_attempted=True,backend=dict(valid=True,status=0,iterations=5,dual=[1.,.5,0.,.5],bound=3.),sparse_bound=4.)
    r['provider']=dict(kind='CURRENT_NATIVE_PURIFICATION',model_id=0,revision=0,attempted=True,selected=True,valid=True,tight=True,reason='POSITIVE',rows=[0],weights=[1.],residual=[[0.,0.],[0.,0.]],upper=1.,native_bound=3.,steps=2,pivots=1,zero_steps=0,erased_weight_max=0.,kernel_s=.001,total_s=.002)
    return model,query,r


class Certificate(unittest.TestCase):
    def test_exact_sparse_same_paid_native(self):verify.upper(*certificate())
    def reject(self,change):
        m,q,r=certificate();change(m,q,r)
        with self.assertRaises((ValueError,KeyError)):verify.upper(m,q,r)
    def test_negative_weight(self):self.reject(lambda m,q,r:r['provider']['weights'].__setitem__(0,-1e-20))
    def test_negative_native_is_not_clipped(self):self.reject(lambda m,q,r:r['raw']['backend']['dual'].__setitem__(2,-1e-20))
    def test_bad_residual(self):self.reject(lambda m,q,r:r['provider']['residual'].__setitem__(0,[1e-20,2e-20]))
    def test_wrong_q(self):self.reject(lambda m,q,r:q['q'].__setitem__(0,1.1))
    def test_wrong_version(self):self.reject(lambda m,q,r:r['provider'].update(revision=1))
    def test_original_bound_cannot_be_changed(self):self.reject(lambda m,q,r:r['provider'].update(native_bound=4.))
    def test_original_solver_failure(self):self.reject(lambda m,q,r:r['raw']['backend'].update(status=1))
    def test_fake_selection_or_changed_actual_weights(self):self.reject(lambda m,q,r:r['weights'].__setitem__(0,.9))
    def test_duplicate_rows(self):self.reject(lambda m,q,r:r['provider'].update(rows=[0,0],weights=[.5,.5]))
    def test_unit_box_row_cannot_be_called_physical(self):self.reject(lambda m,q,r:r['provider'].update(rows=[4]))
    def test_nonfinite_time(self):self.reject(lambda m,q,r:r['provider'].update(total_s=float('nan')))
    def test_kernel_outside_full_time(self):self.reject(lambda m,q,r:r['provider'].update(kernel_s=.003))
    def test_failed_purification_retains_original_oracle(self):
        m,q,r=certificate();r['provider'].update(valid=False,tight=False,selected=False,upper=None,reason='deadline');r['weights']=verify.legacy_weights(m,r);verify.upper(m,q,r)
        r['weights'][0]=0.
        with self.assertRaises(ValueError):verify.upper(m,q,r)
    def test_no_native_means_no_purification(self):
        d,g,records=chord.endpoints();r=records[1];r['provider']=dict(kind='CURRENT_NATIVE_PURIFICATION',model_id=0,revision=0,attempted=False,selected=False,kernel_s=None,total_s=0.);verify.upper(d['models'][0],g[0][0],r)
        r['provider']['attempted']=True
        with self.assertRaises(ValueError):verify.upper(d['models'][0],g[0][0],r)


class Native(unittest.TestCase):
    def run_case(self,case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'input.json';p.write_text(json.dumps(case));r=subprocess.run([str(Path(os.environ['PURIFIED_BUILD'])/'purified_transaction_probe'),str(p)],capture_output=True,timeout=3.)
        return r,[v for _,_,v in verify.cpj.records(io.BytesIO(r.stdout))]
    def test_all275_members24groups550physical_curves(self):
        case=old.synthetic();r,records=self.run_case(case);self.assertEqual(r.returncode,0,r.stderr);self.assertTrue(records[0]['live_current_native_purification']);parts=verify.physical.streams(records)
        for owner,(part,clock)in enumerate(parts):
            proof=verify.physical.owner_audit(case,owner//2,owner%2*2-1,part,upper_check=verify.upper);self.assertTrue(clock['complete']);self.assertGreaterEqual(proof['counts']['upper'],1)
        self.assertEqual(records[-1]['obligations'],1100);self.assertEqual(records[-1]['interpolation_obligations'],550);self.assertFalse(records[-1]['adoptable'])
    def test_bad_axis_retains_other10_owners(self):
        case=old.synthetic();case['axes'][4]['models'][0]['problem']['a']=[1.];r,records=self.run_case(case);self.assertEqual(r.returncode,1);parts=verify.physical.streams(records);self.assertEqual(sum(c['complete']for p,c in parts),10);self.assertFalse(records[-1]['math_gate'])
    def test_stale_rejected_before_owners(self):
        case=old.synthetic();case['axes'][0]['observed']=1009.6;r,records=self.run_case(case);self.assertEqual(r.returncode,1);self.assertEqual(records[-1]['record'],'failure');self.assertFalse(any(v['record']=='owner_begin'for v in records))
    def test_nonfinite_rejected(self):
        case=old.synthetic();case['axes'][0]['observed']=float('nan');r,records=self.run_case(case);self.assertEqual(r.returncode,1);self.assertEqual(records[-1]['record'],'failure')
    def test_current_revision_is_preserved_in_live_callback(self):
        case=old.synthetic();case['axes'][0]['models'][0]['revision']=1;r,records=self.run_case(case);self.assertEqual(r.returncode,0);events=[v for v in records if v['record']=='upper' and v['provider']['model_id']==0];self.assertTrue(events);self.assertTrue(all(v['revision']==v['provider']['revision']==1 for v in events));self.assertFalse(records[-1]['adoptable'])


class RealLateTransaction(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_purified_transaction.json.xz').read_bytes()))
    def test_retained_fullP_live_certificate_exact(self):
        p=self.case['first_live_selected'];verify.upper(p['model'],p['query'],p['event']);self.assertTrue(p['event']['provider']['selected'])
    def test_native_reduction_does_not_override_cost_failure(self):
        c=self.case;self.assertEqual(c['summary']['native_calls'],40);self.assertEqual(c['summary']['upper_calls'],173);self.assertTrue(c['summary']['math_gate']);self.assertTrue(c['summary']['improvement_gate']);self.assertFalse(verify.physical.row.check_clocks(c['timing'],c['runner'],c['launcher'],True,True))
    def test_all_slow_owners_required(self):
        c=self.case;parts=[([],clock)for clock in c['owner_clocks']];self.assertEqual(len(parts),12);self.assertGreater(max(clock['finish_ms']-clock['begin_ms']for _,clock in parts),25.);self.assertFalse(verify.physical.clocks(parts,c['timing'],c['runner'],c['launcher'],c['summary'],True,True)[0])
        with self.assertRaises(ValueError):verify.physical.clocks(parts[:-1],c['timing'],c['runner'],c['launcher'],c['summary'],True,True)
    def test_original_identity_and_no_source_adoption(self):
        c=self.case;self.assertEqual(c['raw_sha256'],'4fbf9690fc96d32be6a12c48a2f478656ba990d8d4a90ea1f2f1294f7e960f0c');self.assertEqual(c['summary']['obligations'],1100);self.assertEqual(c['summary']['interpolation_obligations'],550);self.assertFalse(c['summary']['source_gate_pass']);self.assertFalse(c['summary']['adoptable']);self.assertFalse(c['summary']['full_offline_goal_pass'])
    def test_forged_native_version_cannot_relabel_real_certificate(self):
        p=self.case['first_live_selected'];p['event']['provider']['revision']+=1
        with self.assertRaises(ValueError):verify.upper(p['model'],p['query'],p['event'])
    def test_cli_stopped_before_another_trial(self):
        r=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')


if __name__=='__main__':unittest.main()
