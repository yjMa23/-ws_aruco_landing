"""Original-P expansion provenance and causal full transactions, no stopped real replay."""
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import verify_completed as verify
old=verify.live.module('completed_synthetic',Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline/test_physical.py')


def example():
    model=dict(id=0,revision=0,problem=dict(columns=2,a=[1.,0.,-1.,0.],b=[.2,.3]));q=dict(q=[-1.,0.],constant_exact='0');f=dict(id=0,axis=2,columns=2,original_rows=2,source_group=0,source_leaf=0,rows=[0]);p=dict(family=0,rows=[1],weights=[1.],signed_weights=[-1.],residual=[[0.,0.],[0.,0.]],upper=.3);return model,q,f,p


class Proof(unittest.TestCase):
    def test_exact_opposite_carries_negative_term(self):
        m,q,f,p=example();verify.family(m,q,f,p)
    def reject(self,change):
        m,q,f,p=example();change(m,q,f,p)
        with self.assertRaises((ValueError,KeyError)):verify.family(m,q,f,p)
    def test_negative_term_cannot_be_clipped(self):self.reject(lambda m,q,f,p:p.update(rows=[],weights=[]))
    def test_wrong_original_row_rejected(self):self.reject(lambda m,q,f,p:p.update(rows=[0]))
    def test_forged_residual_rejected(self):self.reject(lambda m,q,f,p:p.update(residual=[[1.,1.],[0.,0.]]))
    def test_nonnegative_claim_cannot_fabricate_signed_mode(self):self.reject(lambda m,q,f,p:p.update(signed_weights=[1.]))
    def test_negative_output_weight_rejected(self):self.reject(lambda m,q,f,p:p.update(weights=[-1.]))
    def test_full_rhs_cost_is_paid(self):self.reject(lambda m,q,f,p:p.update(upper=.2))
    def test_almost_zero_sum_is_not_exact_identity(self):
        m=dict(problem=dict(columns=2,a=[1.,0.,1e-20,0.,-1.,0.,0.,0.],b=[1.]*4));self.assertEqual(verify.opposite(m,1),[])
    def test_unitbox_is_original_row_structure(self):
        m,q,f,p=example();self.assertEqual(verify.opposite(m,4),[5])
    def test_four_original_rows_form_exact_identity(self):
        p=dict(columns=7,a=[-1.,-1.,-1.,0.,0.,0.,0.,-1.,1.,1.,0.,0.,0.,0.,1.,-1.,1.,0.,0.,0.,0.,1.,1.,-1.,0.,0.,0.,0.],b=[.5]*4);self.assertEqual(verify.opposite(dict(problem=p),0),[1,2,3])

    def test_changed_target_P_cannot_reuse_an_old_reverse_row(self):
        self.reject(lambda m,q,f,p:m['problem']['a'].__setitem__(3,1.))
    def test_missing_or_bad_signed_shape_rejected(self):
        self.reject(lambda m,q,f,p:p.update(signed_weights=[-1.,0.]))
        self.reject(lambda m,q,f,p:p.update(signed_weights=None))
    def test_nonfinite_signed_coefficient_rejected(self):
        self.reject(lambda m,q,f,p:p.update(signed_weights=[float('nan')]))


    def test_bool_cannot_impersonate_original_family_source_zero(self):
        self.reject(lambda m,q,f,p:f.update(source_leaf=False))



class Native(unittest.TestCase):
    @staticmethod
    def run_case(case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'synthetic.json';p.write_text(json.dumps(case));r=subprocess.run([str(Path(os.environ['COMPLETED_FAMILY_BUILD'])/'completed_family_probe'),str(p)],capture_output=True,timeout=3.)
        return r,[verify.previous.expand(v)for _,_,v in verify.previous.cpj.records(io.BytesIO(r.stdout))]
    def test_all275_24groups1100endpoints550physical_bounds(self):
        data=old.synthetic();r,values=self.run_case(data);self.assertEqual(r.returncode,0,r.stderr);parts=verify.physical.streams(values)
        for owner,(part,clock)in enumerate(parts):verify.physical.owner_audit(data,owner//2,owner%2*2-1,part,upper_check=verify.live.upper,family_check=verify.family);self.assertTrue(clock['complete'])
        self.assertEqual(values[-1]['obligations'],1100);self.assertEqual(values[-1]['interpolation_obligations'],550);self.assertFalse(values[-1]['adoptable'])
    def test_bad_axis_keeps_other10_owners_and_proofs(self):
        data=old.synthetic();data['axes'][4]['models'][0]['problem']['a']=[1.];r,values=self.run_case(data);self.assertEqual(r.returncode,1);parts=verify.physical.streams(values);self.assertEqual(sum(c['complete']for p,c in parts),10)
        for owner,(part,clock)in enumerate(parts):
            if clock['complete']:verify.physical.owner_audit(data,owner//2,owner%2*2-1,part,upper_check=verify.live.upper,family_check=verify.family)
    def test_stale_before_owners(self):
        data=old.synthetic();data['axes'][0]['observed']=1009.6;r,values=self.run_case(data);self.assertEqual(r.returncode,1);self.assertFalse(any(x['record']=='owner_begin'for x in values))
    def test_nonfinite_rejected(self):
        data=old.synthetic();data['axes'][0]['observed']=float('nan');r,values=self.run_case(data);self.assertEqual(r.returncode,1);self.assertEqual(values[-1]['record'],'failure')


class Clocks(unittest.TestCase):
    def test_complete_scope_still_includes_all_work(self):
        t,r,l=old.clocks();parts=verify.physical.streams(old.framing());self.assertTrue(verify.physical.clocks(parts,t,r,l,dict(joined_ms=9.),True,True)[0])
    def test_late_whole_transaction_not_rescued_by_valid_math(self):
        t,r,l=old.clocks();t.update(core_inclusive_ms=26.,internal_inclusive_ms=28.);r['subprocess_through_fsync_ms']=30.;l['launcher_total_ms']=40.;self.assertFalse(verify.physical.clocks(verify.physical.streams(old.framing()),t,r,l,dict(joined_ms=9.),True,True)[0])
    def test_missing_slow_owner_rejected(self):
        t,r,l=old.clocks()
        with self.assertRaises(ValueError):verify.physical.clocks(verify.physical.streams(old.framing())[:-1],t,r,l,dict(joined_ms=9.),True,True)


class RealLate(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_completed_family.json.xz').read_bytes()))
    def test_actual_native_sources_and_signed_original_certificates(self):
        for sample in self.case['selected'].values():
            u=sample['source_upper'];verify.live.upper(sample['source_model'],dict(q=u['q']),u);verify.family(sample['target_model'],sample['query'],sample['family'],sample['proof']);self.assertEqual(sample['family']['rows'],[i for i,w in enumerate(u['weights'])if w>0])
    def test_actual_quartet_uses_all_three_original_rows(self):
        c=self.case['selected']['quartet'];self.assertTrue(any(w<0 and len(verify.opposite(c['target_model'],i))==3 for i,w in zip(c['family']['rows'],c['proof']['signed_weights'])));p=dict(c['proof']);p.update(rows=[],weights=[])
        with self.assertRaises(ValueError):verify.family(c['target_model'],c['query'],c['family'],p)
    def test_full_reduction_and_math_do_not_override_late_whole_cost(self):
        c=self.case;r=c['report'];self.assertTrue(r['pass_math']);self.assertTrue(r['discovery_reduction_gate']);self.assertTrue(r['improvement_gate']);self.assertEqual(r['counts'],dict(upper=77,native=26,lower=12,phase=10));self.assertFalse(verify.physical.row.check_clocks(c['timing'],c['runner'],c['launcher'],True,True));self.assertFalse(r['development_pass'])
    def test_all_slow_owners_and_output_cost_are_required(self):
        c=self.case;p=[([],clock)for clock in c['owner_clocks']];self.assertFalse(verify.physical.clocks(p,c['timing'],c['runner'],c['launcher'],c['summary'],True,True)[0])
        with self.assertRaises(ValueError):verify.physical.clocks(p[:-1],c['timing'],c['runner'],c['launcher'],c['summary'],True,True)
    def test_raw_identity_and_no_complete_source_or_window(self):
        c=self.case;self.assertEqual(c['raw_sha256'],'9526e49d91e5b48951f85c5c5f9d5429838a62c38efbbfdab03aabab5a0c6c3c');self.assertEqual(c['report']['original_row_completion']['signed_proofs'],617)
        for key in ('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):self.assertFalse(c['report'][key])
        for key in ('observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(c['report'][key])
    def test_stopped_cli_cannot_restart_fixed_execution(self):
        r=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')


if __name__=='__main__':unittest.main()
