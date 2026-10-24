"""New probe full synthetic/fault coverage, strict clock exclusion and typed bit identity."""
import copy
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import verify_equivalent as verify
old=verify.previous.live.module('equivalent_previous_tests',Path(__file__).resolve().parent.parent/'contact_completed_family_offline/test_completed.py')


class Native(old.Native):
    @staticmethod
    def run_case(case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'input.json';p.write_text(json.dumps(case));r=subprocess.run([str(Path(os.environ['EQUIVALENT_EXECUTION_BUILD'])/'equivalent_execution_probe'),str(p)],capture_output=True,timeout=3.)
        return r,[verify.previous.previous.expand(v)for _,_,v in verify.previous.previous.cpj.records(io.BytesIO(r.stdout))]


class Identity(unittest.TestCase):
    def setUp(self):
        self.a=[dict(record='upper',total_s=1.,weights=[1.,-0.],provider=dict(kernel_s=.1,total_s=.2,selected=True),raw=dict(total_s=.5,status=0)),dict(record='summary',joined_ms=2.,H_s=0,native_calls=26,adoptable=False)]
    def test_explicit_elapsed_fields_only_may_change(self):
        b=copy.deepcopy(self.a);b[0]['total_s']=2.;b[0]['provider']['kernel_s']=.2;b[1]['joined_ms']=3.;self.assertTrue(verify.compare(self.a,b)['pass_bit_identity'])
    def reject(self,change):
        b=copy.deepcopy(self.a);change(b)
        with self.assertRaises(ValueError):verify.compare(self.a,b)
    def test_signed_zero_cannot_change(self):self.reject(lambda b:b[0]['weights'].__setitem__(1,0.))
    def test_solver_status_cannot_change(self):self.reject(lambda b:b[0]['raw'].update(status=1))
    def test_counter_cannot_change(self):self.reject(lambda b:b[1].update(native_calls=25))
    def test_source_selection_cannot_change(self):self.reject(lambda b:b[0]['provider'].update(selected=False))
    def test_horizon_is_not_elapsed_time(self):self.reject(lambda b:b[1].update(H_s=1))
    def test_types_cannot_change(self):self.reject(lambda b:b[1].update(adoptable=0))
    def test_record_must_not_disappear(self):self.reject(lambda b:b.pop())
    def test_unknown_clock_named_math_is_not_ignored(self):self.reject(lambda b:b[0].update(unknown_s=1.))
    def test_record_order_cannot_change(self):self.reject(lambda b:b.reverse())
    def test_candidate_cannot_be_its_own_reference(self):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'fake.cpj';p.write_bytes(b'candidate')
            with self.assertRaises(ValueError):verify.audit(None,None,None,p)
    def test_baseline_elapsed_only_excluded_and_window_still_compared(self):
        a=[dict(record='comparison',baseline=dict(whole_s=1.,longest_ideal_run_s=.11))];b=copy.deepcopy(a);b[0]['baseline']['whole_s']=2.
        self.assertTrue(verify.compare(a,b)['pass_bit_identity']);b[0]['baseline']['longest_ideal_run_s']=.12
        with self.assertRaises(ValueError):verify.compare(a,b)


Clocks=old.Clocks
Proof=old.Proof


class RealLate(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_equivalent_execution.json.xz').read_bytes()))
    def test_full_math_reduction_and_bit_identity_do_not_override_complete_lateness(self):
        c=self.case;r=c['report'];self.assertTrue(r['pass_math']);self.assertTrue(r['execution_equivalence']['pass_bit_identity']);self.assertTrue(r['discovery_reduction_gate']);self.assertTrue(r['improvement_gate']);self.assertFalse(r['development_pass']);self.assertGreater(c['timing']['core_inclusive_ms'],25.)
        self.assertFalse(verify.previous.physical.row.check_clocks(c['timing'],c['runner'],c['launcher'],True,True))
    def test_all_twelve_owners_and_actual_output_remain_required(self):
        c=self.case;parts=[([],x)for x in c['owner_clocks']];self.assertFalse(verify.previous.physical.clocks(parts,c['timing'],c['runner'],c['launcher'],c['summary'],True,True)[0])
        with self.assertRaises(ValueError):verify.previous.physical.clocks(parts[:-1],c['timing'],c['runner'],c['launcher'],c['summary'],True,True)
    def test_actual_nonclock_identity_counts_and_physical_result_retained(self):
        r=self.case['report'];self.assertEqual(r['counts'],dict(upper=77,native=26,lower=12,phase=10));self.assertEqual(r['original_row_completion']['signed_proofs'],617);self.assertEqual(r['execution_equivalence']['records'],726);self.assertEqual(r['execution_equivalence']['non_clock_typed_binary64_sha256'],'00a713ff52e9b0f1798b15ac160f209c669515222388aa7a577bda9036798508');self.assertEqual(r['new_cell_budget_m'],.004992744821464741)
    def test_original_full_P_failure_fixture_is_preserved_and_independently_valid(self):
        import hashlib,lzma
        path=Path(__file__).resolve().parent.parent/'contact_completed_family_offline/fixtures/late_completed_family.json.xz';self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),self.case['original_full_P_fixture_sha256']);samples=json.loads(lzma.decompress(path.read_bytes()))['selected']
        for sample in samples.values():verify.previous.family(sample['target_model'],sample['query'],sample['family'],sample['proof'])
    def test_no_complete_window_or_prediction_or_adoption_is_claimed(self):
        r=self.case['report'];self.assertEqual(r['reference_raw_sha256'],verify.REFERENCE_SHA256);self.assertEqual(r['candidate_raw_sha256'],self.case['raw_sha256'])
        for key in ('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):self.assertFalse(r[key])
        for key in ('observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(r[key])
    def test_cli_cannot_restart_stopped_fixed_combination(self):
        p=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(p.returncode,0);self.assertIn(b'STOP',p.stderr);self.assertEqual(p.stdout,b'')

if __name__=='__main__':unittest.main()
