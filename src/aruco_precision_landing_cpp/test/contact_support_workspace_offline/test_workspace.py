"""Whole synthetic/fault/clock/certificate regression through the support workspace reuse."""
import io,json,os,subprocess,sys,tempfile,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_equivalent_execution_offline'))
import verify_equivalent as verify
old=verify.previous.live.module('workspace_owned_tests',Path(__file__).resolve().parent.parent/'contact_owned_overlap_offline/test_owned.py')

class Native(old.Native):
    @staticmethod
    def run_case(case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'input.json';p.write_text(json.dumps(case));r=subprocess.run([str(Path(os.environ['SUPPORT_WORKSPACE_BUILD'])/'support_workspace_probe'),str(p)],capture_output=True,timeout=3.)
        return r,[verify.previous.previous.expand(v)for _,_,v in verify.previous.previous.cpj.records(io.BytesIO(r.stdout))]

Clocks=old.Clocks
Proof=old.Proof
Identity=old.Identity
RealLate=old.RealLate

class StoppedWorkspace(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_support_workspace.json.xz').read_bytes()))
    def test_math_bits_and_allocation_removal_do_not_override_complete_cost_failure(self):
        c=self.case;r=c['report'];self.assertTrue(r['pass_math']);self.assertTrue(r['execution_equivalence']['pass_bit_identity']);self.assertTrue(c['compiled_residual_allocation_removed']);self.assertGreater(c['timing']['core_inclusive_ms'],25.);self.assertFalse(r['development_pass']);self.assertFalse(verify.previous.physical.row.check_clocks(c['timing'],c['runner'],c['launcher'],True,True))
    def test_all_slow_owners_reference_output_and_parent_clocks_remain_required(self):
        c=self.case;parts=[([],v)for v in c['owner_clocks']];self.assertEqual(len(parts),12);self.assertGreater(c['baseline_whole_ms'],0.);self.assertFalse(verify.previous.physical.clocks(parts,c['timing'],c['runner'],c['launcher'],c['summary'],True,True)[0])
        with self.assertRaises(ValueError):verify.previous.physical.clocks(parts[:-1],c['timing'],c['runner'],c['launcher'],c['summary'],True,True)
    def test_original_discovery_and_full_P_identity_are_preserved(self):
        c=self.case;r=c['report'];self.assertEqual(r['counts'],dict(upper=77,native=26,lower=12,phase=10));self.assertEqual(r['original_row_completion']['signed_proofs'],617);self.assertTrue(c['zero_experiment_disabled']);self.assertFalse(c['actual_repeated'])
        import hashlib
        p=Path(__file__).parent.parent/'contact_completed_family_offline/fixtures/late_completed_family.json.xz';self.assertEqual(hashlib.sha256(p.read_bytes()).hexdigest(),c['original_P_fixture_sha256'])
    def test_no_source_complete_window_or_command_adoption_claimed(self):
        r=self.case['report']
        for k in ('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):self.assertFalse(r[k])
        for k in ('observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(r[k])
    def test_stopped_cli_cannot_repeat_container_or_timing_search(self):
        p=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(p.returncode,0);self.assertIn(b'STOP',p.stderr);self.assertEqual(p.stdout,b'')

if __name__=='__main__':unittest.main()
