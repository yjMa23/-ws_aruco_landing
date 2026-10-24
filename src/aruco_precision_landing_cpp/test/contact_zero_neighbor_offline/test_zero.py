"""Whole synthetic/fault/clock/certificate regression through the changed zero primitive."""
import io,json,os,subprocess,sys,tempfile,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_equivalent_execution_offline'))
import verify_equivalent as verify
old=verify.previous.live.module('zero_owned_tests',Path(__file__).resolve().parent.parent/'contact_owned_overlap_offline/test_owned.py')

class Native(old.Native):
    @staticmethod
    def run_case(case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'input.json';p.write_text(json.dumps(case));r=subprocess.run([str(Path(os.environ['ZERO_NEIGHBOR_BUILD'])/'zero_neighbor_probe'),str(p)],capture_output=True,timeout=3.)
        return r,[verify.previous.previous.expand(v)for _,_,v in verify.previous.previous.cpj.records(io.BytesIO(r.stdout))]

Clocks=old.Clocks
Proof=old.Proof
Identity=old.Identity
RealLate=old.RealLate

class StoppedZero(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_zero_neighbor.json.xz').read_bytes()))
    def test_full_zero_experiment_math_and_bits_do_not_override_lateness(self):
        c=self.case;r=c['report'];self.assertTrue(r['pass_math']);self.assertTrue(r['execution_equivalence']['pass_bit_identity']);self.assertTrue(r['discovery_reduction_gate']);self.assertGreater(c['timing']['core_inclusive_ms'],25.);self.assertFalse(r['development_pass']);self.assertFalse(verify.previous.physical.row.check_clocks(c['timing'],c['runner'],c['launcher'],True,True))
    def test_all_slow_owner_clocks_and_output_are_required(self):
        c=self.case;p=[([],x)for x in c['owner_clocks']];self.assertFalse(verify.previous.physical.clocks(p,c['timing'],c['runner'],c['launcher'],c['summary'],True,True)[0])
        with self.assertRaises(ValueError):verify.previous.physical.clocks(p[:-1],c['timing'],c['runner'],c['launcher'],c['summary'],True,True)
    def test_failed_experiment_is_not_default_promotion(self):
        self.assertTrue(self.case['experiment_not_promoted_to_default']);self.assertTrue(self.case['default_assembly_identity']['default_neighbor_assembly_identical_to_previous_qualified_primitive']);r=self.case['report'];self.assertEqual(r['counts'],dict(upper=77,native=26,lower=12,phase=10));self.assertEqual(r['original_row_completion']['signed_proofs'],617)
    def test_no_source_complete_window_or_command_adoption_claimed(self):
        r=self.case['report']
        for key in ('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):self.assertFalse(r[key])
        for key in ('observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(r[key])
    def test_stopped_cli_cannot_repeat_mask_or_timing_search(self):
        r=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')

if __name__=='__main__':unittest.main()
