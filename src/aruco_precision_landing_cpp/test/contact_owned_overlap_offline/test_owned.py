"""Owned probe equivalence, all failure prefixes and original causal/whole-clock gates."""
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_equivalent_execution_offline'))
import verify_equivalent as verify
old=verify.previous.live.module('owned_previous_tests',Path(__file__).resolve().parent.parent/'contact_equivalent_execution_offline/test_equivalent.py')
synthetic=verify.previous.live.module('owned_synthetic',Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline/test_physical.py')


class Native(old.Native):
    @staticmethod
    def run_case(case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'input.json';p.write_text(json.dumps(case));r=subprocess.run([str(Path(os.environ['OWNED_OVERLAP_BUILD'])/'owned_overlap_probe'),str(p)],capture_output=True,timeout=3.)
        return r,[verify.previous.previous.expand(v)for _,_,v in verify.previous.previous.cpj.records(io.BytesIO(r.stdout))]
    def test_owned_and_default_copy_have_identical_full_nonclock_results(self):
        data=synthetic.synthetic();a,old_values=old.Native.run_case(data);b,new_values=self.run_case(data);self.assertEqual(a.returncode,0,a.stderr);self.assertEqual(b.returncode,0,b.stderr);self.assertTrue(verify.compare(old_values,new_values)['pass_bit_identity'])
    def test_bad_reference_waits_for_and_keeps_all_twelve_owner_prefixes(self):
        data=synthetic.synthetic();data['reference_axes'][0]['current_lower'][0]=1.;data['reference_axes'][0]['current_upper'][0]=-1.;a,old_values=old.Native.run_case(data);b,values=self.run_case(data);self.assertEqual(a.returncode,1);self.assertEqual(b.returncode,1);self.assertEqual(sum(v['record']=='owner_clock'for v in values),12);self.assertEqual(sum(v['record']=='owner_end'for v in values),12);self.assertEqual(values[-1]['record'],'failure');verify.compare(old_values,values)
    def test_owner_failure_keeps_other_ten_when_unused_reference_also_fails(self):
        data=synthetic.synthetic();data['axes'][4]['models'][0]['problem']['a']=[1.];data['reference_axes'][0]['current_lower'][0]=1.;data['reference_axes'][0]['current_upper'][0]=-1.;a,old_values=old.Native.run_case(data);b,values=self.run_case(data);self.assertEqual(a.returncode,1);self.assertEqual(b.returncode,1);self.assertEqual(sum(v['record']=='owner_end'for v in values),10);self.assertEqual(values[-1]['record'],'summary');self.assertFalse(values[-1]['all_owners_complete']);verify.compare(old_values,values)
    def test_all_owner_and_main_reference_work_stays_in_complete_core(self):
        p,values=self.run_case(synthetic.synthetic());self.assertEqual(p.returncode,0,p.stderr);t=json.loads(p.stderr);summary=values[-1];clocks=[v for v in values if v['record']=='owner_clock'];self.assertEqual(len(clocks),12)
        self.assertTrue(all(0<=c['begin_ms']<=c['finish_ms']<=summary['joined_ms']<=t['core_inclusive_ms']for c in clocks));self.assertGreaterEqual(t['internal_inclusive_ms'],t['dom_ms']+t['core_inclusive_ms']-1e-8);self.assertEqual(sum(v['record']=='comparison'for v in values),1);self.assertFalse(summary['source_gate_pass']);self.assertFalse(summary['adoptable'])


Clocks=old.Clocks
Proof=old.Proof
Identity=old.Identity


class RealLate(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_owned_overlap.json.xz').read_bytes()))
    def test_complete_owned_overlap_bit_identity_and_math_do_not_override_lateness(self):
        c=self.case;r=c['report'];self.assertTrue(r['pass_math']);self.assertTrue(r['execution_equivalence']['pass_bit_identity']);self.assertTrue(r['discovery_reduction_gate']);self.assertTrue(r['improvement_gate']);self.assertGreater(c['timing']['core_inclusive_ms'],25.);self.assertFalse(r['development_pass']);self.assertFalse(verify.previous.physical.row.check_clocks(c['timing'],c['runner'],c['launcher'],True,True))
    def test_all_twelve_owners_and_overlapped_baseline_remain_paid(self):
        c=self.case;parts=[([],v)for v in c['owner_clocks']];self.assertFalse(verify.previous.physical.clocks(parts,c['timing'],c['runner'],c['launcher'],c['summary'],True,True)[0]);self.assertGreater(c['baseline_whole_ms'],0.)
        with self.assertRaises(ValueError):verify.previous.physical.clocks(parts[:-1],c['timing'],c['runner'],c['launcher'],c['summary'],True,True)
    def test_original_full_P_fixture_and_actual_counts_are_preserved(self):
        import hashlib
        p=Path(__file__).resolve().parent.parent/'contact_completed_family_offline/fixtures/late_completed_family.json.xz';self.assertEqual(hashlib.sha256(p.read_bytes()).hexdigest(),self.case['original_full_P_fixture_sha256']);r=self.case['report'];self.assertEqual(r['counts'],dict(upper=77,native=26,lower=12,phase=10));self.assertEqual(r['original_row_completion']['signed_proofs'],617);self.assertEqual(r['execution_equivalence']['records'],726)
    def test_no_new_complete_window_source_or_command_adoption_is_claimed(self):
        r=self.case['report']
        for key in ('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):self.assertFalse(r[key])
        for key in ('observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(r[key])
    def test_cli_cannot_repeat_stopped_fixed_arrangement(self):
        p=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(p.returncode,0);self.assertIn(b'STOP',p.stderr);self.assertEqual(p.stdout,b'')

if __name__=='__main__':unittest.main()
