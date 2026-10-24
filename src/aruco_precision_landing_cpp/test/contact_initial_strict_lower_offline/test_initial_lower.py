"""Complete synthetic causal owners, first strict transaction role and adversarial provenance."""
import copy
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import verify_initial_lower as verify
old=verify.live.module('initial_lower_synthetic',Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline/test_physical.py')


class Native(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case=old.synthetic();cls.result,cls.wire=cls.run_case(cls.case);cls.records=list(map(verify.previous.expand,cls.wire))
    @staticmethod
    def run_case(case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'synthetic.json';p.write_text(json.dumps(case));r=subprocess.run([str(Path(os.environ['INITIAL_LOWER_BUILD'])/'initial_strict_lower_probe'),str(p)],capture_output=True,timeout=3.)
        return r,[v for _,_,v in verify.cpj.records(io.BytesIO(r.stdout))]
    def reject(self,change):
        r=copy.deepcopy(self.records);change(r)
        with self.assertRaises((ValueError,KeyError,TypeError)):verify.initial_lowers(self.case,r)
    def first_lower(self,records):return next(r for r in records if r['record']=='lower')
    def test_all275_24groups550curves_and12_first_strict_callbacks(self):
        self.assertEqual(self.result.returncode,0,self.result.stderr);self.assertTrue(self.records[0]['initial_strict_lower']);parts=verify.live.physical.streams(self.records)
        for owner,(part,clock)in enumerate(parts):verify.live.physical.owner_audit(self.case,owner//2,owner%2*2-1,part,upper_check=verify.live.upper);self.assertTrue(clock['complete'])
        result=verify.initial_lowers(self.case,self.records);self.assertEqual(len(result),12);self.assertTrue(all(r['verified']for r in result));self.assertEqual(self.records[-1]['obligations'],1100);self.assertEqual(self.records[-1]['interpolation_obligations'],550);self.assertFalse(self.records[-1]['adoptable'])
    def test_second_upper_cannot_precede_first_lower(self):
        def change(records):
            i=next(i for i,r in enumerate(records)if r['record']=='lower');records.insert(i,copy.deepcopy(records[i-1]))
        self.reject(change)
    def test_missing_first_lower_rejected(self):
        self.reject(lambda r:r.remove(self.first_lower(r)))
    def test_first_lower_wrong_leaf(self):self.reject(lambda r:self.first_lower(r).update(leaf=999))
    def test_wrong_q(self):self.reject(lambda r:self.first_lower(r)['q'].__setitem__(0,.9))
    def test_wrong_version(self):self.reject(lambda r:self.first_lower(r).update(revision=99))
    def test_numeric_flag_cannot_make_infeasible_point_strict(self):self.reject(lambda r:self.first_lower(r)['witness']['point'].__setitem__(0,100.))
    def test_failed_strict_gate_cannot_be_relabelled(self):self.reject(lambda r:self.first_lower(r)['witness'].update(valid=False))
    def test_hidden_phase(self):self.reject(lambda r:self.first_lower(r).update(phase_called=True,phase=None))
    def test_failed_axis_retains_complete_other_owners(self):
        case=copy.deepcopy(self.case);case['axes'][4]['models'][0]['problem']['a']=[1.];r,wire=self.run_case(case);self.assertEqual(r.returncode,1);records=list(map(verify.previous.expand,wire));parts=verify.live.physical.streams(records);self.assertEqual(sum(c['complete']for p,c in parts),10)
        for owner,(part,clock)in enumerate(parts):
            if clock['complete']:verify.live.physical.owner_audit(case,owner//2,owner%2*2-1,part,upper_check=verify.live.upper)
        result=verify.initial_lowers(case,records);self.assertEqual(sum(x['verified']for x in result),10);self.assertFalse(records[-1]['adoptable'])
    def test_stale_before_owners(self):
        case=copy.deepcopy(self.case);case['axes'][0]['observed']=1009.6;r,records=self.run_case(case);self.assertEqual(r.returncode,1);self.assertFalse(any(p['record']=='owner_begin'for p in records))
    def test_nonfinite_before_owners(self):
        case=copy.deepcopy(self.case);case['axes'][0]['observed']=float('nan');r,records=self.run_case(case);self.assertEqual(r.returncode,1);self.assertEqual(records[-1]['record'],'failure')


class RealLate(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_initial_strict_lower.json.xz').read_bytes()))
    def test_first_actually_paid_upper_and_strict_point(self):
        p=self.case['first_actual_strict'];u=verify.previous.expand(p['upper']);verify.live.upper(p['model'],dict(q=u['q'],constant_exact='0'),u);point=verify.live.demand.lower(p['model'],dict(q=p['lower']['q']),p['lower']);self.assertEqual(len(point),p['model']['problem']['columns']);self.assertEqual(u['leaf'],p['lower']['leaf'])
    def test_behavior_and_geometry_do_not_override_cost_failure(self):
        c=self.case;self.assertTrue(all(r['verified']for r in c['initial_strict_lowers']));self.assertTrue(c['summary']['math_gate']);self.assertTrue(c['summary']['improvement_gate']);self.assertFalse(verify.live.physical.row.check_clocks(c['timing'],c['runner'],c['launcher'],True,True));self.assertEqual(c['summary']['upper_calls'],173);self.assertEqual(c['summary']['lower_calls'],16);self.assertEqual(c['summary']['phases'],14)
    def test_all_slow_owners_required(self):
        c=self.case;parts=[([],clock)for clock in c['owner_clocks']];self.assertFalse(verify.live.physical.clocks(parts,c['timing'],c['runner'],c['launcher'],c['summary'],True,True)[0])
        with self.assertRaises(ValueError):verify.live.physical.clocks(parts[:-1],c['timing'],c['runner'],c['launcher'],c['summary'],True,True)
    def test_forged_point_cannot_reuse_numeric_gate(self):
        p=self.case['first_actual_strict'];p['lower']['witness']['point'][0]=100.
        with self.assertRaises(ValueError):verify.live.demand.lower(p['model'],dict(q=p['lower']['q']),p['lower'])
    def test_raw_identity_and_no_source_adoption(self):
        c=self.case;self.assertEqual(c['raw_sha256'],'ed3ac26dd194463d89b43428e93682a16850bcae81e680bcbf8f3f2ac9f42cd3');self.assertFalse(c['summary']['source_gate_pass']);self.assertFalse(c['summary']['adoptable']);self.assertFalse(c['summary']['full_offline_goal_pass']);self.assertEqual(c['summary']['obligations'],1100);self.assertEqual(c['summary']['interpolation_obligations'],550)
    def test_stopped_cli_cannot_restart_fixed_trial(self):
        r=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')


if __name__=='__main__':unittest.main()
