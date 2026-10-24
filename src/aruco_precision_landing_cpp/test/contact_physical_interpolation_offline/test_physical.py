"""Original-domain arithmetic, multi-owner framing and full synthetic transactions, no real trial."""
import copy
from fractions import Fraction as F
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
import physical_data as data
verify=data.module('physical_independent_tests',Path(__file__).parent/'verify_physical.py')


def synthetic():
    axes=[];refs=[];idx=0
    for j,count in enumerate((1,1,94,1,89,89)):
        mu=5. if j==2 else 0.;e=.02 if j==2 else 1e-6;v=.1 if j==2 else 1e-6
        refs.append(dict(complete=True,current_time=1009.65,current_lower=[mu-e,-v,-v],current_upper=[mu+e,v,v],physical_jerk_cap=0.,curve=dict(kind='current_state_taylor',reference=1009.65,mean_pva=[mu,0.,0.])))
        spec=dict(first=1000.,reference=1009.65,offset=mu,amplitude=0.,frequency=0.,radius=0.,product_factor=0.,harmonic=False,scale=[.0001,.0001]);models=[]
        for k in range(count):
            models.append(dict(id=idx,axis=j,revision=0,samples=171,observed=1009.65,interval=None,spec=spec,problem=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.],b=[1.]*4)));idx+=1
        axes.append(dict(axis=j,models=models,observed=1009.65,jerk=0.))
    return dict(origin=1009.65,a=.155,b=.16,axes=axes,reference_axes=refs)


def framing():
    records=[dict(record='setup')]
    for owner in range(12):
        a,s=owner//2,owner%2*2-1
        records.extend([dict(record='owner_begin',axis=a,sign=s,begin_ms=0.),dict(record='owner_end',axis=a,sign=s),dict(record='owner_clock',axis=a,sign=s,begin_ms=0.,finish_ms=8.,complete=True)])
    return records+[dict(record='summary')]


def clocks():
    flags=dict(source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    return dict(record='timing',dom_ms=2.,core_inclusive_ms=10.,internal_inclusive_ms=12.),dict(exit=0,failure=None,subprocess_through_fsync_ms=14.,**flags),dict(exit=0,launcher_total_ms=20.,**flags)


class Reader(unittest.TestCase):
    def test_all12_owner_boundaries(self):self.assertEqual(len(verify.streams(framing())),12)
    def test_missing_owner_rejected(self):
        r=framing();del r[4:7]
        with self.assertRaises(ValueError):verify.streams(r)
    def test_cross_axis_output_rejected(self):
        r=framing();r[5]['axis']=2
        with self.assertRaises(ValueError):verify.streams(r)
    def test_owner_order_rejected(self):
        r=framing();r[1:4],r[4:7]=r[4:7],r[1:4]
        with self.assertRaises(ValueError):verify.streams(r)
    def test_failed_owner_cannot_be_relabelled_complete(self):
        r=framing();r[2]['record']='owner_failure'
        with self.assertRaises(ValueError):verify.streams(r)
    def test_single_cpu_clock_scope_covers_all_owners(self):
        t,r,l=clocks();cost,durations=verify.clocks(verify.streams(framing()),t,r,l,dict(joined_ms=9.),True,True);self.assertTrue(cost);self.assertEqual(durations,[8.]*12)
    def test_slow_owner_cannot_be_excluded(self):
        records=framing();records[3]['finish_ms']=11.;t,r,l=clocks()
        with self.assertRaises(ValueError):verify.clocks(verify.streams(records),t,r,l,dict(joined_ms=9.),True,True)
    def test_late_full_core_fails_even_with_fast_owners(self):
        t,r,l=clocks();t.update(core_inclusive_ms=26.,internal_inclusive_ms=28.);r['subprocess_through_fsync_ms']=30.;l['launcher_total_ms']=40.
        self.assertFalse(verify.clocks(verify.streams(framing()),t,r,l,dict(joined_ms=9.),True,True)[0])
    def test_nonfinite_and_backwards_clocks_rejected(self):
        t,r,l=clocks();t['core_inclusive_ms']=float('nan')
        with self.assertRaises(ValueError):verify.clocks(verify.streams(framing()),t,r,l,dict(joined_ms=9.),True,True)
        records=framing();records[3]['finish_ms']=-1.;t,r,l=clocks()
        with self.assertRaises(ValueError):verify.clocks(verify.streams(records),t,r,l,dict(joined_ms=9.),True,True)
    def test_truncated_binary_frame_rejected(self):
        with self.assertRaises(ValueError):list(data.cpj.records(io.BytesIO(b'CPJCB001\x00\x0a\x00\x00\x00xx')))
    def test_old_reader_two_same_sign_groups_use_full_certificates(self):
        old=data.module('physical_old_fixture',data.HERE/'contact_continuous_row_chord_offline/test_row_chord.py');models,groups,records=old.endpoints();selected=[]
        for local,original in enumerate((0,2)):
            part=copy.deepcopy(records[4*original:4*original+4])
            for r in part:
                if 'group'in r:r['group']=local
                if r['record']=='group':r['id']=local;r['lower_group']=local
            selected.extend(part)
        result=verify.row.endpoint_audit(models,[groups[0],groups[2]],selected,signs=(-1,-1));self.assertEqual(result['obligations'],2)
        with self.assertRaises(ValueError):verify.row.endpoint_audit(models,[groups[0],groups[2]],selected,signs=(1,1))


class Native(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.binary=Path(os.environ['PHYSICAL_BUILD'])/'physical_interpolation_probe'
    def run_case(self,case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'synthetic.json';p.write_text(json.dumps(case));start=time.perf_counter();r=subprocess.run([str(self.binary),str(p)],capture_output=True,timeout=3.);records=[v for _,_,v in data.cpj.records(io.BytesIO(r.stdout))]
            return r,records,time.perf_counter()-start
    def test_full_synthetic275_all24_groups_and550_interpolations(self):
        case=synthetic();result,records,elapsed=self.run_case(case);self.assertEqual(result.returncode,0,result.stderr);parts=verify.streams(records);counts=[]
        for owner,(part,clock)in enumerate(parts):
            proof=verify.owner_audit(case,owner//2,owner%2*2-1,part);counts.append(proof['counts']);self.assertTrue(clock['complete'])
        s=records[-1];self.assertEqual(s['groups'],24);self.assertEqual(s['obligations'],1100);self.assertEqual(s['interpolation_obligations'],550);self.assertTrue(s['math_gate']);self.assertTrue(s['improvement_gate']);self.assertFalse(s['adoptable'])
        comp=records[-2];self.assertLess(comp['new_cell']['ideal_gap_budget_m'],.005);self.assertEqual(len(comp['baseline']['cells']),200);self.assertGreaterEqual(json.loads(result.stderr)['core_inclusive_ms'],max(clock['finish_ms']for part,clock in parts))
    def test_failed_axis_keeps_other_owners_and_full_failure_prefix(self):
        case=synthetic();case['axes'][4]['models'][0]['problem']['a']=[1.];result,records,elapsed=self.run_case(case);self.assertEqual(result.returncode,1);parts=verify.streams(records);self.assertEqual(len(parts),12)
        for owner,(part,clock)in enumerate(parts):
            if clock['complete']:verify.owner_audit(case,owner//2,owner%2*2-1,part)
        self.assertEqual(sum(clock['complete']for part,clock in parts),10);self.assertGreater(records[-1]['groups'],0);self.assertFalse(records[-1]['all_owners_complete']);self.assertFalse(records[-1]['adoptable']);self.assertFalse(any(r['record']=='comparison'for r in records))
    def test_stale_observation_is_rejected_before_worker_start(self):
        case=synthetic();case['axes'][0]['observed']=1009.60;result,records,elapsed=self.run_case(case);self.assertEqual(result.returncode,1);self.assertEqual(records[-1]['record'],'failure');self.assertFalse(any(r['record']=='owner_begin'for r in records))
    def test_bad_argument_retains_refusal(self):
        r=subprocess.run([str(self.binary)],capture_output=True,timeout=3.);self.assertEqual(r.returncode,1);records=[v for _,_,v in data.cpj.records(io.BytesIO(r.stdout))];self.assertEqual(records[-1]['record'],'failure');self.assertFalse(records[-1]['adoptable'])


class RealLateCandidate(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_physical_interpolation.json.xz').read_bytes()))
        records=[dict(record='setup')]
        for clock in self.case['owner_clocks']:
            base={k:clock[k]for k in ('axis','sign')};records.extend([dict(record='owner_begin',begin_ms=clock['begin_ms'],**base),dict(record='owner_end',**base),clock])
        records.append(dict(record='summary'));self.parts=verify.streams(records)
    def check(self):
        c=self.case;return verify.clocks(self.parts,c['timing'],c['runner'],c['launcher'],c['summary'],True,True)
    def test_original_geometry_and_tightness_pass_do_not_hide_lateness(self):
        c=self.case;self.assertTrue(c['comparison']['math_gate']);self.assertTrue(c['comparison']['improvement_gate']);self.assertLess(c['comparison']['new_cell']['ideal_gap_budget_m'],.005);self.assertEqual(c['summary']['obligations'],1100);self.assertEqual(c['summary']['interpolation_obligations'],550);self.assertFalse(self.check()[0])
    def test_all_late_owners_and_full_core_retained(self):
        self.assertEqual(len(self.parts),12);self.assertGreater(self.case['summary']['joined_ms'],50.);self.assertGreater(self.case['timing']['core_inclusive_ms'],25.);self.assertFalse(self.case['summary']['adoptable'])
    def test_missing_slow_owner_rejected(self):
        self.parts=self.parts[:-2]
        with self.assertRaises(ValueError):self.check()
    def test_raw_identity_and_unexecuted_adoption(self):
        self.assertEqual(self.case['raw_sha256'],'7226a74c98098c35e48d4f7095da9fb426608f193e66cf61bebc4f9109568cce');self.assertEqual(self.case['runner']['exit'],0);self.assertFalse(self.case['launcher']['source_gate_pass']);self.assertFalse(self.case['summary']['full_offline_goal_pass'])
    def test_cli_stopped_without_launching_another_trial(self):
        r=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')


if __name__=='__main__':unittest.main()
