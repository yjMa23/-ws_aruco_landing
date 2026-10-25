"""Small real-native transactions and independent proofs; never replay fixed193."""
from copy import deepcopy
from fractions import Fraction as F
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from verify_position import axis_audit,check_snapshot,cost_gates,physical,old


def fixture(harmonic=False):
    axes=[];refs=[];owners=[];n=7 if harmonic else 2
    for axis in range(6):
        models=[]
        for leaf in range(2 if axis==0 else 1):
            a=[]
            for k in range(n):
                for sign in (1.,-1.):a += [sign if j==k else 0. for j in range(n)]
            id_=axis*10+leaf;models.append(dict(id=id_,axis=axis,revision=9,observed=1009.65,samples=171,key=[0,axis,0,9+leaf],interval=[1.,1.]if harmonic else None,problem=dict(columns=n,a=a,b=[1./1024.]*(2*n)),spec=dict(first=1000.,reference=1009.65,offset=0.,amplitude=.01 if harmonic else 0.,frequency=1. if harmonic else 0.,radius=1e-6 if harmonic else 0.,product_factor=1.,harmonic=harmonic,scale=[1.]*n)));owners.append(dict(axis=axis,owner=leaf,count=2 if axis==0 else 1,model_ids=[id_],original_leaf_ids=[9+leaf]))
        axes.append(dict(axis=axis,observed=1009.65,models=models));refs.append(dict(complete=True,current_time=1009.65,current_lower=[-.001]*3,current_upper=[.001]*3,physical_jerk_cap=.01 if harmonic else 0.,curve=dict(kind='current_state_taylor',reference=1009.65,mean_pva=[0.,0.,0.])))
    return dict(synthetic=True,source=dict(origin=1009.65,axes=axes,reference_axes=refs),mapping=dict(owners=owners))


class Position(unittest.TestCase):
    def execute(self,value):
        binary=Path(os.environ['GLOBAL_POSITION_BUILD'])/'global_position_probe'
        with tempfile.TemporaryDirectory()as folder:
            path=Path(folder);(path/'owners').mkdir();data=deepcopy(value);data['journal_directory']=str(path/'owners');(path/'input.json').write_text(json.dumps(data,allow_nan=False));p=subprocess.run([str(binary),'--synthetic',str(path/'input.json')],capture_output=True,timeout=3);(path/'raw.cpj').write_bytes(p.stdout);main,error=old.load(path/'raw.cpj');axes=[old.load(path/'owners'/f'axis{i}.cpj')[0]for i in range(6)];owners=[old.load(path/'owners'/f'owner{i}.cpj')[0]for i in range(len(value['mapping']['owners']))]
        self.assertEqual(p.returncode,0,p.stderr.decode());self.assertIsNone(error);return main,axes,owners,json.loads(p.stderr)

    def test_full_two_and_seven_dimensional_transactions_have_all_current_original_certificates(self):
        for harmonic in (False,True):
            data=fixture(harmonic);records,axes,owners,timing=self.execute(data);reports=[axis_audit(data['source'],data['mapping'],i,part)for i,part in enumerate(axes)];self.assertTrue(all(r['complete']for r in reports));self.assertEqual(sum(r['verified_groups']for r in reports),24);self.assertEqual(sum(r['coefficients']for r in reports),28 if harmonic else 0);comparison=next(r for r in records if r['record']=='comparison');leaves=[l for r in reports for l in r['leaves']];length,_=check_snapshot(data['source'],leaves,comparison['new_snapshot']);self.assertGreaterEqual(length,F('.16'));self.assertFalse(records[-1]['source_gate_pass']);self.assertIsNone(records[-1]['command_adoption_ms'])

    def test_missing_original_member_wrong_route_version_and_q_cannot_be_accepted(self):
        data=fixture();_,axes,_,_=self.execute(data)
        for kind in ('missing','route','version','q'):
            part=deepcopy(axes[0])
            if kind=='missing':next(r for r in part if r['record']=='group')['proofs'].pop()
            if kind=='route':next(r for r in part if r['record']=='upper')['owner_index']=99
            if kind=='version':next(r for r in part if r['record']=='directions')['queries'][0]['revision']+=1
            if kind=='q':next(r for r in part if r['record']=='directions')['queries'][0]['q'][0]+=1.
            with self.assertRaises(ValueError,msg=kind):axis_audit(data['source'],data['mapping'],0,part)

    def test_coefficients_are_full_current_unscaled_nonnegative_proposals_without_native_or_health(self):
        data=fixture(True);_,axes,_,_=self.execute(data)
        for kind in ('missing','q','tight','native','weight'):
            part=deepcopy(axes[0]);index=next(i for i,r in enumerate(part)if r['record']=='coefficient_proposal');r=part[index]
            if kind=='missing':part.pop(index)
            if kind=='q':r['q'][r['coordinate']]*=2.
            if kind=='tight':r['tight']=True
            if kind=='native':r['native_calls']=1
            if kind=='weight':r['proofs'][0]['weights'][0]=-1.
            with self.assertRaises(ValueError,msg=kind):axis_audit(data['source'],data['mapping'],0,part)

    def test_partial_prefix_and_mathematical_non_tightness_remain_failure_not_physical_impossibility(self):
        data=fixture();_,axes,_,_=self.execute(data);original=axes[0];index=next(i for i,r in enumerate(original)if r['record']=='group');prefix=deepcopy(original[:index+1]);r=axis_audit(data['source'],data['mapping'],0,prefix);self.assertFalse(r['complete']);self.assertEqual(r['verified_groups'],1)
        prefix[-1]['upper']+=1e-5
        for proof in prefix[-1]['proofs']:proof['upper']+=1e-5
        prefix[-1]['tight']=False;r=axis_audit(data['source'],data['mapping'],0,prefix);self.assertFalse(r['complete']);self.assertTrue(r['failed_groups'][0]['all_certificates_valid']);self.assertFalse(r['failed_groups'][0]['tight'])

    def test_full_owner_clocks_include_prepare_wait_and_complete_axis_output(self):
        data=fixture();records,axes,owners,timing=self.execute(data);reports=[axis_audit(data['source'],data['mapping'],i,p)for i,p in enumerate(axes)];summary=records[-1];clocks=[r for r in records if r['record']=='owner_clock'];axis_clocks=[r for r in records if r['record']=='axis_clock'];begins=[next(r['begin_ns']for r in part if r['record']=='owner_begin')for part in owners];runner=dict(exit=0,failure=None,subprocess_executed=True,subprocess_through_fsync_ns=timing['internal_ns']+1000);launcher=dict(exit=0,launcher_total_ns=timing['internal_ns']+2000);gates,durations=cost_gates(timing,runner,launcher,summary,clocks,axis_clocks,data['mapping'],reports,begins);self.assertEqual(len(durations),7);self.assertEqual(set(gates),{'core','parent','owner','native'})
        for kind in ('missing','wait','begin','ready','native','nonfinite'):
            bad=deepcopy(clocks)
            if kind=='missing':bad.pop()
            if kind=='wait':bad[0]['finish_ns']=bad[0]['ready_ns']
            if kind=='begin':bad[0]['begin_ns']=-1
            if kind=='ready':bad[0]['ready_ns']=summary['joined_ns']+1
            if kind=='native':bad[0]['native_calls']+=1
            if kind=='nonfinite':bad[0]['finish_ns']=float('nan')
            with self.assertRaises(ValueError,msg=kind):cost_gates(timing,runner,launcher,summary,bad,axis_clocks,data['mapping'],reports,begins)

    def test_stale_ordinal_nonfinite_and_invalid_physical_bounds_are_rejected(self):
        data=fixture();records,axes,_,_=self.execute(data)
        for kind in ('clock','order','nonfinite','physical'):
            part=deepcopy(axes[0])
            if kind=='clock':next(r for r in part if r['record']=='directions')['tau']=.05
            if kind=='order':next(r for r in part if r['record']=='directions')['ordinal']=1
            if kind=='nonfinite':next(r for r in part if r['record']=='group')['upper']=float('nan')
            if kind=='physical':next(r for r in part if r['record']=='axis_end')['leaves'][0]['curvature']=-1.
            with self.assertRaises(ValueError,msg=kind):axis_audit(data['source'],data['mapping'],0,part)

    def test_old_error_boxes_cannot_replace_fresh_physical_cells_or_create_adoption(self):
        data=fixture();records,axes,_,_=self.execute(data);reports=[axis_audit(data['source'],data['mapping'],i,p)for i,p in enumerate(axes)];leaves=[l for r in reports for l in r['leaves']];snapshot=next(r for r in records if r['record']=='comparison')['new_snapshot']
        for kind in ('missing','error','geometry','ball','accept'):
            bad=deepcopy(snapshot)
            if kind=='missing':bad['cells'].pop()
            if kind=='error':bad['cells'][40]['axis_error'][0][0]=[-999.,999.]
            if kind=='geometry':bad['cells'][0]['ideal_gap_budget_m']=0.
            if kind=='ball':bad['cells'][0]['balls'][0]=0.
            if kind=='accept':bad['cells'][0]['ideal_cell_sufficient']=False
            with self.assertRaises(ValueError,msg=kind):check_snapshot(data['source'],leaves,bad)

    def test_fixed_binary_missing_arguments_produces_nonqualifying_failure_record(self):
        p=subprocess.run([str(Path(os.environ['GLOBAL_POSITION_BUILD'])/'global_position_probe')],capture_output=True,timeout=3);self.assertEqual(p.returncode,1)
        with tempfile.TemporaryDirectory()as folder:
            path=Path(folder)/'raw';path.write_bytes(p.stdout);records,error=old.load(path)
        self.assertIsNone(error);self.assertEqual(records[-1]['record'],'failure');self.assertFalse(records[-1]['source_gate_pass'])
