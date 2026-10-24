"""Independent original-row nonnegative certificates and complete causal finite trial."""
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import verify_dual as verify
old=verify.module('dual_synthetic_input',Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline/test_physical.py')


def example():
    model=dict(id=0,revision=0,problem=dict(columns=2,a=[],b=[]));q=dict(q=[-1.,0.],constant_exact='0');r=dict(id=0,revision=0,q=[-1.,0.],valid=True,unitbox=True,reason='NUMERIC_STATIONARY',rows=[1],weights=[1.],basis_rows=[1,2],residual=[[0.,0.],[0.,0.]],upper=1.,initial_upper=1.,steps=1,total_s=.001);return model,q,r


class Certificate(unittest.TestCase):
    def test_exact_original_unitbox_certificate(self):
        m,q,r=example();self.assertEqual(verify.proposal(m,q,r),1)
    def reject(self,change):
        m,q,r=example();change(m,q,r)
        with self.assertRaises((ValueError,KeyError)):verify.proposal(m,q,r)
    def test_negative_weight_cannot_be_clipped_or_accepted(self):self.reject(lambda m,q,r:r['weights'].__setitem__(0,-1e-20))
    def test_wrong_version(self):self.reject(lambda m,q,r:r.update(revision=1))
    def test_wrong_direction(self):self.reject(lambda m,q,r:r['q'].__setitem__(0,1.))
    def test_forged_residual(self):self.reject(lambda m,q,r:r['residual'].__setitem__(0,[1e-20,2e-20]))
    def test_singular_original_basis(self):self.reject(lambda m,q,r:r.update(basis_rows=[0,1]))
    def test_false_initial_bound(self):self.reject(lambda m,q,r:r.update(initial_upper=.5))
    def test_nonfinite_coefficient(self):self.reject(lambda m,q,r:r['weights'].__setitem__(0,float('nan')))
    def test_false_optimization_claim(self):self.reject(lambda m,q,r:r.update(reason='EXACT_LP_OPTIMAL'))
    def test_zero_or_unbounded_steps_rejected(self):self.reject(lambda m,q,r:r.update(steps=0))


class Native(unittest.TestCase):
    @staticmethod
    def run_case(case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'synthetic.json';p.write_text(json.dumps(case));r=subprocess.run([str(Path(os.environ['DUAL_PIVOT_BUILD'])/'directional_dual_probe'),str(p)],capture_output=True,timeout=3.)
        return r,[v for _,_,v in verify.cpj.records(io.BytesIO(r.stdout))]
    def test_all275_preparations1100_proposals550_physical_bounds(self):
        case=old.synthetic();r,records=self.run_case(case);self.assertEqual(r.returncode,0,r.stderr);parts=verify.physical.streams(records);outputs=[]
        for owner,(part,clock)in enumerate(parts):outputs.append(verify.owner(case,owner//2,owner%2*2-1,part));self.assertTrue(clock['complete'])
        cell=records[-2]['new_cell'];g=verify.cohort.continuous.geometry;error=[[tuple(map(verify.F,pair))for pair in axis]for axis in cell['axis_error']];required=g.gap([r['curve']for r in case['reference_axes']],case['origin'],(verify.F(case['a']),verify.F(case['b'])),error);self.assertGreaterEqual(verify.F(cell['ideal_gap_budget_m']),required);self.assertTrue(records[-2]['geometry_gate']);self.assertEqual(len(records[-2]['baseline']['cells']),200);self.assertEqual(records[-1]['proposals'],1100);self.assertEqual(records[-1]['interpolation_obligations'],550);self.assertEqual(records[-1]['native_calls'],0);self.assertFalse(records[-1]['adoptable'])
    def test_bad_axis_keeps_other10_complete_owners(self):
        case=old.synthetic();case['axes'][4]['models'][0]['problem']['a']=[1.];r,records=self.run_case(case);self.assertEqual(r.returncode,1);parts=verify.physical.streams(records);self.assertEqual(sum(c['complete']for p,c in parts),10)
        for owner,(part,clock)in enumerate(parts):
            if clock['complete']:verify.owner(case,owner//2,owner%2*2-1,part)
        self.assertFalse(records[-1]['all_owners_complete'])
    def test_stale_rejected_before_owners(self):
        case=old.synthetic();case['axes'][0]['observed']=1009.6;r,records=self.run_case(case);self.assertEqual(r.returncode,1);self.assertFalse(any(r['record']=='owner_begin'for r in records))
    def test_nonfinite_rejected(self):
        case=old.synthetic();case['axes'][0]['observed']=float('nan');r,records=self.run_case(case);self.assertEqual(r.returncode,1);self.assertEqual(records[-1]['record'],'failure')


class Clocks(unittest.TestCase):
    def clocks(self):
        t,r,l=old.clocks();parts=verify.physical.streams(old.framing());return parts,t,r,l,dict(joined_ms=9.)
    def test_complete_scope(self):self.assertTrue(verify.clocks(*self.clocks(),True))
    def test_core_late_even_if_kernel_small(self):
        p,t,r,l,s=self.clocks();t.update(core_inclusive_ms=26.,internal_inclusive_ms=28.);r['subprocess_through_fsync_ms']=30.;l['launcher_total_ms']=40.;self.assertFalse(verify.clocks(p,t,r,l,s,True))
    def test_missing_owner_rejected(self):
        p,t,r,l,s=self.clocks()
        with self.assertRaises(ValueError):verify.clocks(p[:-1],t,r,l,s,True)
    def test_nonfinite_time_rejected(self):
        p,t,r,l,s=self.clocks();t['core_inclusive_ms']=float('nan')
        with self.assertRaises(ValueError):verify.clocks(p,t,r,l,s,True)
    def test_no_adoption_from_primitive(self):
        p,t,r,l,s=self.clocks();l['adoptable']=True
        with self.assertRaises(ValueError):verify.clocks(p,t,r,l,s,True)


class RealFailure(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/loose_late_dual_pivot.json.xz').read_bytes()))
    def test_retained_proofs_are_valid_despite_numeric_stops(self):
        for key in ('worst','nonnegative','rank'):
            p=self.case[key];verify.proposal(p['model'],p['query'],p['proposal']);self.assertLess(p['proposal']['upper'],p['proposal']['initial_upper'])
        self.assertGreater(self.case['worst']['gap_to_paid_global_L'],46.)
    def test_looseness_is_rhs_objective_not_residual_rounding(self):
        c=next(r for r in self.case['certificate_components']if(r['owner'],r['group'],r['leaf'])==(4,1,58));self.assertGreater(c['original_rhs_sum'],46.);self.assertLess(c['stored_residual_charge'],1e-12);self.assertEqual(c['reason'],'NUMERIC_NONNEGATIVITY')
    def test_math_and_stationary_labels_do_not_make_coverage_pass(self):
        r=self.case['report'];self.assertTrue(r['pass_math']);self.assertEqual(r['stop_reasons'],dict(NUMERIC_STATIONARY=267,NUMERIC_NONNEGATIVITY=720,NUMERIC_RANK=113));self.assertEqual(r['factorizations'],20406);self.assertEqual([(x['covered'],x['requests'])for x in r['coverage']if x['axis']in (2,4,5)],[(34,49),(45,58),(48,60)]);self.assertFalse(r['candidate_gate']);self.assertFalse(r['geometry_gate']);self.assertGreater(r['new_cell_budget_m'],2000.)
    def test_all_slow_clocks_and_whole_cost_are_retained(self):
        c=self.case;p=[([],r)for r in c['owner_clocks']];self.assertFalse(verify.clocks(p,c['timing'],c['runner'],c['launcher'],c['summary'],True))
        with self.assertRaises(ValueError):verify.clocks(p[:-1],c['timing'],c['runner'],c['launcher'],c['summary'],True)
    def test_raw_identity_no_new_window_or_adoption(self):
        c=self.case;self.assertEqual(c['raw_sha256'],'7f3a7e6ce0f2d5815f8f0536a76ccaed6752719d31f55a2449b97b69b1420588');self.assertEqual(c['summary']['proposals'],1100);self.assertEqual(c['summary']['interpolation_obligations'],550)
        for key in ('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):self.assertFalse(c['report'][key])
        for key in ('observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(c['report'][key])
    def test_stopped_cli_cannot_reexecute(self):
        r=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')


if __name__=='__main__':unittest.main()
