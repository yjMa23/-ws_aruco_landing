"""Independent original-row pairing, sign transfer, residuals and complete synthetic output."""
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import verify_paired as verify
old=verify.module('paired_synthetic_input',Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline/test_physical.py')


def example():
    model=dict(id=0,revision=0,problem=dict(columns=2,a=[],b=[]));prep=dict(id=0,revision=0,ready=True,reason='PAIRED_FULL_RANK_BASIS',pairs=[[0,1],[2,3]],scale=[1.,1.],total_s=.001);q=dict(q=[-1.,0.],constant_exact='0');r=dict(id=0,revision=0,q=[-1.,0.],valid=True,unitbox=False,reason='NONNEGATIVE_PAIRED_DIRECTION',rows=[1],weights=[1.],signed_coefficients=[-1.,0.],residual=[[0.,0.],[0.,0.]],upper=1.,total_s=.001);return model,q,prep,r


class Certificate(unittest.TestCase):
    def test_opposite_original_row_carries_negative_term(self):
        m,q,p,r=example();verify.basis(m,p);self.assertEqual(verify.proposal(m,q,p,r),1)
    def reject(self,change):
        m,q,p,r=example();change(m,q,p,r)
        with self.assertRaises((ValueError,KeyError)):verify.basis(m,p);verify.proposal(m,q,p,r)
    def test_negative_term_cannot_be_clipped_away(self):self.reject(lambda m,q,p,r:r.update(rows=[],weights=[]))
    def test_wrong_opposite_index(self):self.reject(lambda m,q,p,r:p['pairs'].__setitem__(0,[0,2]))
    def test_negative_weight(self):self.reject(lambda m,q,p,r:r['weights'].__setitem__(0,-1e-20))
    def test_forged_residual(self):self.reject(lambda m,q,p,r:r['residual'].__setitem__(0,[1e-20,2e-20]))
    def test_wrong_version(self):self.reject(lambda m,q,p,r:r.update(revision=1))
    def test_wrong_q(self):self.reject(lambda m,q,p,r:r['q'].__setitem__(0,1.))
    def test_forged_scale(self):self.reject(lambda m,q,p,r:p['scale'].__setitem__(0,.5))
    def test_nonfinite_coefficient(self):self.reject(lambda m,q,p,r:r['signed_coefficients'].__setitem__(0,float('nan')))
    def test_unitbox_is_explicit_not_a_fake_paired_certificate(self):
        m,q,p,r=example();p.update(ready=False,pairs=[],scale=[],reason='PAIR_SCALE');r.update(unitbox=True,rows=[],weights=[],signed_coefficients=[],residual=[[-1.,-1.],[0.,0.]]);verify.basis(m,p);verify.proposal(m,q,p,r)


class Native(unittest.TestCase):
    @staticmethod
    def run_case(case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'synthetic.json';p.write_text(json.dumps(case));r=subprocess.run([str(Path(os.environ['PAIRED_BUILD'])/'paired_basis_probe'),str(p)],capture_output=True,timeout=3.)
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
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/loose_late_paired_basis.json.xz').read_bytes()))
    def test_complete_original_problem_certificates_valid_but_loose(self):
        for key in ('worst','negative'):
            p=self.case[key];verify.basis(p['model'],p['preparation']);verify.proposal(p['model'],p['query'],p['preparation'],p['proposal'])
        self.assertGreater(self.case['worst']['gap_to_paid_global_L'],.06)
    def test_negative_terms_are_retained_on_opposite_rows(self):
        p=self.case['negative'];self.assertTrue(any(x<0 for x in p['proposal']['signed_coefficients']));p['proposal'].update(rows=[],weights=[])
        with self.assertRaises(ValueError):verify.proposal(p['model'],p['query'],p['preparation'],p['proposal'])
    def test_math_and_zero_native_calls_do_not_make_coverage_pass(self):
        r=self.case['report'];self.assertTrue(r['pass_math']);self.assertEqual(self.case['summary']['native_calls'],0);self.assertEqual([(x['covered'],x['requests'])for x in r['coverage']if x['axis']in (2,4,5)],[(2,49),(13,58),(17,60)]);self.assertFalse(r['candidate_gate']);self.assertFalse(r['geometry_gate']);self.assertGreater(r['new_cell_budget_m'],.07)
    def test_all_slow_clocks_are_required_and_complete_cost_fails(self):
        c=self.case;p=[([],r)for r in c['owner_clocks']];self.assertFalse(verify.clocks(p,c['timing'],c['runner'],c['launcher'],c['summary'],True))
        with self.assertRaises(ValueError):verify.clocks(p[:-1],c['timing'],c['runner'],c['launcher'],c['summary'],True)
    def test_raw_identity_and_no_adoption_or_new_window(self):
        c=self.case;self.assertEqual(c['raw_sha256'],'eb4242a6f5b14cb87ffa3a14d5ea249508f65a693e16cf8fd04e5c7da19ff858');self.assertEqual(c['summary']['proposals'],1100);self.assertEqual(c['summary']['interpolation_obligations'],550)
        for key in ('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):self.assertFalse(c['report'][key])
        for key in ('observation_to_publication_ms','handover_ms','command_adoption_ms'):self.assertIsNone(c['report'][key])
    def test_stopped_cli_rejects_reexecution(self):
        r=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')


if __name__=='__main__':unittest.main()
