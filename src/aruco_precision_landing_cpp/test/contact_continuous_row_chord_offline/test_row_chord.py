"""Independent chord algebra and endpoint-certificate adversaries; no original trial."""
from fractions import Fraction as F
import copy
import io
import json
import lzma
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import verify_row_chord as verify
from row_chord_data import cpj


def endpoints():
    m=dict(id=0,axis=2,revision=0,problem=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.],b=[1.]*4));groups=[];records=[]
    for g in range(4):
        sign=2*(g%2)-1;q=[float(sign),0.];row=0 if sign==1 else 1;weights=[0.]*8;weights[row]=1.;point=[float(sign),0.]
        source=dict(leaf=0,id=0,revision=0,q=q,constant_exact='0',pad=0.);groups.append([source])
        records.append(dict(record='directions',group=g,axis=2,derivative=0,sign=sign,queries=[dict(leaf=0,id=0,revision=0,q=q,pad=0.,constant_interval=[0.,0.])]))
        records.append(dict(record='upper',group=g,leaf=0,revision=0,q=q,admitted=True,reason='CURRENT_NONNEGATIVE_UPPER',numeric=point,weights=weights,full_backend_certificate=False,raw=dict(backend_attempted=False,backend=None,sparse_bound=1.,rows=[row],weights=[1.])))
        records.append(dict(record='lower',group=g,leaf=0,revision=0,q=q,admitted=True,reason='STRICT_CURRENT_LOWER',phase_called=False,phase=None,bound_raw=point,point_interval=[[point[0],point[0]],[0.,0.]],witness=dict(valid=True,numeric_gate=True,kind='POINT',point=point,center=[],tau=0.,value=[1.,1.])))
        records.append(dict(record='group',id=g,axis=2,families_added=[],visits=[dict(leaf=0,weights=weights,point_interval=[])],lower_requests=[dict(leaf=0,weights=[],point_interval=[[point[0],point[0]],[0.,0.]])],proofs=[dict(leaf=0,family=-2,rows=[row],weights=[1.],residual=[[0.,0.],[0.,0.]],upper=1.)],lower=1.,upper=1.,lower_group=g,lower_leaf=0,tight=True,math_ms=0.))
    return dict(models=[m],axis=2),groups,records


class Certificate(unittest.TestCase):
    def test_all_four_endpoint_groups(self):
        data,groups,records=endpoints();r=verify.endpoint_audit(data,groups,records);self.assertEqual(r['obligations'],4);self.assertTrue(r['complete'])
    def test_missing_endpoint(self):
        data,groups,records=endpoints()
        with self.assertRaises(ValueError):verify.endpoint_audit(data,groups,records[:-4])
    def test_negative_multiplier(self):
        data,groups,records=endpoints();records[3]['proofs'][0]['weights'][0]=-1e-20
        with self.assertRaises(ValueError):verify.endpoint_audit(data,groups,records)
    def test_bad_residual(self):
        data,groups,records=endpoints();records[3]['proofs'][0]['residual'][0]=[1e-20,2e-20]
        with self.assertRaises(ValueError):verify.endpoint_audit(data,groups,records)
    def test_wrong_version(self):
        data,groups,records=endpoints();records[1]['revision']=1
        with self.assertRaises(ValueError):verify.endpoint_audit(data,groups,records)
    def test_duplicate_leaf(self):
        data,groups,records=endpoints();records[3]['proofs'].append(copy.deepcopy(records[3]['proofs'][0]))
        with self.assertRaises(ValueError):verify.endpoint_audit(data,groups,records)
    def test_analytic_bow_exact_maxima(self):
        self.assertEqual(verify.chord_maximum(1,2,0),2);self.assertEqual(verify.chord_maximum(1,1,1),F(5,4));self.assertEqual(verify.chord_maximum(1,3,1),3)
    def test_maximum_bounds_whole_interval(self):
        for a,b,c in [(F(-1,100),F(1,100),F(1,10)),(F(1),F(1),F(1)),(F(2),F(3),F(4))]:
            upper=verify.chord_maximum(a,b,c)
            for k in range(101):
                t=F(k,100);self.assertGreaterEqual(upper,(1-t)*a+t*b+c*t*(1-t))
    def test_negative_curvature(self):
        with self.assertRaises(ValueError):verify.chord_maximum(0,0,-1)
    def test_negative_direction_rounding_uses_signed_analytic_coefficients(self):
        spec=dict(harmonic=False,frequency=0.,scale=[2.,3.])
        self.assertEqual(verify.direction_rounding(spec,F(1),-1,[-2.,-3.]),0)
        self.assertGreater(verify.direction_rounding(spec,F(1),-1,[2.,3.]),0)
    def test_original_analytic_affine_and_harmonic(self):
        spec=dict(harmonic=False,frequency=0.,scale=[2.,3.]);q=verify.coefficients(spec,F(1),F(2),0);bounds=verify.cohort.continuous.geometry.bounds
        self.assertLessEqual(bounds(q[1])[0],3);self.assertGreaterEqual(bounds(q[1])[1],6)
        spec=dict(harmonic=True,frequency=.7,scale=[.1,8.,1.,1.,.01,.01,.02]);q=verify.coefficients(spec,F(9),F(10),2);self.assertEqual(len(q),7);self.assertLessEqual(bounds(q[6])[0],0);self.assertGreaterEqual(bounds(q[6])[1],0)


class FailedDevelopment(unittest.TestCase):
    def setUp(self):
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/chord_development_failure.json.xz').read_bytes()))
    def check(self):
        x=self.case;return verify.check_clocks(x['timing'],x['runner'],x['launcher'],False,False)
    def test_actual_failure_keeps_all_fixed_gates(self):
        x=self.case;c=x['comparison'];self.assertFalse(c['math_gate']);self.assertGreater(c['gaps'][0],50e-6);self.assertFalse(c['improvement_gate']);self.assertGreater(c['new_cell']['ideal_gap_budget_m'],.005)
        self.assertGreater(x['timing']['core_inclusive_ms'],25.);self.assertFalse(self.check());self.assertEqual(x['summary']['obligations'],376);self.assertEqual(x['summary']['chord_obligations'],188)
        self.assertEqual(x['raw_sha256'],'0ba708f1f817542791abc93ee99e3837b4ed9a3c1b903cdb22eb679e858f39b0');self.assertFalse(x['summary']['adoptable'])
    def test_nonfinite_clock_rejected(self):
        self.case['timing']['core_inclusive_ms']=float('nan')
        with self.assertRaises(ValueError):self.check()
    def test_backward_clock_rejected(self):
        self.case['launcher']['launcher_total_ms']=1.
        with self.assertRaises(ValueError):self.check()
    def test_failed_exit_cannot_be_relabelled_success(self):
        self.case['runner']['exit']=0
        with self.assertRaises(ValueError):self.check()
    def test_incomplete_work_does_not_gain_adoption(self):
        self.case['runner']['adoptable']=True
        with self.assertRaises(ValueError):self.check()
    def test_bool_clock_rejected(self):
        self.case['timing']['dom_ms']=False
        with self.assertRaises(ValueError):self.check()
    def test_cli_stopped_before_any_trial(self):
        r=subprocess.run(['python3',str(Path(__file__).parent/'row_chord_run.py')],capture_output=True,timeout=3.)
        self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')


class Native(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.binary=Path(os.environ['ROW_CHORD_BUILD'])/'row_chord_probe'
    def test_bad_argument_retains_failure(self):
        r=subprocess.run([str(self.binary)],capture_output=True,timeout=3.);self.assertEqual(r.returncode,1);records=[v for _,_,v in cpj.records(io.BytesIO(r.stdout))];self.assertEqual(records[-1]['record'],'failure');self.assertFalse(records[-1]['source_gate_pass'])
    def test_complete_synthetic_class_emits_all_endpoint_and_chord_proofs(self):
        refs=[]
        for j in range(6):
            mu=5. if j==2 else 0.;e=.02 if j==2 else 1e-6;v=.1 if j==2 else 1e-6
            refs.append(dict(complete=True,current_time=1009.65,current_lower=[mu-e,-v,-v],current_upper=[mu+e,v,v],physical_jerk_cap=0.,curve=dict(kind='current_state_taylor',reference=1009.65,mean_pva=[mu,0.,0.])))
        spec=dict(first=1000.,reference=1009.65,offset=5.,amplitude=0.,frequency=0.,radius=0.,product_factor=0.,harmonic=False,scale=[.0001,.0001])
        models=[dict(id=i,axis=2,revision=0,samples=171,observed=1009.65,spec=spec,problem=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.],b=[1.]*4)) for i in range(94)]
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'synthetic.json';p.write_text(json.dumps(dict(origin=1009.65,a=.155,b=.16,models=models,reference_axes=refs)))
            r=subprocess.run([str(self.binary),str(p)],capture_output=True,timeout=3.);self.assertEqual(r.returncode,0,r.stderr)
            records=[v for _,_,v in cpj.records(io.BytesIO(r.stdout))];summary=records[-1];self.assertEqual(summary['groups'],4);self.assertEqual(summary['obligations'],376);self.assertEqual(summary['chord_obligations'],188)
            self.assertEqual(len([v for v in records if v['record']=='chord']),94);self.assertFalse(summary['source_gate_pass'])
            expected=[]
            for direction in (v for v in records if v['record']=='directions'):
                expected.append([dict(**{k:q[k] for k in ('leaf','id','revision','q','pad')},constant_exact=str(F(q['pad']))) for q in direction['queries']])
            result=verify.endpoint_audit(dict(models=models,axis=2),expected,[v for v in records if v['record'] in ('directions','upper','lower','group')]);self.assertEqual(result['obligations'],376)
            self.assertEqual(len(next(v for v in records if v['record']=='comparison')['baseline']['cells']),200)
    def test_incomplete_class_fails_before_support(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/'bad.json';p.write_text(json.dumps(dict(origin=1009.65,a=.155,b=.16,models=[])));r=subprocess.run([str(self.binary),str(p)],capture_output=True,timeout=3.)
            self.assertEqual(r.returncode,1);records=[v for _,_,v in cpj.records(io.BytesIO(r.stdout))];self.assertFalse(any(v['record']=='upper' for v in records))


if __name__=='__main__':unittest.main()
