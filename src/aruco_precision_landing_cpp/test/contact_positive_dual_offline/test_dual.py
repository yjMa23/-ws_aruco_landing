"""Exact sparse certificate adversaries and full synthetic all-return protocol; no native solve."""
import copy
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from dual_data import cpj
import verify_dual as verify


def synthetic():
    problem=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.,1.,1.,-1.,-1.],b=[1.,1.,1.,1.,2.,2.]);models=[dict(id=i,revision=0,problem=problem)for i in range(275)]
    jobs=[dict(source=dict(owner=0,axis=0,sign=1,group=0,tau=.155,leaf=0,revision=0),model=0,q=[-.2,-.2],dual=[.1,.2,.3,.4,.5,.6],native_bound=4.,native_status=0,native_iterations=3)for _ in range(83)]
    return dict(models=models,jobs=jobs)


def clocks(candidate=True):
    flags=dict(source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    return dict(record='timing',dom_ms=2.,core_inclusive_ms=9.,internal_inclusive_ms=11.),dict(exit=0 if candidate else 1,failure=None,subprocess_through_fsync_ms=13.,**flags),dict(exit=0,launcher_total_ms=20.,**flags)


class Arithmetic(unittest.TestCase):
    def test_original_dense_exact_bound(self):
        case=synthetic();j=case['jobs'][0];self.assertLessEqual(verify.exact_bound(case['models'][0],j['q'],j['dual']),4)
    def test_negative_paid_dual_cannot_be_hidden(self):
        case=synthetic();j=case['jobs'][0];j['dual'][0]=-1e-30
        with self.assertRaises(ValueError):verify.exact_bound(case['models'][0],j['q'],j['dual'])
    def test_complete_clock_gate_includes_all_work(self):
        self.assertTrue(verify.clocks(*clocks(),True,.001))
        t,r,l=clocks();t.update(core_inclusive_ms=11.,internal_inclusive_ms=13.);r['subprocess_through_fsync_ms']=15.;self.assertFalse(verify.clocks(t,r,l,True,.001))
    def test_inclusive_clock_order_and_nonfinite_rejected(self):
        t,r,l=clocks();l['launcher_total_ms']=1.
        with self.assertRaises(ValueError):verify.clocks(t,r,l,True,.001)
        t,r,l=clocks();t['core_inclusive_ms']=float('nan')
        with self.assertRaises(ValueError):verify.clocks(t,r,l,True,.001)
    def test_paid_postprocessor_cannot_claim_source_or_wrong_exit(self):
        t,r,l=clocks();r['source_gate_pass']=True
        with self.assertRaises(ValueError):verify.clocks(t,r,l,True,.001)
        t,r,l=clocks();r['exit']=1
        with self.assertRaises(ValueError):verify.clocks(t,r,l,True,.001)
    def test_kernel_only_timing_cannot_hide_larger_work(self):
        with self.assertRaises(ValueError):verify.clocks(*clocks(),True,.010)
    def test_bad_binary_prefix_rejected(self):
        with self.assertRaises(ValueError):list(cpj.records(io.BytesIO(b'CPJCB001\x00\x10\x00\x00\x00short')))


class NativeProtocol(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.binary=Path(os.environ['POSITIVE_DUAL_BUILD'])/'positive_dual_probe';cls.case=synthetic()
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'synthetic.json';p.write_text(json.dumps(cls.case));cls.result=subprocess.run([str(cls.binary),str(p)],capture_output=True,timeout=3.)
        cls.records=[r for _,_,r in cpj.records(io.BytesIO(cls.result.stdout))]
    def test_all83_synthetic_returns_are_certified(self):
        self.assertEqual(self.result.returncode,0,self.result.stderr);r=verify.certificates(self.case,self.records);self.assertEqual(r['attempted'],83);self.assertEqual(r['tight_nonempty'],83);self.assertLessEqual(r['max_rows'],2);self.assertEqual(self.records[-1]['native_calls'],0);self.assertFalse(self.records[-1]['adoptable'])
    def test_negative_output_weight_rejected(self):
        r=copy.deepcopy(self.records);r[0]['weights'][0]=-1e-20
        with self.assertRaises(ValueError):verify.certificates(self.case,r)
    def test_residual_understatement_rejected(self):
        r=copy.deepcopy(self.records);r[0]['residual'][0]=[1.,2.]
        with self.assertRaises(ValueError):verify.certificates(self.case,r)
    def test_wrong_revision_and_wrong_source_rejected(self):
        r=copy.deepcopy(self.records);r[0]['revision']=1
        with self.assertRaises(ValueError):verify.certificates(self.case,r)
        r=copy.deepcopy(self.records);r[0]['source']['tau']=.16
        with self.assertRaises(ValueError):verify.certificates(self.case,r)
    def test_missing_failed_or_late_return_cannot_be_dropped(self):
        with self.assertRaises(ValueError):verify.certificates(self.case,self.records[1:])
    def test_original_paid_bound_cannot_be_shrunk(self):
        case=copy.deepcopy(self.case);case['jobs'][0]['native_bound']=0.
        with self.assertRaises(ValueError):verify.certificates(case,self.records)
    def test_negative_input_keeps_failure_among_all83(self):
        case=copy.deepcopy(self.case);case['jobs'][0]['dual'][0]=-1e-20
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'bad.json';p.write_text(json.dumps(case));r=subprocess.run([str(self.binary),str(p)],capture_output=True,timeout=3.)
        records=[v for _,_,v in cpj.records(io.BytesIO(r.stdout))];self.assertEqual(len(records),84);self.assertFalse(records[0]['valid']);self.assertEqual(records[0]['reason'],'NEGATIVE_INPUT_DUAL');self.assertEqual(records[-1]['attempted'],83);self.assertFalse(records[-1]['source_gate_pass'])
    def test_bad_argument_retains_refusal(self):
        r=subprocess.run([str(self.binary)],capture_output=True,timeout=3.);self.assertEqual(r.returncode,1);records=[v for _,_,v in cpj.records(io.BytesIO(r.stdout))];self.assertEqual(records[-1]['record'],'failure');self.assertFalse(records[-1]['adoptable'])


class RealLatePositiveDual(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_positive_dual.json.xz').read_bytes()))
    def test_kernel_only_pass_cannot_hide_failed_complete_cost(self):
        c=self.case;self.assertEqual(c['summary']['attempted'],83);self.assertEqual(c['summary']['tight_nonempty'],83);self.assertLess(c['summary']['kernel_s']*1000,10.);self.assertGreater(c['timing']['core_inclusive_ms'],10.)
        self.assertFalse(verify.clocks(c['timing'],c['runner'],c['launcher'],True,c['summary']['kernel_s']))
    def test_retained_original_fullP_example_rechecks_exact_certificate(self):
        e=self.case['example'];r=e['result'];j=e['job'];m=e['model'];self.assertEqual(len(r['rows']),7);upper=verify.original.certificate(m,dict(q=j['q'],constant_exact='0'),r)
        self.assertGreaterEqual(verify.F(j['native_bound']),verify.exact_bound(m,j['q'],j['dual']));self.assertLessEqual(upper-verify.F(j['native_bound']),verify.F(1e-10));self.assertTrue(all(w>0 for w in r['weights']))
    def test_previous_clipped_sparse_bound_is_not_relabelled_tight(self):
        e=self.case['example'];self.assertGreater(e['job']['old_sparse_bound']-e['job']['native_bound'],1e-9);self.assertTrue(e['result']['tight'])
    def test_paid_role_does_not_claim_native_discovery_or_adoption(self):
        c=self.case;self.assertEqual(c['raw_sha256'],'3b8229b51a85b95b511016331dbedfa29ec61da46cbd7434b95f721952ea876a');self.assertEqual(c['summary']['native_calls'],0);self.assertTrue(c['summary']['only_paid_dual_postprocessing']);self.assertFalse(c['summary']['adoptable']);self.assertEqual(c['runner']['exit'],0)
    def test_stopped_cli_cannot_launch_the_fixed_trial(self):
        r=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')


if __name__=='__main__':unittest.main()
