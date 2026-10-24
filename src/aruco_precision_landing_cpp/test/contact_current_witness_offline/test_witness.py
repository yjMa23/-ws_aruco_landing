"""Synthetic verifier adversaries and zero-source native/protocol failure checks."""
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import verify_witness as reader
import verify_integer as integer_reader
import run_pair as run
from evidence import cpj


def fixture():
    m=dict(id=0,axis=0,revision=0,problem=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.],b=[1.]*4));queries=[dict(q=[-1.,0.],constant_exact='0'),dict(q=[1.,0.],constant_exact='0')]
    def upper(g):
        row=1-g;weights=[0.]*8;weights[row]=1.;attempted=g==1
        return dict(record='upper',group=g,leaf=0,revision=0,q=queries[g]['q'],admitted=True,reason='CURRENT_NONNEGATIVE_UPPER',numeric=[.1,0.],weights=weights,full_backend_certificate=False,
                    raw=dict(backend_attempted=attempted,backend=dict(valid=True,status=0,iterations=1,dual=[1.,0.,0.,0.],primal=[1.,0.],bound=1.) if attempted else None,sparse_bound=1.,rows=[row],weights=[1.],fallback=dict(primal=[.2,0.])))
    low=dict(record='lower',group=1,leaf=0,revision=0,q=[1.,0.],admitted=True,reason='STRICT_CURRENT_LOWER',phase_called=False,phase=None,bound_raw=[.1,0.],point_interval=[[1.,1.],[0.,0.]],
             witness=dict(valid=True,numeric_gate=True,kind='POINT',point=[1.,0.],center=[],tau=0.,value=[1.,1.]))
    proof=dict(record='proof',group=1,rows=[0],weights=[1.],residual=[[0.,0.],[0.,0.]],upper=1.,lower=1.,tight=True)
    records=[upper(0),upper(1),low,proof,dict(record='summary',groups=2,tight=True,H_s=0,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)]
    clocks=[dict(record='timing',tight=True,internal_inclusive_ms=1.),dict(exit=0,failure=None,subprocess_through_fsync_ms=2.),dict(exit=0,launcher_total_ms=3.)]
    return m,queries,records,clocks


class Verifier(unittest.TestCase):
    def setUp(self):self.m,self.q,self.r,self.clocks=fixture()
    def check(self):return reader.verify(self.m,self.q,self.r,*self.clocks)
    def test_synthetic_full_proof(self):self.assertTrue(self.check()['root_cause_gate'])
    def test_integer_full_proof(self):
        data=dict(model=self.m,queries=[dict(q=q['q'],constant_interval=[0.,0.]) for q in self.q]);self.assertTrue(integer_reader.verify(data,self.r)['tight'])
    def test_wrong_version_and_boolean_version(self):
        for value in (1,False):
            self.r[1]['revision']=value
            with self.assertRaises(ValueError):self.check()
    def test_wrong_direction(self):
        self.r[1]['q']=[-1.,0.]
        with self.assertRaises(ValueError):self.check()
    def test_negative_multiplier(self):
        self.r[3]['weights'][0]=-1e-20
        with self.assertRaises(ValueError):self.check()
    def test_bad_residual(self):
        self.r[3]['residual'][0]=[1e-20,2e-20]
        with self.assertRaises(ValueError):self.check()
    def test_point_violating_last_box(self):
        self.r[2]['witness']['point'][1]=1.0000000001
        with self.assertRaises(ValueError):self.check()
    def test_unpaid_gate_proposal(self):
        self.r[2]['bound_raw']=[.7,0.]
        with self.assertRaises(ValueError):self.check()
    def test_unexecuted_backend_cannot_qualify_native(self):
        self.r[1]['raw']['backend_attempted']=False;self.r[1]['raw']['backend']=None
        with self.assertRaises(ValueError):self.check()
    def test_failure_exit(self):
        self.clocks[1]['exit']=1
        with self.assertRaises(ValueError):self.check()
    def test_all_slow_samples_are_failures(self):
        self.clocks[0]['internal_inclusive_ms']=6.;self.clocks[1]['subprocess_through_fsync_ms']=7.;self.clocks[2]['launcher_total_ms']=8.
        self.assertFalse(self.check()['cost_gate']);self.clocks[0]['internal_inclusive_ms']=1.;self.clocks[2]['launcher_total_ms']=50.0001;self.assertFalse(self.check()['cost_gate'])
    def test_nonfinite_and_unexecuted_clock(self):
        for value in (None,False,float('inf'),float('nan'),-1.):
            self.clocks[0]['internal_inclusive_ms']=value
            with self.assertRaises(ValueError):self.check()
    def test_clock_regression(self):
        self.clocks[2]['launcher_total_ms']=1.
        with self.assertRaises(ValueError):self.check()
    def test_truncated_records_fail(self):
        self.r.pop()
        with self.assertRaises(ValueError):self.check()
    def test_no_false_source_claim(self):
        self.r[-1]['source_gate_pass']=True
        with self.assertRaises(ValueError):self.check()


class Native(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.binary=Path(os.environ['WITNESS_BUILD'])/'current_witness_probe'
    def test_bad_argument_retains_failure_prefix(self):
        r=subprocess.run([str(self.binary)],capture_output=True,timeout=3.);self.assertEqual(r.returncode,1)
        records=[v for _,_,v in cpj.records(io.BytesIO(r.stdout))];self.assertEqual(records[-1]['record'],'failure');self.assertFalse(records[-1]['source_gate_pass'])
    def test_runner_preserves_child_failure_and_all_bytes(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td);run.execute(Path('/bin/false'),p/'no-input-needed',p/'out');r=json.loads((p/'out/runner.json').read_bytes())
            self.assertEqual(r['exit'],1);self.assertFalse(r['source_gate_pass']);self.assertEqual((p/'out/raw.cpj').read_bytes(),b'')
    def test_missing_file_has_no_upper_or_usable_source(self):
        r=subprocess.run([str(self.binary),'/missing/unit/input'],capture_output=True,timeout=3.);self.assertEqual(r.returncode,1)
        records=[v for _,_,v in cpj.records(io.BytesIO(r.stdout))];self.assertFalse(any(v['record']=='upper' for v in records));self.assertFalse(records[-1]['source_gate_pass'])


class MarginalFloor(unittest.TestCase):
    def test_exact_symmetric_floor_and_polynomial(self):
        from audit_taylor_ceiling import halfwidth_floor,radius
        from fractions import Fraction as F
        rho=halfwidth_floor([10.,0.,0.],[-9.,11.,2.,2.,3.,3.]);self.assertEqual(rho,[F(1),F(2),F(3)])
        self.assertEqual(radius(rho,F(1,2)),F(19,8))
    def test_invalid_radius_or_missing_proof_cannot_produce_floor(self):
        from audit_taylor_ceiling import halfwidth_floor,radius
        with self.assertRaises(ValueError):halfwidth_floor([0.,0.,0.],[0.]*6)
        with self.assertRaises(ValueError):halfwidth_floor([0.,0.],[1.]*6)
        with self.assertRaises(ValueError):radius([1,2,3],-.01)
    def test_floor_radius_monotonically_uses_closed_right_endpoint(self):
        from audit_taylor_ceiling import radius
        from fractions import Fraction as F
        rho=[F(1,1000),F(2,1000),F(3,1000)]
        self.assertGreater(radius(rho,F(16,100)),radius(rho,F(155,1000)));self.assertEqual(radius(rho,0),rho[0])


if __name__=='__main__':unittest.main()
