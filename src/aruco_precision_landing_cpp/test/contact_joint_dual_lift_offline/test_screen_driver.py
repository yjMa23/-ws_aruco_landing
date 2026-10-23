"""Only analytic toy data enters the new executable; original files are not read."""
import copy
from fractions import Fraction as F
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import unittest
import uuid
import verify_joint as r
v=r.v
from wire import frames


def data():
    inputs=[];witnesses=[]
    for id,model in enumerate([0,1,78,96,107,268]):
        p,_=v.expected(1 if id in(2,4,5)else 0);n=p['columns']
        sha=hashlib.sha256(b''.join(struct.pack('<d',x)for x in p['a']+p['b'])).hexdigest()
        queries=[]
        for k in range(20):
            sign=1 if k<10 else -1;j=k%10;zero=n==2 and j==9
            direction=[0.]*n if zero else[float(sign)]+[0.]*(n-1)
            context=dict(kind='future'if 1<=j<=7 else'current',derivative=0 if j<=7 else j-7,
                sign=sign,tau=.13+.005*(j-1)if 1<=j<=7 else 0.)
            queries.append(dict(id=k,q=direction,context=context))
            point=['0']*n;point[0]='0'if zero else '1/2'if sign==1 else'-1/2'
            witnesses.append(dict(case_id=id,query_id=k,matrix_sha256=sha,q=direction,point_exact=point,lower_exact='0'if zero else'1/2'))
        case=dict(record='joint_case',id=id,model_index=model,kind='state_193',frame_id=193,current_time=1009.65,origin=1009.65,
            model_reference=1000.,rhs_revision=0,spec=dict(reference=1000.,first=1000.),problem=p,matrix_sha256=sha,
            candidate='ANALYTIC_TOY_ONLY',queries=queries)
        inputs.append(json.dumps(case).encode())
    inputs.append(json.dumps(dict(record='battery_preparation_summary',cases=6,queries=120,phase_cases=0)).encode())
    return inputs,dict(all_lower_witnesses_certified=True,witnesses=witnesses)


@unittest.skipUnless(os.environ.get('SCREEN_PROBE'),'SCREEN_PROBE required for synthetic executable tests')
class ScreenDriverTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.probe=Path(os.environ['SCREEN_PROBE']).resolve();cls.logs=Path(os.environ['SCREEN_LOG_DIR'])/uuid.uuid4().hex;cls.logs.mkdir(parents=True)
        cls.inputs,cls.bank=data();result=cls.execute(cls.inputs,'complete');assert result.returncode==0,result.stderr
        cls.raw=frames(result.stdout)

    @classmethod
    def execute(cls,inputs,name):
        text=b'\n'.join(inputs)+b'\n';result=subprocess.run([str(cls.probe),'--screen'],input=text,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=10)
        (cls.logs/(name+'.input')).write_bytes(text);(cls.logs/(name+'.stdout')).write_bytes(result.stdout);(cls.logs/(name+'.stderr')).write_bytes(result.stderr)
        (cls.logs/(name+'.exit')).write_text(str(result.returncode)+'\n');return result

    def check(self,raw=None,bank=None,ns=1,exitcode=0,unchanged=True):
        return r.verify_screen(self.inputs,self.raw if raw is None else raw,self.bank if bank is None else bank,dict(parent_outer_ns=ns,exit_code=exitcode,protected_unchanged=unchanged))

    def test_complete_toy_math_and_literal_identity(self):
        proof=self.check();self.assertTrue(proof['pass_math']);self.assertTrue(proof['pass_screen']);self.assertEqual(proof['transfer_attempts'],72);self.assertTrue(proof['pass_work_reduction'])

    def test_original_outer_gate_separate_from_math(self):
        proof=self.check(ns=25000001);self.assertTrue(proof['pass_math']);self.assertFalse(proof['pass_cost']);self.assertFalse(proof['pass_screen'])
        for code,unchanged in[(1,True),(0,False),(False,True)]:
            proof=self.check(exitcode=code,unchanged=unchanged);self.assertTrue(proof['pass_math']);self.assertTrue(proof['pass_cost']);self.assertFalse(proof['pass_screen'])

    def test_negative_and_loose_multipliers_refuse(self):
        raw=copy.deepcopy(self.raw);raw[0]['supports'][0]['weights'][0]=-1e-300;self.assertFalse(self.check(raw)['pass_math'])
        raw=copy.deepcopy(self.raw);raw[0]['supports'][0]['U']=[1.,1.];self.assertFalse(self.check(raw)['pass_math'])

    def test_stale_version_scope_and_false_lower_refused(self):
        raw=copy.deepcopy(self.raw);raw[0]['revision']=2
        with self.assertRaises(ValueError):self.check(raw)
        raw=copy.deepcopy(self.raw);raw[0]['revision']=False
        with self.assertRaises(ValueError):self.check(raw)
        raw=copy.deepcopy(self.raw);raw[0]['adoptable']=True
        with self.assertRaises(ValueError):self.check(raw)
        bank=copy.deepcopy(self.bank);bank['witnesses'][0]['point_exact'][0]='2'
        with self.assertRaises(ValueError):self.check(bank=bank)

    def test_truncated_extra_and_wrong_clock_input_fail(self):
        for name,inputs in [('truncated',self.inputs[:3]),('extra',self.inputs+[self.inputs[-1]])]:
            self.assertNotEqual(self.execute(inputs,name).returncode,0)
        inputs=list(self.inputs);x=json.loads(inputs[0]);x['current_time']+=.05;inputs[0]=json.dumps(x).encode()
        self.assertNotEqual(self.execute(inputs,'clock').returncode,0)

    def test_nonfinite_and_missing_query_fail(self):
        for field in('nan','count'):
            inputs=list(self.inputs);x=json.loads(inputs[0])
            if field=='nan':x['queries'][0]['q'][0]=float('nan')
            else:x['queries'].pop()
            inputs[0]=json.dumps(x).encode();self.assertNotEqual(self.execute(inputs,field).returncode,0)

    def test_output_failure_no_success(self):
        with Path('/dev/full').open('wb')as output:
            result=subprocess.run([str(self.probe),'--screen'],input=b'\n'.join(self.inputs)+b'\n',stdout=output,stderr=subprocess.PIPE,timeout=10)
        (self.logs/'output_failure.stderr').write_bytes(result.stderr);self.assertNotEqual(result.returncode,0)

    def test_invalid_batch_members_are_retained_as_failures(self):
        raw=copy.deepcopy(self.raw);raw[0]['valid']=False
        for s in raw[0]['supports']:s.update(valid=False,returned=False,reason='BATCH_UNRETURNED:LLT_FAILURE')
        raw[0]['transfer_attempts']=0
        for s in raw[0]['supports']:s['transferred']=False
        raw[-1].update(accepted=100,returned=100,all_batches_valid_and_ontime=False)
        proof=self.check(raw);self.assertFalse(proof['pass_screen']);self.assertEqual(len(proof['proofs']),120)


if __name__=='__main__':unittest.main()
