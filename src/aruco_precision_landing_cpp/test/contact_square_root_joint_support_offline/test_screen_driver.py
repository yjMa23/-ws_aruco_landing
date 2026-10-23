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
import verify_screen as r
import verify_synthetic as v


def data():
    inputs=[];witnesses=[]
    for id,model in enumerate([0,1,78,96,107,268]):
        p,_=v.expected(1 if id in(2,4,5)else 0);n=p['columns'];q=[1.]+[0.]*(n-1)
        sha=hashlib.sha256(b''.join(struct.pack('<d',x)for x in p['a']+p['b'])).hexdigest()
        case=dict(record='joint_case',id=id,model_index=model,kind='state_193',frame_id=193,current_time=1009.65,origin=1009.65,
            model_reference=1000.,rhs_revision=0,spec=dict(reference=1000.,first=1000.),problem=p,matrix_sha256=sha,
            candidate='ANALYTIC_TOY_ONLY',queries=[dict(id=k,q=q)for k in range(20)])
        inputs.append(json.dumps(case).encode())
        for k in range(20):witnesses.append(dict(case_id=id,query_id=k,matrix_sha256=sha,q=q,point_exact=['1/2']+['0']*(n-1),lower_exact='1/2'))
    inputs.append(json.dumps(dict(record='battery_preparation_summary',cases=6,queries=120,phase_cases=0)).encode())
    return inputs,dict(all_lower_witnesses_certified=True,witnesses=witnesses)


@unittest.skipUnless(os.environ.get('SCREEN_PROBE'),'SCREEN_PROBE required for synthetic executable tests')
class ScreenDriverTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.probe=Path(os.environ['SCREEN_PROBE']).resolve();cls.logs=Path(os.environ['SCREEN_LOG_DIR'])/uuid.uuid4().hex;cls.logs.mkdir(parents=True)
        cls.inputs,cls.bank=data();result=cls.execute(cls.inputs,'complete');assert result.returncode==0,result.stderr
        cls.raw=[json.loads(x)for x in result.stdout.splitlines()]

    @classmethod
    def execute(cls,inputs,name):
        text=b'\n'.join(inputs)+b'\n';result=subprocess.run([str(cls.probe),'--screen'],input=text,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=10)
        (cls.logs/(name+'.input')).write_bytes(text);(cls.logs/(name+'.stdout')).write_bytes(result.stdout);(cls.logs/(name+'.stderr')).write_bytes(result.stderr)
        (cls.logs/(name+'.exit')).write_text(str(result.returncode)+'\n');return result

    def check(self,raw=None,bank=None,ns=1):
        return r.verify(self.inputs,self.raw if raw is None else raw,self.bank if bank is None else bank,dict(parent_outer_ns=ns))

    def test_complete_toy_math_and_literal_identity(self):
        proof=self.check();self.assertTrue(proof['pass_math']);self.assertTrue(proof['pass_screen']);self.assertEqual(proof['fixed_L_full_P_checked'],120)

    def test_original_outer_gate_separate_from_math(self):
        proof=self.check(ns=25000001);self.assertTrue(proof['pass_math']);self.assertFalse(proof['pass_cost']);self.assertFalse(proof['pass_screen'])

    def test_negative_and_loose_multipliers_refuse(self):
        raw=copy.deepcopy(self.raw);raw[0]['supports'][0]['weights'][0]=-1e-300;self.assertFalse(self.check(raw)['pass_math'])
        raw=copy.deepcopy(self.raw);raw[0]['supports'][0]['U']=[1.,1.];self.assertFalse(self.check(raw)['pass_math'])

    def test_stale_version_scope_and_false_lower_refused(self):
        raw=copy.deepcopy(self.raw);raw[0]['revision']=2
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
        raw[-1].update(accepted=100,returned=100,all_batches_valid_and_ontime=False)
        proof=self.check(raw);self.assertFalse(proof['pass_screen']);self.assertEqual(len(proof['proofs']),120)


if __name__=='__main__':unittest.main()
