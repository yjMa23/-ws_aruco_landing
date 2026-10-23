"""Analytic synthetic core roundtrip and refusal tests; never opens actual data."""
import copy
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest

import verify_core as c
import verify_api as v


def synthetic_inputs():
    cases=[];lowers={};n=2;a=[1.,0.,-1.,0.,0.,1.,0.,-1.];b=[.5]*4
    for i in range(6):
        if i==1:b[0]=.25
        if i==2:a+=[0.,1.];b+=[.25]
        if i==3:a[0]=2.
        if i==5:
            n=7;a=[float((j==k)*sign)for k in range(n)for sign in(1,-1)for j in range(n)];b=[.25]*14
        queries=[]
        for k in range(20):
            sign=1 if k%2 else -1
            q=[0.]*n if k%5==0 else [sign*(j+1)*(-1 if i==5 and j%2 else 1)for j in range(n)]
            point=([0.]*n if k%5==0 else [(.25 if i==5 else (.5 if i==0 or sign<0 else .25 if i<3 else .125)if j==0 else .5 if i<2 or sign<0 else .25)*(1 if x>0 else -1)for j,x in enumerate(q)])
            lowers[i,k]=point;queries.append(dict(id=k,q=q))
        problem=dict(columns=n,a=a[:],b=b[:]);matrix=hashlib.sha256(b''.join(struct.pack('<d',x)for x in a+b)).hexdigest()
        cases.append(dict(record='joint_case',id=i,kind='state_193',frame_id=193,key=[0,2 if i==5 else 0,0,1 if i==5 else 0],
            samples=171,rhs_revision=i,origin=1009.65,current_time=1009.65,model_reference=1000.,
            spec=dict(reference=1000.,first=1000.,domain='changed'if i==4 else'original'),
            problem=problem,matrix_sha256=matrix,row_count=len(b),candidate=None,queries=queries))
    cases.append(dict(record='battery_preparation_summary',cases=6,queries=120,phase_cases=0))
    lines=[json.dumps(x,separators=(',',':')).encode()for x in cases]
    return [(line,x)for line,x in zip(lines,cases)],lowers


class CoreCertificateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.probe=Path(os.environ['TRANSACTION_PROBE']).resolve()
        cls.evidence=Path(tempfile.mkdtemp(prefix='python_core_',dir=cls.probe.parent))
        cls.counter=0;cls.inputs,cls.lowers=synthetic_inputs()
        result=cls.invoke(b'\n'.join(line for line,_ in cls.inputs)+b'\n')
        if result.returncode:raise AssertionError(result.stderr.decode()+result.stdout.decode())
        cls.raw=[json.loads(x)for x in result.stdout.splitlines()]

    @classmethod
    def invoke(cls,data,full=False):
        prefix=cls.evidence/str(cls.counter);cls.counter+=1
        prefix.with_suffix('.input.jsonl').write_bytes(data)
        with open('/dev/full','wb')if full else tempfile.TemporaryFile()as unused:
            result=subprocess.run([str(cls.probe),'--synthetic'],input=data,stdout=unused if full else subprocess.PIPE,stderr=subprocess.PIPE)
        prefix.with_suffix('.stdout').write_bytes(result.stdout or b'');prefix.with_suffix('.stderr').write_bytes(result.stderr)
        prefix.with_suffix('.exit').write_text(str(result.returncode)+'\n');return result

    def check(self,raw=None):
        return c.check_stream(self.inputs,self.raw if raw is None else raw,self.lowers,synthetic=True)

    def test_complete_actual_core_synthetic120_n2_n7_and_lifecycle(self):
        report=self.check();self.assertTrue(report['pass_math']);self.assertEqual(report['native_solves'],96)
        self.assertEqual([self.raw[2*i]['update']['operation']for i in range(6)],['REBUILD','SAME_A','APPEND','REBUILD','REBUILD','REBUILD'])

    def test_raw_negative_micro_negative_and_nonfinite_rejected(self):
        for value in(-1e-300,float('nan'),float('inf')):
            raw=copy.deepcopy(self.raw);raw[0]['supports'][1]['library_weights'][0]=value
            with self.assertRaises(ValueError):self.check(raw)

    def test_mapping_and_canonical_weights_cannot_be_forged(self):
        for name in('library_to_canonical','weights'):
            raw=copy.deepcopy(self.raw);raw[4]['supports'][1][name][0]=999
            with self.assertRaises(ValueError):self.check(raw)

    def test_original_b_and_bound_tampering_rejected(self):
        for field in('B','U'):
            raw=copy.deepcopy(self.raw);raw[0]['supports'][1]['certificate'][field][1]=0.
            with self.assertRaises(ValueError):self.check(raw)
        p=copy.deepcopy(self.inputs[0][1]['problem']);p['b'][0]+=.1
        with self.assertRaises(ValueError):c.check_proof(p,self.inputs[0][1]['queries'][1]['q'],self.raw[0]['supports'][1],0,list(range(8)))

    def test_zero_cannot_invent_solve_or_nonempty(self):
        raw=copy.deepcopy(self.raw);raw[0]['supports'][0]['native_called']=True
        with self.assertRaises(ValueError):self.check(raw)
        raw=copy.deepcopy(self.raw);raw[0]['supports'][0]['certificate']['state']=1
        with self.assertRaises(ValueError):self.check(raw)
        raw=copy.deepcopy(self.raw);raw[0]['supports'][0]['deadline']=True
        with self.assertRaises(ValueError):self.check(raw)

    def test_infeasible_independent_lower_and_numeric_point_rejected(self):
        case=self.inputs[0][1];raw=self.raw[0]['supports'][1];mapping=list(range(8))
        with self.assertRaises(ValueError):c.check_proof(case['problem'],case['queries'][1]['q'],raw,0,mapping,lower=[1.,1.])
        bad=copy.deepcopy(raw);bad['primal'][0]=.9
        with self.assertRaises(ValueError):c.check_proof(case['problem'],case['queries'][1]['q'],bad,0,mapping)

    def test_deadline_status_iterations_callback_fail_closed(self):
        for field,value in(('total_s',1.),('status',6),('iterations',101),('callback_error',True),('deadline',True),('budget',True)):
            raw=copy.deepcopy(self.raw);raw[0]['supports'][1][field]=value
            with self.assertRaises(ValueError):self.check(raw)

    def test_truncated_extra_summary_and_case_identity_rejected(self):
        for raw in(self.raw[:-1],self.raw+[self.raw[-1]]):
            with self.assertRaises(ValueError):self.check(raw)
        for field,value in(('accepted_supports',119),('native_solves',120),('source_gate_pass',True)):
            raw=copy.deepcopy(self.raw);raw[-1][field]=value
            with self.assertRaises(ValueError):self.check(raw)
        raw=copy.deepcopy(self.raw);raw[0]['case_sha256']='0'*64
        with self.assertRaises(ValueError):self.check(raw)

    def test_phase_exact_empty_and_unknown(self):
        problem=dict(columns=2,a=[1.,0.,-1.,0.],b=[-.25,-.25]);rows,bounds,n=c.augmented(problem)
        weights=[.5,.5,0.,0.,0.,0.];proof=v.phase_math(rows,bounds,weights,range(2),n)
        raw=dict(valid=True,native_called=True,revision=3,status=0,iterations=1,budget=False,deadline=False,callback_error=False,
                 reason='CERTIFIED',library_weights=weights,weights=weights,library_to_canonical=list(range(6)),primal=[0.,0.,-.25],
                 basis=[0,-4,-5,-3,-1,-2,-6,-7,-8,-9],basis_rows=[0,1],total_s=.001,
                 certificate=dict(B=list(proof['B']),C=list(map(list,proof['C'])),U=None,S_I=list(proof['S_I']),D=list(proof['D']),state=-1))
        self.assertEqual(c.check_proof(problem,[],raw,3,list(range(6)),phase=True)['phase_state'],-1)
        raw['certificate']['S_I']=[1.,1.]
        with self.assertRaises(ValueError):c.check_proof(problem,[],raw,3,list(range(6)),phase=True)

    def test_cli_rejects_truncated_extra_order_shape_hash_clock_nonfinite(self):
        values=[x for _,x in self.inputs]
        variants=[values[:-1],values+[values[-1]]]
        for path,value in((('id',),1),(('problem','a'),[1.]),(('matrix_sha256',),'0'*64),(('origin',),1009.7),(('queries',0,'id'),1),(('problem','b',0),float('nan'))):
            changed=copy.deepcopy(values);node=changed[0]
            for k in path[:-1]:node=node[k]
            node[path[-1]]=value;variants.append(changed)
        for records in variants:
            result=self.invoke(('\n'.join(json.dumps(x)for x in records)+'\n').encode())
            self.assertNotEqual(result.returncode,0)

    def test_actual_output_failure_refuses_success(self):
        result=self.invoke(b'\n'.join(line for line,_ in self.inputs)+b'\n',full=True)
        self.assertEqual(result.returncode,2)


if __name__=='__main__':unittest.main()
