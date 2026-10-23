"""Synthetic algebra/format/driver checks; never read the original actual input."""
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import unittest
import uuid
import instrument as i
import verify as v


def matrix(x):return dict(rows=len(x),columns=len(x[0]),values=[a for row in x for a in row])
def vector(x):return matrix([[a]for a in x])


def sample():
    tiny=2.**-60;p=dict(columns=2,a=[1.,1.],b=[.5]);q=[1.,0.]
    case=dict(record='joint_case',id=0,model_index=0,kind='state_193',frame_id=193,current_time=1009.65,origin=1009.65,
        model_reference=1000.,rhs_revision=0,spec=dict(first=1000.,reference=1000.),problem=p,
        matrix_sha256=hashlib.sha256(b''.join(v.bits(x)for x in p['a']+p['b'])).hexdigest(),queries=[dict(id=k,q=q)for k in range(20)])
    literal=json.dumps(case).encode();g=[[1.,1.],[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]];h=[.5,1.,1.,1.,1.];w=[1.]+[tiny]*4
    trace=dict(record='case0_llt_failure',lane=0,iteration=1,q=q,factor_info=1,nearest=True,mxcsr=0x1f80,
        G_original=matrix(g),h_original=vector(h),G=matrix(g),h=vector(h),rho=vector([1.]*5),x=vector([0.,0.]),
        s=vector([1.]*5),w=vector(w),c=vector([-1.,-0.]),rp=vector([.5,0.,0.,0.,0.]),rd=vector([0.,1.]),
        diagonal=vector(w),H=matrix([[1.,1.],[1.,1.]]),factor_raw=matrix([[1.,1.],[1.,1.]]),available_points=[],adoptable=False,source_gate_pass=False,full_offline_goal_pass=False)
    result=dict(record='case0_diagnostic_result',input_literal=literal.decode(),revision=0,valid=False,reason='LLT_FAILURE',returned=0,
        adoptable=False,source_gate_pass=False,full_offline_goal_pass=False)
    return literal,result,trace


class DiagnosticReaderTests(unittest.TestCase):
    def test_exact_gram_is_spd_but_rounded_h_is_singular(self):
        report=v.verify(*sample());self.assertTrue(report['mechanism_proved']);self.assertEqual(report['mechanism'],'GRAM_FORMATION_LOST_SPD')
        self.assertEqual(report['replayed_pivot'],0.);self.assertTrue(report['pass_identity_and_state'])

    def test_positive_h_but_subtraction_pivot_rounds_zero(self):
        # 此H的有理det为正，但sqrt/除法再平方的舍入令第二pivot变负。
        h=[[3.,1.],[1.,math.nextafter(1./3.,math.inf)]];l00=math.sqrt(3.);l10=1./l00
        g=[[math.sqrt(3.),1./math.sqrt(3.)],[1e-8,0.],[0.,1e-8]]
        report=v.analyze(g,[1.,1.,1.],h,[[l00,1.],[l10,h[1][1]]])
        self.assertEqual(report['mechanism'],'LLT_ROUNDING_BREAKDOWN');self.assertTrue(report['mechanism_proved'])

    def test_matrix_formation_is_bound_by_arithmetic_not_arbitrary(self):
        with self.assertRaises(ValueError):v.analyze([[1.,0.],[0.,1.]],[1.,1.],[[1.,1.],[1.,1.]],[[1.,1.],[1.,1.]])

    def test_actual_factor_values_cannot_be_forged(self):
        literal,result,trace=sample();trace['factor_raw']['values'][2]=0.
        with self.assertRaises(ValueError):v.verify(literal,result,trace)

    def test_original_matrix_clock_q_and_positive_state_checked(self):
        for key,value in(('G',0.),('s',0.),('w',-1.),('diagonal',2.)):
            literal,result,trace=sample();trace[key]['values'][0]=value
            with self.assertRaises(ValueError):v.verify(literal,result,trace)
        literal,result,trace=sample();trace['q'][0]=-1.
        with self.assertRaises(ValueError):v.verify(literal,result,trace)
        literal,result,trace=sample();case=json.loads(literal);case['current_time']+=.05;literal=json.dumps(case).encode();result['input_literal']=literal.decode()
        with self.assertRaises(ValueError):v.verify(literal,result,trace)

    def test_residual_forward_error_is_not_a_free_tolerance(self):
        literal,result,trace=sample();trace['rd']['values'][0]=1e-3
        with self.assertRaises(ValueError):v.verify(literal,result,trace)

    def test_shape_nonfinite_and_rounding_rejected(self):
        for key,value in(('G',float('inf')),('rho',True)):
            literal,result,trace=sample();trace[key]['values'][0]=value
            with self.assertRaises(ValueError):v.verify(literal,result,trace)
        literal,result,trace=sample();trace['mxcsr']|=0x8000
        with self.assertRaises(ValueError):v.verify(literal,result,trace)
        literal,result,trace=sample();trace['s']['values'].pop()
        with self.assertRaises(ValueError):v.verify(literal,result,trace)

    def test_nonfinite_failed_matrix_stays_unproved(self):
        g=[[1.,0.],[0.,1.]];r=v.analyze(g,[1.,1.],[[float('inf'),0.],[0.,1.]],[[1.,0.],[0.,1.]])
        self.assertFalse(r['mechanism_proved'])

    def test_already_available_points_are_not_assumed_feasible(self):
        literal,result,trace=sample();trace['available_points']=[dict(query_id=1,iterations=0,done=True,point=[0.,0.])]
        self.assertEqual(len(v.verify(literal,result,trace)['available_points_checked']),1)
        trace['available_points'][0]['point'][0]=2.
        with self.assertRaises(ValueError):v.verify(literal,result,trace)

    def test_scope_and_original_rejection_stay_fixed(self):
        literal,result,trace=sample();result['valid']=True
        with self.assertRaises(ValueError):v.verify(literal,result,trace)
        literal,result,trace=sample();trace['adoptable']=True
        with self.assertRaises(ValueError):v.verify(literal,result,trace)


class InstrumentTests(unittest.TestCase):
    def test_exact_inverse_of_only_allowed_inserts(self):
        source=i.HEAD+'\n'+i.ALIASES+'\n'+i.ANCHOR+'\n';sha=hashlib.sha256(source.encode()).hexdigest()
        out=i.instrument(source,sha);self.assertEqual(out.replace(i.HOOK,i.ANCHOR).replace(i.ALIASES+i.HELPER,i.ALIASES).replace(i.HEAD+i.INCLUDES,i.HEAD),source)

    def test_wrong_source_or_duplicate_anchor_rejected(self):
        source=i.HEAD+'\n'+i.ALIASES+'\n'+i.ANCHOR+'\n'
        with self.assertRaises(ValueError):i.instrument(source,'wrong')
        source+=i.ANCHOR
        with self.assertRaises(ValueError):i.instrument(source,hashlib.sha256(source.encode()).hexdigest())


@unittest.skipUnless(os.environ.get('DIAGNOSTIC_PROBE'),'diagnostic native toy tests require executable')
class DriverTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.probe=Path(os.environ['DIAGNOSTIC_PROBE']).resolve();cls.logs=Path(os.environ['DIAGNOSTIC_LOG_DIR'])/uuid.uuid4().hex;cls.logs.mkdir(parents=True)
        literal,_,_=sample();case=json.loads(literal);case['problem']=dict(columns=2,a=[1.,0.,-1.,0.,0.,1.,0.,-1.],b=[.5]*4)
        p=case['problem'];case['matrix_sha256']=hashlib.sha256(b''.join(v.bits(x)for x in p['a']+p['b'])).hexdigest();cls.literal=json.dumps(case).encode()

    def call(self,data,name,args=None):
        result=subprocess.run([str(self.probe)]+(['--case0']if args is None else args),input=data,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=10)
        for suffix,value in(('input',data),('stdout',result.stdout),('stderr',result.stderr)):(self.logs/(name+'.'+suffix)).write_bytes(value)
        (self.logs/(name+'.exit')).write_text(str(result.returncode)+'\n');return result

    def test_only_toy_batch_runs_and_has_no_failure_trace(self):
        result=self.call(self.literal+b'\n','toy');self.assertEqual(result.returncode,0,result.stderr);self.assertEqual(result.stderr,b'')
        self.assertTrue(json.loads(result.stdout)['valid']);self.assertFalse(json.loads(result.stdout)['adoptable'])

    def test_scope_multi_input_and_missing_queries_reject(self):
        self.assertNotEqual(self.call(self.literal+b'\n','scope',['--other']).returncode,0)
        self.assertNotEqual(self.call(self.literal+b'\n'+self.literal+b'\n','extra').returncode,0)
        x=json.loads(self.literal);x['queries'].pop();self.assertNotEqual(self.call(json.dumps(x).encode(),'queries').returncode,0)

    def test_nonfinite_and_clock_reject(self):
        for name in('nonfinite','clock'):
            x=json.loads(self.literal)
            if name=='nonfinite':x['problem']['a'][0]=float('nan')
            else:x['origin']+=.05
            self.assertNotEqual(self.call(json.dumps(x).encode(),name).returncode,0)


if __name__=='__main__':unittest.main()
