"""Synthetic-only exact certificate admission; no solver or actual screen run."""
import copy
from fractions import Fraction as F
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import verify_exact as v

sys.path.insert(0,str(v.HERE.parent/'contact_primal_stream_offline'))
import test_verify_joint as fixtures
legacy_support=fixtures.support
raw=fixtures.raw


def exact_support():
    s=legacy_support()
    s.update(reason='EXACT_BASIS_CONSTRUCTION',accepted_source='EXACT_BASIS_CONSTRUCTION',exact=dict(attempted=True,valid=True,
        reason='EXACT_BASIS_ACCEPTED',rows=[0,3],lambda_exact=['1','0'],weights=[1.,0.],
        positive_underflow=[False,False],bound=.5,total_s=0.))
    return s


def no_exact():
    return dict(attempted=False,valid=False,reason='',rows=[],lambda_exact=[],weights=[],positive_underflow=[],bound=None,total_s=0.)


class ExactChecks(unittest.TestCase):
    def setUp(self):
        self.p=dict(columns=2,a=[1.,0.],b=[.5]);self.q=dict(id=0,q=[1.,0.]);self.s=exact_support()

    def check(self,point=('1/2','0')):
        return v.check_support(self.p,self.q,self.s,list(point)if point is not None else None)

    def test_actual_exact_equations_and_lower(self):
        report=self.check();self.assertTrue(report['pass_math'])
        self.assertTrue(report['exact']['integer_floor_verified'])
        self.assertTrue(report['exact']['actual_transpose_equations_pass'])
        self.assertTrue(self.check(None)['lower_pending'])

    def test_numeric_negative_remains_unchanged_while_exact_zero_is_proven(self):
        self.s['raw_lambda'][1]=-1e-30;before=copy.deepcopy(self.s)
        self.assertTrue(self.check()['pass_math']);self.assertEqual(self.s,before)
        with self.assertRaises(ValueError):v.old.check_support(self.p,self.q,self.s,['1/2','0'])

    def test_numeric_nonfinite_lambda_is_only_preserved_diagnostic(self):
        self.s['raw_lambda']=['NaN','-Infinity']
        before=copy.deepcopy(self.s)
        self.assertTrue(self.check()['pass_math'])
        self.assertEqual(self.s,before)

    def test_exact_child_time_cannot_exceed_whole_support_time(self):
        self.s['exact']['total_s']=1.
        with self.assertRaisesRegex(ValueError,'TIMING'):self.check()

    def test_forged_clipped_exact_negative_and_wrong_equations(self):
        self.s['q']=self.q['q']=[1.,-1e-30]
        with self.assertRaisesRegex(ValueError,'TRANSPOSE'):self.check()
        self.s['exact']['lambda_exact'][1]='-1/1000000000000000000000000000000'
        with self.assertRaisesRegex(ValueError,'NEGATIVE'):self.check()

    def test_rational_string_and_negative_lambda(self):
        for value in (0.,True,'NaN','1.0','1/0','1e-10'):
            self.s=exact_support();self.s['exact']['lambda_exact'][0]=value
            with self.subTest(value=value),self.assertRaises(ValueError):self.check()
        self.s=exact_support();self.s['exact']['lambda_exact'][1]='-1/99999999999999999999999999999999999999999999'
        with self.assertRaisesRegex(ValueError,'NEGATIVE'):self.check()

    def test_floor_rounding_nearest_up_is_not_accepted(self):
        value=F(1,3);weight=float(value)
        v.check_floor(value,weight,False)
        with self.assertRaises(ValueError):v.check_floor(value,math.nextafter(weight,math.inf),False)
        with self.assertRaises(ValueError):v.check_floor(value,math.nextafter(weight,-math.inf),False)

    def test_subnormal_positive_underflow_and_negative_zero(self):
        minimum=math.ulp(0.)
        v.check_floor(F(1,2**1075),0.,True)
        v.check_floor(F(minimum),minimum,False)
        for value,weight,flag in [(F(1,2**1075),0.,False),(F(0),0.,True),(F(0),-0.,False),(F(1,2**1075),-0.,True),(F(0),0.,1)]:
            with self.subTest(value=value,weight=weight,flag=flag),self.assertRaises(ValueError):v.check_floor(value,weight,flag)

    def test_finite_max_and_overflow(self):
        v.check_floor(F(v.MAX_FLOAT),v.MAX_FLOAT,False)
        with self.assertRaises(ValueError):v.check_floor(F(v.MAX_FLOAT)+1,v.MAX_FLOAT,False)
        with self.assertRaises(ValueError):v.check_floor(F(1),float('inf'),False)

    def test_nonrepresentable_and_underflow_certificate_uses_residual(self):
        self.p=dict(columns=2,a=[3.,0.,0.,1.],b=[1.5,1.]);self.s.update(rows=[0,1],raw_rows=[0,1],raw_primal=[.5,1.],primal=[.5,1.],weights=[float(F(1,3)),0.],bound=math.nextafter(.5,math.inf))
        self.s['exact'].update(rows=[0,1],lambda_exact=['1/3','0'],weights=self.s['weights'],bound=self.s['bound'])
        report=self.check(('1/2','1'));self.assertTrue(report['pass_math']);self.assertNotEqual(report['residual_exact'][0],'0')
        minimum=math.ulp(0.);self.p['a'][0]=2.;self.p['b'][0]=1.;self.q['q']=self.s['q']=[minimum,0.]
        self.s.update(weights=[0.,0.],bound=minimum);self.s['exact'].update(lambda_exact=['1/'+str(2**1075),'0'],weights=[0.,0.],positive_underflow=[True,False],bound=minimum)
        self.assertTrue(self.check(('1/2','1'))['pass_math'])

    def test_actual_rows_numeric_point_bound_and_weights_are_bound(self):
        for change in ('rows','point','weight','bound','negativeweight','nonfinite'):
            self.s=exact_support()
            if change=='rows':self.s['exact']['rows']=[0,4]
            elif change=='point':self.s['primal']=[0.,0.]
            elif change=='weight':self.s['weights']=[.9,0.]
            elif change=='bound':self.s['exact']['bound']=.6
            elif change=='negativeweight':self.s['exact']['weights'][0]=-1e-300
            else:self.s['exact']['weights'][0]=float('nan')
            with self.subTest(change=change),self.assertRaises(ValueError):self.check()

    def test_uniform_entry_requires_numeric_optimum_and_full_numeric_point(self):
        for change in ('stop','nonfinite','violation','not_attempted','legacy','zero'):
            self.s=exact_support();self.q=dict(id=0,q=[1.,0.])
            if change=='stop':self.s['discovery']['stop']=2
            elif change=='nonfinite':self.s['raw_primal']=['NaN',0.]
            elif change=='violation':self.s['raw_primal']=[.6,0.]
            elif change=='not_attempted':self.s['exact']=no_exact()
            elif change=='legacy':self.s['accepted_source']='DISCOVERY_BASIS'
            else:self.s['q']=self.q['q']=[0.,0.]
            with self.subTest(change=change),self.assertRaises(ValueError):self.check()

    def test_singular_basis_cannot_be_called_success(self):
        self.p=dict(columns=2,a=[1.,0.,1.,0.],b=[.5,.5]);self.s['rows']=self.s['raw_rows']=self.s['exact']['rows']=[0,1]
        with self.assertRaisesRegex(ValueError,'SINGULAR'):self.check()

    def test_failure_fallback_retains_negative_exact_and_negative_raw(self):
        self.s['exact'].update(valid=False,reason='NEGATIVE_EXACT',lambda_exact=['1','-1/1099511627776'],weights=[],positive_underflow=[],bound=None)
        self.s.update(accepted_source='GUARD_BACKEND',guard_backend_attempted=True,guard_backend=raw([.5,0.],[1.]),rows=[0],weights=[1.])
        self.q['q']=self.s['q']=[1.,-2.**-40]
        self.s['bound']=.5+2.**-40
        self.s['raw_lambda'][1]=-1e-30
        self.assertTrue(self.check()['pass_math'])
        self.s['discovery'].update(backend_attempted=True,backend=raw([.5,0.],[1.]))
        with self.assertRaisesRegex(ValueError,'SECOND_BACKEND'):self.check()

    def test_zero_and_failed_unqualified_exact_are_not_claimed(self):
        self.q['q']=self.s['q']=[0.,0.];self.s.update(accepted_source='ZERO_DIRECTION',exact=no_exact(),rows=[],weights=[],raw_rows=[],raw_lambda=[],raw_primal=[],primal=[],bound=0.)
        self.assertTrue(self.check(('0','0'))['pass_math'])
        self.s['exact']['valid']=True
        with self.assertRaises(ValueError):self.check(('0','0'))

    def test_timeout_underbound_and_infeasible_lower(self):
        self.s['timed_out']=True
        with self.assertRaises(ValueError):self.check()
        self.s=exact_support();self.s['bound']=self.s['exact']['bound']=.49
        with self.assertRaises(ValueError):self.check()
        self.s=exact_support()
        with self.assertRaises(ValueError):self.check(('1','0'))


class ScreenChecks(unittest.TestCase):
    def fixture(self):
        inputs,outputs,lowers,artifacts=fixtures.StreamChecks().fixture()
        for _,_,result in outputs:
            if result['record']=='joint_result':
                result['proof_schema']=v.SCHEMA
                for support in result['supports']:
                    support.update(reason='EXACT_BASIS_CONSTRUCTION',accepted_source='EXACT_BASIS_CONSTRUCTION',exact=copy.deepcopy(exact_support()['exact']))
            elif result['record']=='joint_summary':result['proof_schema']=v.SCHEMA
        return inputs,outputs,lowers,artifacts

    def test_complete_screen_and_lower_pending(self):
        inputs,outputs,lowers,artifacts=self.fixture()
        self.assertTrue(v.check_screen(inputs,outputs,lowers,artifacts)['pass_math'])
        report=v.check_screen(inputs,outputs,{},artifacts)
        self.assertFalse(report['pass_math']);self.assertEqual(report['lower_pending'],120)

    def test_broken_exact_proof_preserves_all_120_reports(self):
        inputs,outputs,lowers,artifacts=self.fixture();outputs[0][2]['supports'][0]['exact']['lambda_exact'][0]='2'
        report=v.check_screen(inputs,outputs,lowers,artifacts)
        self.assertFalse(report['pass_math']);self.assertEqual(report['queries_checked'],120);self.assertEqual(report['tightness_pass'],119)

    def test_schema_identity_order_clock_and_missing_query(self):
        for change in('schema','summary','query','model','order','clock','missing'):
            inputs,outputs,lowers,artifacts=self.fixture()
            if change=='schema':outputs[0][2]['proof_schema']='v1'
            elif change=='summary':outputs[-1][2]['proof_schema']='v1'
            elif change=='query':inputs[0][2]['queries'][0]['q']=[2.,0.]
            elif change=='model':inputs[0][2]['rhs_revision']=1
            elif change=='order':outputs[1][2]['id']=1
            elif change=='clock':outputs[0][2]['math_s']=1.
            else:outputs[0][2]['supports'].pop()
            try:report=v.check_screen(inputs,outputs,lowers,artifacts)
            except ValueError:continue
            with self.subTest(change=change):self.assertFalse(report['pass_math'])

    def test_cli_existing_output_is_rejected_without_changing_original(self):
        with tempfile.TemporaryDirectory()as directory:
            d=Path(directory);output=d/'existing.json';original=b'original retained evidence\n';output.write_bytes(original)
            with self.assertRaises(FileExistsError):
                v.main(['--inputs',str(d/'missing_input'),'--raw',str(d/'missing_raw'),'--output',str(output)])
            self.assertEqual(output.read_bytes(),original)

    def test_cli_missing_lower_and_bad_certificate_write_failure(self):
        for bad in(False,True):
            inputs,outputs,lowers,artifacts=self.fixture()
            with tempfile.TemporaryDirectory()as directory:
                d=Path(directory);inp,raw_path,lower,out=(d/name for name in('input.jsonl','raw.jsonl','lower.json','report.json'))
                inp.write_text(''.join(json.dumps(x[2])+'\n'for x in inputs))
                for i,(_,digest,_)in enumerate(list(v.old.records(inp))[:-1]):outputs[2*i][2]['case_sha256']=digest
                if bad:outputs[0][2]['supports'][0]['exact']['weights'][0]=2.
                raw_path.write_text(''.join(json.dumps(x[2])+'\n'for x in outputs));lower.write_text(json.dumps({'witnesses':list(lowers.values())}))
                argv=['--inputs',str(inp),'--raw',str(raw_path),'--output',str(out)]
                if bad:argv+=['--lower-witnesses',str(lower)]
                with patch.object(v,'load_193_artifacts',return_value=artifacts),patch.object(v,'SCREEN_SHA',v.old.file_sha256(inp)),patch.object(v,'LOWER_SHA',v.old.file_sha256(lower)):
                    status=v.main(argv)
                report=json.loads(out.read_text());self.assertEqual(status,1);self.assertFalse(report['pass_math']);self.assertTrue(report['inputs_unchanged'])
                self.assertEqual(report['tightness_pass'],119 if bad else 0)
                self.assertEqual(report['lower_pending'],0 if bad else 120)


if __name__=='__main__':unittest.main()
