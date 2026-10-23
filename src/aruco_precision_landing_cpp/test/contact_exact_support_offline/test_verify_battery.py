"""Pure synthetic fixed-bank and qualification tests; no native, QR or LP call."""
import copy
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import verify_battery as v
import test_verify_exact as exact_fixtures
import test_verify_joint as old_fixtures


def case_fixture():
    inputs,outputs,_,_=exact_fixtures.ScreenChecks().fixture()
    case=copy.deepcopy(inputs[0][2]);result=copy.deepcopy(outputs[0][2])
    case.update(kind='state_100',frame_id=100,samples=93)
    result.update(kind='state_100',frame_id=100,samples=93)
    return case,inputs[0][1],result


def identity_fixture():
    return dict(pass_identity=True,query_direction_identity_pass=True,inputs_unchanged=True,
        battery_sha256=v.BATTERY_SHA,case_count=2182,phase_cases=1088,support_queries=15340,
        frames=194,final_models=275,inferred_contracts=24,case_sha256=['0'*64]*2182,
        inputs_sha256_before={},inputs_sha256_after={})


class LowerBankChecks(unittest.TestCase):
    def setUp(self):
        self.p=dict(columns=2,a=[1.,0.],b=[.5]);self.support=exact_fixtures.exact_support()

    def test_actual_faces_are_solved_independently_not_numeric_point(self):
        self.support['raw_primal']=[.123,.456];self.support['primal']=[.123,.456]
        bank,diagnostics,rows,bounds=v.actual_basis_bank(self.p,[self.support])
        self.assertEqual(bank[0]['point'],[F(1,2),F(1)])
        self.assertNotEqual(bank[0]['point'],list(map(F,self.support['raw_primal'])))
        self.assertTrue(v.feasible(rows,bounds,bank[0]['point']))
        self.assertTrue(diagnostics[0]['feasible'])

    def test_same_actual_face_set_is_solved_once_and_all_attempts_recorded(self):
        other=copy.deepcopy(self.support);other['raw_rows'].reverse()
        with patch.object(v,'solve',wraps=v.solve)as solver:
            bank,diagnostics,_,_=v.actual_basis_bank(self.p,[self.support,other])
        self.assertEqual(solver.call_count,1);self.assertEqual(len(bank),1)
        self.assertEqual(len(diagnostics),2);self.assertTrue(diagnostics[1]['reused_actual_basis'])

    def test_singular_infeasible_and_bad_rows_stay_rejected(self):
        singular=dict(columns=2,a=[1.,0.,1.,0.],b=[.5,.5])
        bad=copy.deepcopy(self.support);bad['raw_rows']=[0,1]
        bank,diags,_,_=v.actual_basis_bank(singular,[bad])
        self.assertFalse(bank);self.assertEqual(diags[0]['reason'],'SINGULAR_ACTUAL_BASIS')
        empty=dict(columns=2,a=[1.,0.,-1.,0.],b=[.5,-.6]);bad['raw_rows']=[0,4]
        bank,diags,_,_=v.actual_basis_bank(empty,[bad])
        self.assertFalse(bank);self.assertIn('OUTSIDE',diags[0]['reason'])
        for ids in([0,True],[0,2**40],[0,0],[],[0]):
            bad['raw_rows']=ids;bank,diags,_,_=v.actual_basis_bank(self.p,[bad])
            with self.subTest(ids=ids):self.assertFalse(bank);self.assertFalse(diags[0]['feasible'])

    def test_finite_same_case_max_uses_q_and_never_new_bound(self):
        p=dict(columns=2,a=[],b=[])
        first={'raw_rows':[0,2],'bound':-1000.};second={'raw_rows':[1,3],'bound':1000.}
        bank,_,rows,bounds=v.actual_basis_bank(p,[first,second])
        case={'kind':'state_100','problem':p};query={'q':[-1.,0.],'context':{'kind':'current'}}
        lower=v.independent_lower(case,query,bank,rows,bounds,{}, {})
        self.assertEqual(lower['lower_exact'],'1');self.assertEqual(lower['source']['source_query_index'],1)
        self.assertEqual(lower['point_exact'],['-1','-1'])

    def test_zero_requires_an_actual_feasible_point_and_never_fake_zero(self):
        bank,_,rows,bounds=v.actual_basis_bank(self.p,[{'raw_rows':[]}])
        case={'kind':'state_100','problem':self.p};query={'q':[0.,0.],'context':{'kind':'current'}}
        self.assertIsNone(v.independent_lower(case,query,bank,rows,bounds,{}, {}))
        bank,_,rows,bounds=v.actual_basis_bank(self.p,[self.support])
        lower=v.independent_lower(case,query,bank,rows,bounds,{}, {})
        self.assertEqual(lower['lower_exact'],'0');self.assertEqual(lower['point_exact'],['1/2','1'])

    def test_legacy_endpoint_requires_actual_context_q_and_full_feasibility(self):
        case=dict(kind='state_193',model_index=107,problem=self.p,key=[0,4,0,27],rhs_revision=72,
                  samples=171,frame_id=193,spec={'reference':1000.},origin=1009.65,current_time=1009.65)
        query={'q':[1.,0.],'context':dict(kind='future',sign=1,tau=.13)}
        item=dict(model={k:case[k]for k in('key','rhs_revision','samples','frame_id','spec')},q=[1.,0.],
                  point_exact=['1/2','0'],lower_exact='1/2',source={'kind':'FROZEN_193_ENDPOINT'})
        rows,bounds=v.old.augmented(self.p)
        self.assertEqual(v.independent_lower(case,query,[],rows,bounds,{(107,1,.13):item},{})['lower_exact'],'1/2')
        for change in('q','revision','infeasible','lower'):
            bad=copy.deepcopy(item)
            if change=='q':bad['q']=[2.,0.]
            elif change=='revision':bad['model']['rhs_revision']=71
            elif change=='infeasible':bad['point_exact']=['3/4','0']
            else:bad['lower_exact']='1/3'
            with self.subTest(change=change),self.assertRaises(ValueError):
                v.independent_lower(case,query,[],rows,bounds,{(107,1,.13):bad},{})


class CaseChecks(unittest.TestCase):
    def test_case_all_supports_get_independently_solved_lowers(self):
        case,digest,result=case_fixture()
        report=v.check_case(case,digest,result,{})
        self.assertTrue(report['pass_math']);self.assertEqual(len(report['supports']),20)
        self.assertEqual(report['lower_bank'][0]['point_exact'],['1/2','1'])
        self.assertTrue(all(p['lower_source']['kind']=='ACTUAL_BASIS_FRACTION_VERTEX'for p in report['supports']))

    def test_invalid_certificate_keeps_other_nineteen(self):
        case,digest,result=case_fixture();result['supports'][0]['exact']['lambda_exact'][0]='2'
        report=v.check_case(case,digest,result,{})
        self.assertFalse(report['pass_math']);self.assertEqual(sum(p['pass_math']for p in report['supports']),19)

    def test_failed_native_reason_not_overwritten_by_available_lower(self):
        case,digest,result=case_fixture()
        s=result['supports'][0];s.update(valid=False,accepted_source='NONE',bound=None,reason='ACTUAL_BACKEND_FAILED')
        s['exact'].update(valid=False,bound=None,reason='ALLOCATION_FAILURE',weights=[],positive_underflow=[])
        report=v.check_case(case,digest,result,{})
        self.assertEqual(report['supports'][0]['reason'],'ACTUAL_BACKEND_FAILED')
        self.assertFalse(report['supports'][0]['pass_math'])

    def test_strict_phase_fraction_nonempty_and_unknown(self):
        case,digest,result=case_fixture();case['kind']=result['kind']='bootstrap_base';case['queries']=[];result['supports']=[]
        result['phase']=old_fixtures.phase()
        self.assertTrue(v.check_case(case,digest,result,{})['phase']['ls_direct'])
        result['phase']['point']=[.6,0.]
        self.assertFalse(v.check_case(case,digest,result,{})['pass_math'])
        result['phase']=old_fixtures.phase();result['phase'].update(state=0,point=[],ls_certified=False,reason='UNKNOWN')
        self.assertFalse(v.check_case(case,digest,result,{})['pass_math'])

    def test_schema_version_missing_support_and_output_scope_rejected(self):
        for change in('schema','version','missing','adopt'):
            case,digest,result=case_fixture()
            if change=='schema':result['proof_schema']='old'
            elif change=='version':result['rhs_revision']=1
            elif change=='missing':result['supports'].pop()
            else:result['adoptable']=True
            with self.subTest(change=change),self.assertRaises(ValueError):v.check_case(case,digest,result,{})


class IdentityAndIOChecks(unittest.TestCase):
    def test_complete_independent_history_is_required(self):
        report=identity_fixture();v.qualify_identity(report,v.BATTERY_SHA)
        for change in('history','direction','sha','cases','phase','queries','frames','models','inferred','changed','literal'):
            report=identity_fixture()
            if change=='history':report['pass_identity']=False
            elif change=='direction':report['query_direction_identity_pass']=False
            elif change=='sha':report['battery_sha256']='wrong'
            elif change=='cases':report['case_count']=2181
            elif change=='phase':report['phase_cases']=1087
            elif change=='queries':report['support_queries']=15339
            elif change=='frames':report['frames']=193
            elif change=='models':report['final_models']=274
            elif change=='inferred':report['inferred_contracts']=23
            elif change=='changed':report['inputs_sha256_after']={'a':'changed'}
            else:report['case_sha256'].pop()
            with self.subTest(change=change),self.assertRaises(ValueError):v.qualify_identity(report,v.BATTERY_SHA)

    def test_cli_no_identity_success_refuses_before_legacy_or_math(self):
        with tempfile.TemporaryDirectory()as directory:
            d=Path(directory);inp=d/'inputs';raw=d/'raw';identity=d/'identity';output=d/'report'
            inp.write_text('unexecuted input\n');raw.write_text('no producer ran\n')
            report=identity_fixture();report['pass_identity']=False;identity.write_text(json.dumps(report))
            sha=v.old.file_sha256(inp);report['battery_sha256']=sha;identity.write_text(json.dumps(report))
            with patch.object(v,'BATTERY_SHA',sha),patch.object(v,'frozen_endpoints')as legacy,patch.object(v,'verify')as maths:
                status=v.main(['--inputs',str(inp),'--raw',str(raw),'--identity-report',str(identity),
                               '--identity-sha256',v.old.file_sha256(identity),'--output',str(output)])
            legacy.assert_not_called();maths.assert_not_called();self.assertEqual(status,1)
            saved=json.loads(output.read_text());self.assertFalse(saved['pass_math']);self.assertIn('UNQUALIFIED',saved['reason'])

    def test_existing_output_is_not_overwritten(self):
        with tempfile.TemporaryDirectory()as directory:
            d=Path(directory);output=d/'report';data=b'previous evidence\n';output.write_bytes(data)
            with self.assertRaises(FileExistsError):
                v.main(['--inputs',str(d/'missing'),'--raw',str(d/'missingraw'),'--identity-report',str(d/'missingid'),
                        '--identity-sha256','0'*64,'--output',str(output)])
            self.assertEqual(output.read_bytes(),data)

    def test_fixed_aggregation_ls_boundary_and_honest_control_zero(self):
        # Fixed-size synthetic aggregation only; no claim of physical case identity.
        def run(mode,ls_count):
            with tempfile.TemporaryDirectory()as directory:
                d=Path(directory);input_path=d/'input';raw_path=d/'raw';digests=[]
                template_case,_,template_result=case_fixture();identifier=0;phase_index=0
                with input_path.open('w')as inp,raw_path.open('w')as out:
                    for kind,count in v.COUNTS.items():
                        for offset in range(count):
                            case=copy.deepcopy(template_case);result=copy.deepcopy(template_result)
                            number=20 if kind.startswith('state_')else 4 if kind.startswith('precontract_')or(kind=='bootstrap_base'and offset<541)else 0
                            case.update(id=identifier,kind=kind,frame_id=193 if kind.endswith('193')else 100)
                            case['queries']=case['queries'][:number]
                            for query in case['queries']:query['context']['kind']='current'
                            literal=json.dumps(case,separators=(',',':'));digest=hashlib.sha256(literal.encode()).hexdigest();digests.append(digest)
                            inp.write(literal+'\n')
                            result.update(id=identifier,kind=kind,frame_id=case['frame_id'],case_sha256=digest)
                            result['supports']=result['supports'][:number]
                            if kind.startswith('bootstrap_'):
                                phase=old_fixtures.phase()
                                if phase_index>=ls_count:
                                    phase.update(ls_certified=False,backend_attempted=True,backend=old_fixtures.raw([0.,0.,0.],[0.]))
                                phase_index+=1;result['phase']=phase
                            result['mode']=mode
                            out.write(json.dumps(result)+'\n')
                            out.write(json.dumps(dict(record='joint_case_timing',id=identifier,case_through_result_flush_s=0.,H_s=0,adoptable=False))+'\n')
                            identifier+=1
                    inp.write(json.dumps(dict(record='battery_preparation_summary',cases=2182,phase_cases=1088,queries=15340,kinds=v.COUNTS))+'\n')
                    summary=dict(record='joint_summary',proof_schema=v.exact.SCHEMA,mode=mode,scope='battery',cases=2182,queries=15340,phase_cases=1088,
                        accepted_supports=15340,phase_nonempty=1088,phase_empty=0,phase_unknown=0,ls_certified=ls_count,
                        cold100_math_s=0.,frame193_math_s=0.,process_through_before_summary_s=0.,H_s=0,source_gate_pass=False,full_offline_goal_pass=False,adoptable=False)
                    out.write(json.dumps(summary)+'\n')
                return v.verify(input_path,raw_path,dict(case_sha256=digests),{})
        rejected=run('joint',979)
        self.assertFalse(rejected['pass_math']);self.assertEqual(rejected['tightness_pass'],15340)
        self.assertEqual(rejected['strict_LS_nonempty'],979)
        passed=run('joint',980)
        self.assertTrue(passed['pass_math']);self.assertEqual(passed['cases_checked'],2182)
        control=run('control',0)
        self.assertTrue(control['pass_math']);self.assertFalse(control['LS_joint_gate_applicable'])
        self.assertFalse(control['LS_joint_gate_pass']);self.assertEqual(control['strict_LS_nonempty'],0)

    def test_truncated_battery_cannot_be_qualified(self):
        with tempfile.TemporaryDirectory()as directory:
            d=Path(directory);(d/'input').write_text('');(d/'raw').write_text('')
            with self.assertRaises(StopIteration):v.verify(d/'input',d/'raw',identity_fixture(),{})


if __name__=='__main__':unittest.main()
