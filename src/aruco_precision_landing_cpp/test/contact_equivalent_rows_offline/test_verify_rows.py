"""Synthetic-only independent replay, fixed gates and exclusive evidence output."""
import copy
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import verify_rows as v


def problem(n=2,keys=(0.,1.,2.),bounds=(0.,1.,0.)):
    a=[];b=[]
    for key,bound in zip(keys,bounds):
        row=[1.,float(key)]+[0.]*(n-2);a+=row+[-x for x in row];b+=[float(bound)]*2
    return dict(columns=n,a=a,b=b)


def scoped(record):
    return dict(record,proof_schema=v.SCHEMA,H_s=0,adoptable=False,source_gate_pass=False,full_offline_goal_pass=False)


def case_fixture(index=0,kind='state_100',nq=20):
    p=problem();case=dict(record='joint_case',id=index,problem=p,spec={'scale':[1.,1.]},row_count=len(p['b']),
        matrix_sha256=v.matrix_sha256(p),key=[0,0,0,index],kind=kind,frame_id=193 if kind.endswith('193')else 100,
        rhs_revision=0,samples=3,origin=1009.65,current_time=1009.65,model_reference=1000.,
        queries=[dict(id=i,context={'kind':'coefficient'if kind.startswith(('bootstrap','precontract'))else'current'})for i in range(nq)])
    literal=json.dumps(case,separators=(',',':'));digest=hashlib.sha256(literal.encode()).hexdigest()
    result=scoped(dict(record='equivalent_row_result',id=index,case_sha256=digest,**v.replay(p,1.),
        construction_s=0.,parse_s=0.,validation_s=0.,original_rows=case['row_count'],query_count=nq,
        phase=kind.startswith('bootstrap'),**{k:copy.deepcopy(case[k])for k in('matrix_sha256','key','kind','frame_id','rhs_revision','samples','origin','current_time','model_reference')}))
    return case,digest,result,literal


class ReplayChecks(unittest.TestCase):
    def test_nextafter_matches_literal_zero_and_exact_enclosure(self):
        tiny=math.ulp(0.)
        self.assertEqual(v.add([0.,0.],[0.,0.]),[-tiny,tiny])
        self.assertEqual(v.multiply([0.,0.],[1.,1.]),[-tiny,tiny])
        value=v.subtract(v.multiply([.5,.5],[.1,.1]),[.2,.2]);target=F(.5)*F(.1)-F(.2)
        self.assertLessEqual(F(value[0]),target);self.assertGreaterEqual(F(value[1]),target)

    def test_real_residual_norm_need_not_be_inside_D_lower_endpoint(self):
        p=problem(7);result=v.replay(p,1.);node=result['attempts'][0]
        self.assertTrue(node['accepted']);self.assertEqual(node['theta'],.5);self.assertEqual(node['beta'],.5)
        self.assertGreater(node['defect'][0],0.)
        self.assertEqual(v.exact_node(*v.matrix(p),node),F(1))
        self.assertTrue(v.check_graph(p,1.,result)['pass_math'])

    def test_true_exact_implication_without_fixed_interval_acceptance_stays_retained(self):
        p=problem(7,bounds=(0.,0.,0.));result=v.replay(p,1.)
        self.assertEqual(result['retained'],list(range(6)))
        self.assertTrue(all(n['reason']=='NOT_IMPLIED'and n['upper'][1]>0 for n in result['attempts']))
        bad=copy.deepcopy(result);bad['attempts'][0].update(accepted=True,reason='IMPLIED',pop_order=1)
        with self.assertRaises(ValueError):v.check_graph(p,1.,bad)

    def test_multiple_pops_topology_and_linear_bound(self):
        p=problem(keys=range(8),bounds=[0.]+[1.]*6+[0.]);result=v.replay(p,1.)
        report=v.check_graph(p,1.,result)
        self.assertEqual(result['retained'],[0,1,14,15]);self.assertEqual(report['removed_count'],12)
        self.assertLessEqual(len(result['attempts']),4*8-8)
        self.assertEqual([x['pop_order']for x in result['attempts']if x['accepted']],list(range(1,13)))
        self.assertTrue(any(n[d]in{z['i']for z in result['attempts']if z['accepted']}for n in result['attempts']for d in('j','k')))

    def test_nonoverlapping_pairs_shared_key_mismatch_and_odd_tail(self):
        p=problem(keys=(0.,0.,1.),bounds=(0.,1.,0.));p['a']+=[2.,99.];p['b']+=[10.]
        result=v.replay(p,1.);self.assertEqual([x['positive']for x in result['pairs']],[0,4]);self.assertIn(6,result['retained'])
        p=problem();p['a'][3]=1.
        self.assertEqual([x['positive']for x in v.replay(p,1.)['pairs']],[2,4])
        p=problem();p['a'][3]=0.
        self.assertEqual(len(v.replay(p,1.)['pairs']),3)

    def test_zero_and_one_weights_still_run_every_zero_column(self):
        for keys,theta in [((-1e308,0.,math.ulp(0.)),0.),((0.,math.ulp(0.),1.),1.)]:
            p=problem(7,keys=keys);result=v.replay(p,1.)
            for node in result['attempts']:
                self.assertEqual(node['theta'],theta);self.assertEqual(len(node['residual']),7)
                self.assertEqual(F(node['theta'])+F(node['beta']),1)
            self.assertTrue(v.check_graph(p,1.,result)['pass_math'])
        node=v.replay(problem(7),1.)['attempts'][0];node['residual'].pop()
        with self.assertRaises(ValueError):v.exact_node(*v.matrix(problem(7)),node)

    def test_quantization_floor_and_phase_sum_counterexample(self):
        theta,beta=v.weights(0.,1.,3.)
        self.assertEqual(theta,math.ldexp(math.floor(math.ldexp(2./3.,52)),-52))
        self.assertEqual(F(theta)+F(beta),1)
        p=problem();node=v.replay(p,1.)['attempts'][0];node['theta']=node['beta']=1.
        with self.assertRaisesRegex(ValueError,'UNIT_SUM'):v.exact_node(*v.matrix(p),node)
        self.assertEqual(max(1.,1.,1.5),1.5);self.assertEqual(max(1.,1.),1.)

    def test_weight_overflow_has_no_partial_certificate(self):
        result=v.replay(problem(keys=(-1e308,0.,1e308)),1.)
        for node in result['attempts']:
            self.assertEqual(node['reason'],'WEIGHT_FAILURE');self.assertIsNone(node['theta']);self.assertIsNone(node['beta'])
            self.assertFalse(node['weights_valid']);self.assertEqual(node['residual'],[]);self.assertEqual(node['defect'],[0.,0.]);self.assertIsNone(node['upper'])

    def test_interval_failure_preserves_R_before_D_overflow(self):
        p=problem(7);p['a'][2*7+2]=p['a'][2*7+3]=1e308;p['a'][3*7+2]=p['a'][3*7+3]=-1e308
        result=v.replay(p,1.);node=result['attempts'][0]
        self.assertEqual(node['reason'],'INTERVAL_FAILURE');self.assertEqual(len(node['residual']),4)
        self.assertTrue(node['weights_valid']);self.assertFalse(node['has_bound']);self.assertIsNone(node['upper'])
        self.assertTrue(math.isfinite(node['defect'][1]));self.assertGreater(node['defect'][1],1e307)
        self.assertTrue(v.check_graph(p,1.,result)['pass_math'])

    def test_nonfinite_shape_boolean_and_resource_bound_rejected(self):
        for change in('n','nfloat','nbool','a','b','shape','limit','scale'):
            p=problem();scale=1.
            if change=='n':p['columns']=3
            elif change=='nfloat':p['columns']=2.
            elif change=='nbool':p['columns']=True
            elif change=='a':p['a'][0]=float('nan')
            elif change=='b':p['b'][0]=float('inf')
            elif change=='shape':p['a'].pop()
            elif change=='limit':p['a']=[0.]*(2063*2);p['b']=[0.]*2063
            else:scale=True
            with self.subTest(change=change),self.assertRaises(ValueError):v.replay(p,scale)

    def test_every_attempt_field_and_original_RHS_are_bound(self):
        for change in('theta','negative','residual','D','T','id','pop','missing','extra','retained','failure'):
            p=problem();result=v.replay(p,1.);node=result['attempts'][0]
            if change=='theta':node['theta']=math.nextafter(node['theta'],0.)
            elif change=='negative':node['beta']=-1e-30
            elif change=='residual':node['residual'][0][1]=0.
            elif change=='D':node['defect']=[0.,0.]
            elif change=='T':node['upper']=[0.,0.]
            elif change=='id':node['j']=node['i']
            elif change=='pop':node['pop_order']=99
            elif change=='missing':result['attempts'].pop()
            elif change=='extra':result['attempts'].append(copy.deepcopy(node))
            elif change=='retained':result['retained'].append(2)
            else:p['b'][2]=-1.
            with self.subTest(change=change),self.assertRaises(ValueError):v.check_graph(p,1.,result)

    def test_case_original_matrix_literal_context_and_scope(self):
        case,digest,result,_=case_fixture();self.assertTrue(v.check_case(case,digest,result)['pass_math'])
        for change in('matrix','literal','version','framebool','keybool','schema','scope','count'):
            c,d,r,_=case_fixture()
            if change=='matrix':c['problem']['b'][0]+=1.
            elif change=='literal':d='x'*64
            elif change=='version':r['rhs_revision']=1
            elif change=='framebool':r['frame_id']=True
            elif change=='keybool':r['key'][0]=False
            elif change=='schema':r['proof_schema']='other'
            elif change=='scope':r['adoptable']=True
            else:r['original_rows']=True
            with self.subTest(change=change),self.assertRaises(ValueError):v.check_case(c,d,r)


class GatesAndIO(unittest.TestCase):
    def test_integer_frame_kind_and_nextafter_time_boundaries(self):
        frame={100:dict(W=100,W_prime=20,construction_s=.02),193:dict(W=100,W_prime=20,construction_s=.01)}
        kinds={k:dict(rows=100,retained_rows=50)for k in v.COUNTS}
        self.assertTrue(v.engineering_gates(frame,kinds)['engineering_pass'])
        for change in('frame','kind','clock','bool'):
            f=copy.deepcopy(frame);k=copy.deepcopy(kinds)
            if change=='frame':f[100]['W_prime']=21
            elif change=='kind':k['bootstrap_refined']['retained_rows']=51
            elif change=='clock':f[193]['construction_s']=math.nextafter(.01,math.inf)
            else:f[100]['W']=True
            if change=='bool':
                with self.assertRaises(ValueError):v.engineering_gates(f,k)
            else:self.assertFalse(v.engineering_gates(f,k)['engineering_pass'])

    def test_cli_engineering_failure_preserves_math_pass_and_exit1(self):
        with tempfile.TemporaryDirectory()as td:
            root=Path(td);(root/'build/contact_equivalent_rows_20261023').mkdir(parents=True)
            protocol=root/'build/contact_equivalent_rows_20261023/protocol_before_implementation.json';protocol.write_text('{"source_sha256":{}}')
            inputp=root/'input';raw=root/'raw';identity=root/'identity';output=root/'report'
            inputp.write_text('synthetic');raw.write_text('synthetic');identity.write_text('{"inputs_sha256_after":{}}')
            original=v.file_sha256
            def digest(path):
                return {inputp:v.BATTERY_SHA,identity:v.IDENTITY_SHA,protocol:v.PROTOCOL_SHA}.get(path,original(path))
            for math_pass in(True,False):
                target=output.with_name('report_'+str(math_pass))
                report=dict(pass_math=math_pass,prefilter_pass=False,reason='SYNTHETIC_GATE_FAILURE')
                with patch.object(v,'ROOT',root),patch.object(v,'file_sha256',side_effect=digest),patch.object(v,'qualify_identity'),patch.object(v,'verify',return_value=report):
                    code=v.main(['--inputs',str(inputp),'--raw',str(raw),'--identity-report',str(identity),'--output',str(target)])
                self.assertEqual(code,1);self.assertEqual(json.loads(target.read_text())['pass_math'],math_pass)
                before=target.read_bytes()
                with self.assertRaises(FileExistsError):v.main(['--inputs',str(inputp),'--raw',str(raw),'--identity-report',str(identity),'--output',str(target)])
                self.assertEqual(target.read_bytes(),before)

    def test_missing_input_still_records_failure_without_overwrite(self):
        with tempfile.TemporaryDirectory()as td:
            root=Path(td);out=root/'report'
            self.assertEqual(v.main(['--inputs',str(root/'missing'),'--raw',str(root/'missing2'),'--identity-report',str(root/'missing3'),'--output',str(out)]),1)
            report=json.loads(out.read_text());self.assertFalse(report['pass_math']);self.assertIn('error_type',report)


class CompleteSyntheticBattery(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.inputs=[];cls.raw=[];cls.identity={'case_sha256':[]}
        kinds={k:v.empty_stats()for k in v.COUNTS};frames={str(f):v.empty_stats()for f in(100,193)};families={}
        def tally(stats,full,kept,nq,phase):
            stats['cases']+=1;stats['original_rows']+=full;stats['retained_rows']+=kept
            stats['queries']+=nq;stats['phases']+=int(phase)
            stats['work']+=full*(nq+int(phase));stats['retained_work']+=kept*(nq+int(phase))
        for kind,count in v.COUNTS.items():
            for local in range(count):
                nq=0 if kind=='bootstrap_refined'or(kind=='bootstrap_base'and local<3)else(20 if kind.startswith('state_')else 4)
                index=len(cls.inputs);case,_,result,_=case_fixture(index,kind,nq)
                if kind.startswith('state_'):
                    for i,q in enumerate(case['queries']):q['context']['kind']='current'if i<6 else'future'
                literal=json.dumps(case,separators=(',',':'));digest=hashlib.sha256(literal.encode()).hexdigest();result['case_sha256']=digest
                cls.inputs.append((index+1,digest,case));cls.identity['case_sha256'].append(digest)
                cls.raw.append((2*index+1,'0'*64,result))
                cls.raw.append((2*index+2,'0'*64,scoped(dict(record='equivalent_row_case_timing',id=index,
                    through_result_flush_s=.001,encoding_through_result_flush_s=.0001))))
                full=case['row_count'];kept=len(result['retained']);phase=result['phase']
                tally(kinds[kind],full,kept,nq,phase);tally(frames[str(case['frame_id'])],full,kept,nq,phase)
                if phase:tally(families.setdefault('phase',v.empty_stats()),full,kept,0,True)
                for q in case['queries']:tally(families.setdefault(q['context']['kind'],v.empty_stats()),full,kept,1,False)
        cls.inputs.append((2183,'0'*64,dict(record='battery_preparation_summary',cases=2182,queries=15340,phase_cases=1088,kinds=v.COUNTS,
            H_s=0,full_offline_goal_pass=False,no_LP_or_QR_executed=True,source_gate_pass=False)))
        cls.raw.append((4365,'0'*64,scoped(dict(record='equivalent_row_summary',cases=2182,queries=15340,phase_cases=1088,
            input_sha256=v.BATTERY_SHA,identity_sha256=v.IDENTITY_SHA,kinds=kinds,frames=frames,families=families,
            per_kind_work_gate=False,per_frame_work_gate=False,construction_gate=True,prefilter_pass=False,
            process_through_before_summary_s=10.,LP_calls=0,QR_calls=0,NNLS_calls=0,GT_read=False))))

    def verify(self,inputs=None,raw=None):
        input_path=Path('synthetic_input');raw_path=Path('synthetic_output')
        source=self.inputs if inputs is None else inputs;output=self.raw if raw is None else raw
        with patch.object(v,'records',side_effect=lambda path:iter(source if path==input_path else output)):
            return v.verify(input_path,raw_path,self.identity)

    def test_all2182_cases1088_phases15340_queries_and_family_summary(self):
        report=self.verify()
        self.assertTrue(report['pass_math']);self.assertFalse(report['prefilter_pass'])
        self.assertEqual(report['cases_checked'],2182);self.assertEqual(report['phase_obligations_retained'],1088)
        self.assertEqual(report['support_obligations_retained'],15340)
        self.assertEqual(report['summary']['families']['phase']['phases'],1088)
        self.assertEqual(report['summary']['families']['coefficient']['queries'],4340)
        self.assertEqual(report['summary']['families']['current']['queries'],3300)
        self.assertEqual(report['summary']['families']['future']['queries'],7700)
        self.assertTrue(all(c['pass_math']for c in report['cases']))

    def test_truncated_extra_changed_summary_and_missing_timing_rejected(self):
        for change in('truncated','extra','work','gate','clock','timing','input','H_s','goal','LP','source','unknown','scope_missing','missing_goal','missing_LP','missing_source'):
            inputs=self.inputs[:];raw=self.raw[:]
            if change=='truncated':raw.pop()
            elif change=='extra':raw.append((4366,'0'*64,{}))
            elif change=='timing':raw.pop(1)
            elif change in('input','H_s','goal','LP','source','unknown','scope_missing','missing_goal','missing_LP','missing_source'):
                inputs[-1]=copy.deepcopy(inputs[-1]);prepared=inputs[-1][2]
                if change=='input':prepared['queries']-=1
                elif change=='H_s':prepared['H_s']=False
                elif change=='goal':prepared['full_offline_goal_pass']=True
                elif change=='LP':prepared['no_LP_or_QR_executed']=False
                elif change=='source':prepared['source_gate_pass']=True
                elif change=='unknown':prepared['unfrozen_extra']=True
                elif change=='missing_goal':del prepared['full_offline_goal_pass']
                elif change=='missing_LP':del prepared['no_LP_or_QR_executed']
                elif change=='missing_source':del prepared['source_gate_pass']
                else:del prepared['H_s']
            else:
                raw[-1]=copy.deepcopy(raw[-1]);summary=raw[-1][2]
                if change=='work':summary['families']['current']['retained_work']+=1
                elif change=='gate':summary['prefilter_pass']=True
                else:summary['process_through_before_summary_s']=0.
            with self.subTest(change=change),self.assertRaises((ValueError,KeyError,StopIteration)):
                self.verify(inputs,raw)


if __name__=='__main__':unittest.main()
