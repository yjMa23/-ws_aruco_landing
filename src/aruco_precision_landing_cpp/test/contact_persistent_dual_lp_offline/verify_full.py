"""Full original-row replay, exact independent lower banks and cost gate.

Imports only pure independent readers. No SciPy, native solver, producer or GT.
"""
import argparse
from collections import Counter
from fractions import Fraction as F
import json
import os
from pathlib import Path
import sys

import verify_core as core

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'contact_exact_support_offline'))
import verify_battery as bank_math

v=core.v
need=v.require
old=bank_math.old
ROOT=bank_math.ROOT
LEGACY_SHA='7edd58ac0dd4625a5e428a9d8385e22e6be45cbb7ac37661c7c72c635e46c472'
IDENTITY_SHA='d655a469377220d1be6176a26c4fa0d8ef57e1542197369386c01203da82f895'
OPTIONS=dict(presolve=False,maxiter=100,primal_feasibility_tolerance=1e-9,
             dual_feasibility_tolerance=1e-9,ipm_optimality_tolerance=1e-9)


def scope(record):
    need(type(record['H_s'])is int and record['H_s']==0,'H_SCOPE')
    for name in('adoptable','source_gate_pass','full_offline_goal_pass'):need(record[name]is False,'SCOPE:'+name)


class Lifecycle:
    """Independent lazy-column identities, including invalidation after failures."""
    def __init__(self):self.states={}

    def synchronize(self,case,update):
        p=case['problem'];n=p['columns'];m=len(p['b']);key=tuple(case['key']);previous=self.states.get(key)
        coordinates=core.fingerprint({k:x for k,x in case['spec'].items()if k!='amplitude'})
        prefix=(previous is not None and previous['ready']and previous['coordinates']==coordinates and
                previous['n']==n and m>=previous['m']and core.fingerprint(p['a'][:previous['m']*n])==previous['a'])
        operation=('APPEND'if m>previous['m']else'SAME_A')if prefix else'REBUILD'
        need(update['operation']==operation and type(update['appended_rows'])is int and update['appended_rows']==(m-previous['m']if prefix else 0),'TRANSACTION_LIFECYCLE')
        mappings=dict(support=None,phase=None)
        if prefix:
            for kind,mapping in previous['mappings'].items():
                if mapping is not None:mappings[kind]=[k if k<previous['m']else m+k-previous['m']for k in mapping]+list(range(previous['m'],m))
        state=dict(ready=True,n=n,m=m,a=core.fingerprint(p['a']),coordinates=coordinates,mappings=mappings)
        self.states[key]=state;return state

    def mapping(self,state,raw,phase):
        kind='phase'if phase else'support'
        if raw['native_called']is True and state['mappings'][kind]is None:state['mappings'][kind]=list(range(state['m']+2*state['n']))
        return state['mappings'][kind]or list(range(state['m']+2*state['n']))

    def after(self,state,raw):
        need(type(raw['valid'])is bool and type(raw['native_called'])is bool,'RESULT_FLAGS')
        if raw['valid']is False:state['ready']=False;state['mappings']=dict(support=None,phase=None)


def include_point(bank,seen,rows,bounds,n,point,source):
    need(type(point)is list and len(point)==n and all(type(x)is str for x in point),'INDEPENDENT_EXACT_POINT_SCHEMA')
    exact=list(map(F,point));key=tuple(exact)
    if key in seen:return
    need(bank_math.feasible(rows,bounds,exact),'INDEPENDENT_BANK_OUTSIDE_FULL_P')
    seen.add(key);bank.append(dict(point=exact,point_exact=point,method=source['kind'],source=source,rows=source.get('rows',[]),source_query_index=source.get('query_id',-1)))


def lower_bank(case,supports,legacy,additional,screen):
    need(legacy['case_id']==case['id']and legacy['kind']==case['kind']and legacy['matrix_sha256']==case['matrix_sha256'],'LEGACY_CASE_IDENTITY')
    bank,diagnostics,rows,bounds=bank_math.actual_basis_bank(case['problem'],[dict(raw_rows=s.get('basis_rows',[]))for s in supports])
    seen={tuple(x['point'])for x in bank};n=case['problem']['columns']
    for i,item in enumerate(legacy['lower_bank']):
        need(item['method']=='ACTUAL_BASIS_FRACTION_VERTEX','LEGACY_POINT_SOURCE')
        include_point(bank,seen,rows,bounds,n,item['point_exact'],dict(kind='FROZEN_LEGACY_BASIS',bank_index=i,rows=item['rows']))
    for witness in additional:
        query=case['queries'][witness['query_id']]
        need(witness['case_id']==case['id']and witness['matrix_sha256']==case['matrix_sha256'],'ADDITIONAL_LOWER_MODEL')
        v.same_tree(witness['q'],query['q'],'ADDITIONAL_LOWER_Q')
        point=list(map(F,witness['point_exact']));value=sum((v.fraction(q)*x for q,x in zip(query['q'],point)),F(0))
        need(value==F(witness['lower_exact']),'ADDITIONAL_LOWER_VALUE')
        include_point(bank,seen,rows,bounds,n,witness['point_exact'],dict(kind='FIXED_PRE_CANDIDATE_HIGHS',query_id=witness['query_id'],attempt_id=witness['source']['attempt_id']))
    if case['kind']=='state_193':
        for witness in screen.get(case['model_index'],[]):
            need(witness['matrix_sha256']==case['matrix_sha256'],'SCREEN_LOWER_MODEL')
            query=case['queries'][witness['query_id']];v.same_tree(witness['q'],query['q'],'SCREEN_LOWER_Q')
            include_point(bank,seen,rows,bounds,n,witness['point_exact'],dict(kind='FROZEN_SCREEN_LOWER',query_id=witness['query_id']))
    return bank,diagnostics,rows,bounds


def support_proof(case,query,raw,mapping,bank,rows,bounds,endpoints,cache):
    proof=core.check_proof(case['problem'],query['q'],raw,case['id'],mapping)
    if proof.get('zero'):return proof
    lower=bank_math.independent_lower(case,query,bank,rows,bounds,endpoints,cache)
    if lower is None:return proof
    value=F(lower['lower_exact']);upper=F(raw['certificate']['U'][1]);need(upper>=value,'INDEPENDENT_L_ABOVE_U')
    gap=upper-value;tolerance=F(1e-7)*max(F(1),abs(value))
    proof.update(tight=gap<=tolerance,lower_pending=False,lower_exact=str(value),gap_exact=str(gap),tolerance_exact=str(tolerance),lower_source=lower['source'])
    return proof


def verify(inputs,raw,identity,legacy_cases,additional,screen,endpoints,counts=bank_math.COUNTS):
    inputs=iter(inputs);raw=iter(raw);reports=[];life=Lifecycle();kinds=Counter();phases=Counter();times={100:[],193:[]}
    queries=0;accepted=0;native=0;proofs=[];phase_proofs=[]
    for index in range(identity['case_count']):
        _,digest,case=next(inputs);_,_,result=next(raw);_,_,timing=next(raw)
        need(case['record']=='joint_case'and type(case['id'])is int and case['id']==index and digest==identity['case_sha256'][index],'QUALIFIED_CASE_LITERAL')
        need(result['record']=='joint_result'and type(result['id'])is int and result['id']==index and result['proof_schema']=='persistent_dual_lp_v1'and result['case_sha256']==digest,'RESULT_IDENTITY')
        for name in('matrix_sha256','key','kind','frame_id','samples','rhs_revision'):v.same_tree(result[name],case[name],'RESULT_CONTEXT:'+name)
        scope(result);need(old.matrix_sha256(case['problem'])==case['matrix_sha256'],'COMPLETE_MATRIX_SHA')
        kinds[case['kind']]+=1;state=life.synchronize(case,result['update']);expected_phase=case['kind'].startswith('bootstrap_')
        need((result['phase']is not None)==expected_phase,'PHASE_COVERAGE');phase_report=None
        if expected_phase:
            phase=result['phase'];mapping=life.mapping(state,phase,True);native+=phase['native_called']is True
            try:
                phase_report=core.check_proof(case['problem'],[],phase,index,mapping,phase=True)
                phase_report['qualified']=phase_report['phase_state']!=0
            except Exception as error:phase_report=dict(certificate_pass=False,qualified=False,reason=str(error),error_type=type(error).__name__)
            phase_proofs.append(phase_report);life.after(state,phase)
            phases[phase['certificate']['state']if phase['valid']else 0]+=1
        need(type(result['supports'])is list and len(result['supports'])==len(case['queries']),'SUPPORT_COVERAGE')
        bank,diagnostics,rows,bounds=lower_bank(case,result['supports'],legacy_cases[index],additional.get(index,[]),screen)
        cache={tuple(x['point']):True for x in bank};support_reports=[]
        for k,(query,support)in enumerate(zip(case['queries'],result['supports'])):
            need(type(query['id'])is int and query['id']==k and type(support['query_id'])is int and support['query_id']==k,'QUERY_ORDER')
            v.same_tree(support['q'],query['q'],'QUERY_IDENTITY');mapping=life.mapping(state,support,False)
            try:proof=support_proof(case,query,support,mapping,bank,rows,bounds,endpoints,cache)
            except Exception as error:proof=dict(certificate_pass=False,tight=False,reason=str(error),error_type=type(error).__name__)
            proof['query_id']=k;support_reports.append(proof);proofs.append(proof)
            accepted+=support['valid']is True;native+=support['native_called']is True;queries+=1;life.after(state,support)
        elapsed=v.number(timing['case_through_result_flush_s']);math=v.number(result['math_s'])
        need(timing['record']=='joint_case_timing'and type(timing['id'])is int and timing['id']==index and type(timing['H_s'])is int and timing['H_s']==0 and timing['adoptable']is False,'CASE_TIMING_IDENTITY')
        need(0<=v.number(result['update']['total_s'])<=math<=elapsed and 0<=v.number(result['parse_and_validation_s'])<=elapsed,'CASE_TIME_COVERAGE')
        need(case['frame_id']in times,'FRAME_COVERAGE');times[case['frame_id']].append(math)
        reports.append(dict(case_id=index,kind=case['kind'],phase=phase_report,supports=support_reports,
            bank_points=len(bank),basis_diagnostics=diagnostics,pass_math=(phase_report is None or phase_report['qualified'])and all(p['certificate_pass']and p['tight']for p in support_reports)))
    _,_,prepared=next(inputs);need(next(inputs,None)is None,'TRAILING_INPUT')
    need(prepared==dict(record='battery_preparation_summary',cases=identity['case_count'],queries=identity['support_queries'],phase_cases=identity['phase_cases'],kinds=counts,
        H_s=0,source_gate_pass=False,full_offline_goal_pass=False,no_LP_or_QR_executed=True),'INPUT_SUMMARY')
    need(type(prepared['H_s'])is int and prepared['source_gate_pass']is False and prepared['full_offline_goal_pass']is False and
         prepared['no_LP_or_QR_executed']is True,'INPUT_PREPARATION_SCOPE')
    need(dict(kinds)==counts and queries==identity['support_queries']and len(phase_proofs)==identity['phase_cases'],'FULL_COVERAGE')
    _,_,summary=next(raw);need(next(raw,None)is None,'TRAILING_OUTPUT')
    need(summary['record']=='joint_summary'and summary['proof_schema']=='persistent_dual_lp_v1'and summary['scope']=='--battery','SUMMARY_SCHEMA');scope(summary)
    for name,value in dict(cases=identity['case_count'],queries=queries,phase_cases=len(phase_proofs),accepted_supports=accepted,
                           phase_nonempty=phases[1],phase_empty=phases[-1],phase_unknown=phases[0],native_solves=native).items():
        need(type(summary[name])is int and summary[name]==value,'SUMMARY:'+name)
    for name,frame in(('cold100_math_s',100),('frame193_math_s',193)):v.same_number(summary[name],sum(times[frame]),'SUMMARY_TIME:'+name)
    need(v.number(summary['process_through_before_summary_s'])>=sum(times[100])+sum(times[193]),'PROCESS_TIME_COVERAGE')
    math_pass=all(c['pass_math']for c in reports);cost_pass=summary['cold100_math_s']<=.45 and summary['frame193_math_s']<=.45
    return dict(pass_math=math_pass,pass_cost_gate=cost_pass,pass_development_gate=math_pass and cost_pass,cases=reports,
        cases_checked=identity['case_count'],queries_checked=queries,phase_cases=len(phase_proofs),certificate_pass=sum(p['certificate_pass']for p in proofs),
        tightness_pass=sum(p['tight']for p in proofs),lower_pending=sum(p.get('lower_pending',False)for p in proofs),
        phase_qualified=sum(p['qualified']for p in phase_proofs),summary=summary,no_LP_QR_native_or_GT_called=True,producer_numeric_point_used_as_lower=False,
        H_s=0,adoptable=False,source_gate_pass=False,full_offline_goal_pass=False)


def qualify_additional(data,legacy):
    tags=[(case['case_id'],s['query_id'])for case in legacy['cases']for s in case['supports']if s['pass_math']is False]
    need(len(tags)==736 and data['tags']==[list(x)for x in tags],'FIXED_EVALUATION_TAGS')
    need(data['complete_fixed_attempts']is True and data['actual_attempts']==data['expected_attempts']==736 and
         data['inputs_unchanged']is True and data['inputs_sha256_before']==data['inputs_sha256_after'],'EVALUATION_INCOMPLETE_OR_CHANGED')
    need(data['candidate_output_read']is False and data['retry']is False,'EVALUATION_SCOPE')
    found={};covered=set()
    for w in data['witnesses']:
        tag=w['case_id'],w['query_id'];need(tag in tags and tag not in covered,'EVALUATION_WITNESS_TAG');covered.add(tag)
        need(w['source']['kind']=='INDEPENDENT_FULL_BATTERY_HIGHS'and w['source']['method']=='highs-ds'and w['source']['options']==OPTIONS,'EVALUATION_METHOD')
        found.setdefault(w['case_id'],[]).append(w)
    for failure in data['failures']:
        tag=failure['case_id'],failure['query_id'];need(tag in tags and tag not in covered,'EVALUATION_FAILURE_TAG');covered.add(tag)
    need(covered==set(tags),'EVALUATION_MISSING_ATTEMPT');return found


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in('inputs','raw','identity-report','legacy-report','additional-lowers','output'):parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args();paths=[args.inputs,args.raw,args.identity_report,args.legacy_report,args.additional_lowers,
        Path(__file__).resolve(),Path(core.__file__).resolve(),Path(v.__file__).resolve(),Path(bank_math.__file__).resolve(),
        Path(bank_math.exact.__file__).resolve(),Path(old.__file__).resolve(),Path(sys.modules['verify_direction'].__file__).resolve()]
    before={};report=dict(pass_development_gate=False,pass_math=False,H_s=0,adoptable=False,source_gate_pass=False,full_offline_goal_pass=False)
    try:
        before={str(p):old.file_sha256(p)for p in paths}
        need(before[str(args.inputs)]==bank_math.BATTERY_SHA and before[str(args.identity_report)]==IDENTITY_SHA and before[str(args.legacy_report)]==LEGACY_SHA,'FROZEN_INPUT_SHA')
        identity=json.loads(args.identity_report.read_text());bank_math.qualify_identity(identity,before[str(args.inputs)])
        for name,digest in identity['inputs_sha256_after'].items():
            p=Path(name)if Path(name).is_absolute()else ROOT/name
            need(old.file_sha256(p)==digest,'HISTORY_DEPENDENCY_CHANGED:'+name);before[str(p)]=digest
        legacy=json.loads(args.legacy_report.read_text());need(legacy['inputs_unchanged']is True and legacy['certificate_pass']==15340 and len(legacy['cases'])==2182,'LEGACY_COVERAGE')
        data=json.loads(args.additional_lowers.read_text());additional=qualify_additional(data,legacy)
        for name,digest in data['inputs_sha256_after'].items():need(old.file_sha256(Path(name))==digest,'EVALUATION_DEPENDENCY_CHANGED:'+name);before[name]=digest
        for w in data['witnesses']:
            r=w['source']['raw_receipt'];need(old.file_sha256(Path(r['path']))==r['sha256'],'EVALUATION_RAW_CHANGED');before[r['path']]=r['sha256']
        screen_path=ROOT/'build/contact_primal_stream_20261023/independent_lower_once/lower_witnesses.json'
        need(old.file_sha256(screen_path)=='408e55fc1ce6a8f4cea102c026efd6d343dcc3fb935fd24c6a8b0faecaa74456','SCREEN_LOWERS_SHA');before[str(screen_path)]=old.file_sha256(screen_path)
        screen={}
        for w in old.load_lowers(screen_path).values():screen.setdefault(old.SELECTED[w['case_id']],[]).append(w)
        endpoints,hashes=bank_math.frozen_endpoints();before.update(hashes)
        report=verify(old.records(args.inputs),old.records(args.raw),identity,legacy['cases'],additional,screen,endpoints)
        code=0 if report['pass_development_gate']else 1
    except Exception as error:report.update(pass_math=False,pass_development_gate=False,reason=str(error),error_type=type(error).__name__);code=1
    after={name:old.file_sha256(Path(name))for name in before if Path(name).exists()};report.update(input_sha256_before=before,input_sha256_after=after,inputs_unchanged=before==after)
    if before!=after:report['pass_math']=report['pass_development_gate']=False;code=1
    with args.output.open('x')as out:json.dump(report,out,indent=2,allow_nan=False);out.write('\n');out.flush();os.fsync(out.fileno())
    print(json.dumps(dict(pass_development_gate=report['pass_development_gate'],pass_math=report['pass_math'],reason=report.get('reason'))));return code


if __name__=='__main__':raise SystemExit(main())
