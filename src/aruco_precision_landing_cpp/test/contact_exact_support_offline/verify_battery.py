"""Independent fixed-battery mathematics, gated by separate history identity proof.

No native program, QR, LP, producer primal lower or replacement-basis search is
used. The frozen finite lower-witness contract precedes this implementation.
"""
import argparse
from collections import Counter
from fractions import Fraction as F
import json
import os
from pathlib import Path
import sys

import verify_exact as exact
from verify_direction import solve

old=exact.old
require=old.require
ROOT=exact.ROOT
BATTERY_SHA='6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12'
LOWER_CONTRACT_SHA='dfd515841b0fd1693646d3b49ca4c8dcb082de6b086264f052fccab4923ada25'
EXACT_READER_SHA='d84f96dad2958ac7868425c17e790a5a1282e7c8f159b737cb93efda764e2567'
COUNTS=dict(bootstrap_base=544,bootstrap_refined=544,precontract_100=272,precontract_193=272,state_100=275,state_193=275)
LEGACY=(('contact_direct_future_support_20261023',1100,'39263dfd2cf2899ce262844647a2e01fa2b6d68f1df2247375f253506edd27fe','a22474760ddd99c3fb069ccec56935b6d6bada33f003cca4840e926a823da046'),
        ('contact_endpoint_curvature_envelope_20261023',2750,'fd13e1195d7c4591d4499c0652c118ea6cc78a1875ec1c8259f9dc8d6c05a335','692586b690c4b3874de950ca753a8b75003aa8c782b34f6ff60b54fcadd0facc'))


def qualify_identity(report,battery_sha):
    require(report['pass_identity']is True and report['query_direction_identity_pass']is True and report['inputs_unchanged']is True,'INDEPENDENT_HISTORY_OR_DIRECTION_UNQUALIFIED')
    require(report['battery_sha256']==battery_sha==BATTERY_SHA,'IDENTITY_BATTERY_SHA_CHANGED')
    for name,value in [('case_count',2182),('phase_cases',1088),('support_queries',15340),('frames',194),('final_models',275),('inferred_contracts',24)]:
        require(old.integer(report[name])==value,'IDENTITY_COVERAGE:'+name)
    require(report['inputs_sha256_before']==report['inputs_sha256_after'],'IDENTITY_INPUTS_CHANGED')
    require(type(report['case_sha256'])is list and len(report['case_sha256'])==2182 and all(type(v)is str and len(v)==64 for v in report['case_sha256']),'IDENTITY_CASE_LITERAL_COVERAGE')


def feasible(rows,bounds,point):
    return all(sum((a*x for a,x in zip(row,point)),F(0))<=b for row,b in zip(rows,bounds))


def actual_basis_bank(problem,supports):
    """One exact solve per distinct actual basis; never use a numeric point as L."""
    rows,bounds=old.augmented(problem);n=problem['columns']
    seen,unique_points,bank,diagnostics={}, {}, [], []
    for index,support in enumerate(supports):
        ids=support.get('raw_rows',[])
        diagnostic=dict(query_index=index,method='ACTUAL_BASIS_FRACTION_VERTEX')
        try:
            require(type(ids)is list and len(ids)==n,'NO_N_ACTUAL_FACES')
            ids=[old.integer(i,0,len(rows)-1)for i in ids]
            require(len(set(ids))==n,'DUPLICATE_ACTUAL_FACE')
            key=tuple(sorted(ids));diagnostic['rows']=list(key)
            if key in seen:
                diagnostic.update(reused_actual_basis=True,**seen[key])
            else:
                point=solve([rows[i]for i in key],[bounds[i]for i in key])
                if point is None:out=dict(feasible=False,reason='SINGULAR_ACTUAL_BASIS')
                elif not feasible(rows,bounds,point):out=dict(feasible=False,reason='EXACT_VERTEX_OUTSIDE_FULL_P_OR_BOX')
                else:
                    point_key=tuple(point)
                    if point_key not in unique_points:
                        point_index=len(bank);unique_points[point_key]=point_index
                        bank.append(dict(point=point,point_exact=list(map(str,point)),source_query_index=index,rows=list(key),method='ACTUAL_BASIS_FRACTION_VERTEX'))
                    out=dict(feasible=True,point_index=unique_points[point_key])
                seen[key]=out;diagnostic.update(out)
        except (ValueError,KeyError,TypeError,AssertionError,OverflowError)as error:
            diagnostic.update(feasible=False,reason=str(error),error_type=type(error).__name__)
        diagnostics.append(diagnostic)
    return bank,diagnostics,rows,bounds


def frozen_endpoints():
    """Bind all3850 old endpoint lowers to their frozen independent proof and q."""
    found,hashes={},{}
    for name,count,report_sha,direction_sha in LEGACY:
        directory=ROOT/'build'/name;report_path=directory/'independent_report.json';direction_path=directory/'direction_native.jsonl.xz'
        require(old.file_sha256(report_path)==report_sha and old.file_sha256(direction_path)==direction_sha,'FROZEN_ENDPOINT_SHA_CHANGED')
        hashes[str(report_path)]=report_sha;hashes[str(direction_path)]=direction_sha
        report=json.loads(report_path.read_text())
        require(report['pass_math']is True and report['complete_support']is True and report['queries']==report['expected_queries']==count and len(report['support_proofs'])==count,'FROZEN_ENDPOINT_COVERAGE')
        require(report['inputs_sha256']['direction_native.jsonl.xz']==direction_sha,'FROZEN_ENDPOINT_DIRECTION_LINK')
        actual=0
        for index,(_,literal_sha,native)in enumerate(old.records(direction_path)):
            proof=report['support_proofs'][index];request=native['input'];model=request['model'];q=native['output']['q']
            require(proof['pass']is True and proof['id']==request['id']==index,'FROZEN_ENDPOINT_PROOF_ID')
            context=dict(leaf=model['index'],axis=model['key'][1],derivative=0,sign=request['sign'],tau_index=request['tau_index'],tau=request['tau'])
            require(proof['context']==context and request['origin']==request['current_time']==request['curve']['reference']==1009.65,'FROZEN_ENDPOINT_CONTEXT_OR_CLOCK')
            key=model['index'],request['sign'],request['tau'];require(key not in found,'DUPLICATE_OLD_ENDPOINT')
            found[key]=dict(model=model,q=q,point_exact=proof['lower_point_exact'],lower_exact=proof['lower_exact'],
                source=dict(kind='FROZEN_193_ENDPOINT',proof_id=index,report_sha256=report_sha,direction_sha256=direction_sha,direction_literal_sha256=literal_sha))
            actual+=1
        require(actual==count,'FROZEN_ENDPOINT_MISSING_DIRECTION')
    require(len(found)==3850,'FROZEN_3850_ENDPOINT_COUNT')
    return found,hashes


def independent_lower(case,query,bank,rows,bounds,legacy,feasibility_cache):
    target=old.vector(query['q'],case['problem']['columns'])
    candidates=[(sum((q*x for q,x in zip(target,item['point'])),F(0)),item['point'],
                 dict(kind=item['method'],rows=item['rows'],source_query_index=item['source_query_index']))for item in bank]
    context=query['context']
    if case['kind']=='state_193' and context['kind']=='future':
        item=legacy[(case['model_index'],context['sign'],context['tau'])];model=item['model']
        require(model['key']==case['key'] and model['rhs_revision']==case['rhs_revision'] and model['samples']==case['samples'] and model['frame_id']==case['frame_id'] and model['spec']==case['spec'],'OLD_ENDPOINT_MODEL_IDENTITY')
        require(old.bits_equal(item['q'],query['q']) and case['origin']==case['current_time']==1009.65,'OLD_ENDPOINT_Q_OR_CLOCK_IDENTITY')
        require(all(type(v)is str for v in item['point_exact']),'OLD_ENDPOINT_EXACT_POINT_SCHEMA')
        point=list(map(F,item['point_exact']));key=tuple(point)
        if key not in feasibility_cache:
            feasibility_cache[key]=len(point)==len(target) and feasible(rows,bounds,point)
        require(feasibility_cache[key],'OLD_ENDPOINT_LOWER_INFEASIBLE_ON_CURRENT_FULL_P')
        value=sum((q*x for q,x in zip(target,point)),F(0));require(value==F(item['lower_exact']),'OLD_ENDPOINT_LOWER_VALUE_CHANGED')
        candidates.append((value,point,item['source']))
    if not candidates:return None
    # Max uses exact q*x alone; stable first-source tie order, never a new U.
    value,point,source=max(candidates,key=lambda item:item[0])
    return dict(lower_exact=str(value),point_exact=list(map(str,point)),source=source)


def check_case(case,digest,result,legacy):
    require(result['record']=='joint_result' and type(result['id'])is int and result['id']==case['id'],'BATTERY_RESULT_ID')
    require(result['case_sha256']==digest and result['proof_schema']==exact.SCHEMA and result['rows_namespace']=='full_then_implicit_box','BATTERY_PROOF_SCHEMA')
    old.check_scope(result)
    for name in('matrix_sha256','key','kind','frame_id','samples','rhs_revision'):require(result[name]==case[name],'RESULT_CONTEXT_IDENTITY:'+name)
    require(old.matrix_sha256(case['problem'])==case['matrix_sha256'],'ACTUAL_COMPLETE_MATRIX_SHA')
    expected_phase=case['kind'].startswith('bootstrap_');phase=result['phase']
    require((phase is not None)==expected_phase,'PHASE_CASE_COVERAGE')
    phase_report=None
    if phase is not None:
        try:phase_report=old.check_phase(case['problem'],phase)
        except (ValueError,KeyError,TypeError,AssertionError,OverflowError)as error:
            phase_report=dict(pass_math=False,reason=str(error),error_type=type(error).__name__)
    require(len(result['supports'])==len(case['queries']),'BATTERY_SUPPORT_COVERAGE')
    bank,diagnostics,rows,bounds=actual_basis_bank(case['problem'],result['supports'])
    feasible_cache={tuple(p['point']):True for p in bank};reports=[]
    for query,support in zip(case['queries'],result['supports']):
        try:
            lower=independent_lower(case,query,bank,rows,bounds,legacy,feasible_cache)
            proof=exact.check_support(case['problem'],query,support,lower['point_exact']if lower else None)
            if lower is not None:
                if proof.get('certificate_pass'):
                    require(proof.get('lower_exact')==lower['lower_exact'],'INDEPENDENT_LOWER_VALUE_CHANGED')
                proof['lower_source']=lower['source']
        except (ValueError,KeyError,TypeError,AssertionError,OverflowError)as error:
            proof=dict(pass_math=False,certificate_pass=False,reason=str(error),error_type=type(error).__name__)
        proof.update(query_id=query['id']);reports.append(proof)
    return dict(case_id=case['id'],kind=case['kind'],matrix_sha256=case['matrix_sha256'],phase=phase_report,
                lower_bank=[{k:v for k,v in item.items()if k!='point'}for item in bank],lower_candidates=diagnostics,
                supports=reports,pass_math=(phase_report is None or phase_report['pass_math'])and all(p['pass_math']for p in reports))


def verify(inputs_path,raw_path,identity,legacy):
    inputs=iter(old.records(inputs_path));raw=iter(old.records(raw_path))
    reports=[];counts=Counter();accepted=0;phases=Counter();strict_ls=0;times={100:[],193:[]};mode=None;queries=0
    for index in range(2182):
        _,digest,case=next(inputs);require(case['record']=='joint_case' and old.integer(case['id'])==index and digest==identity['case_sha256'][index],'QUALIFIED_CASE_LITERAL_OR_ORDER')
        counts[case['kind']]+=1;_,_,result=next(raw);_,_,timing=next(raw)
        if mode is None:mode=result['mode']
        require(mode in('joint','control')and result['mode']==mode,'BATTERY_MODE')
        try:report=check_case(case,digest,result,legacy)
        except (ValueError,KeyError,TypeError,AssertionError,OverflowError)as error:
            report=dict(case_id=index,kind=case['kind'],pass_math=False,reason=str(error),error_type=type(error).__name__)
        reports.append(report)
        if result['phase']is not None:
            phase=result['phase'];phases[old.integer(phase['state'],-1,1)]+=1
            phases['ls_raw']+=phase['ls_certified']is True
            strict_ls+=report.get('phase',{}).get('ls_direct',False)is True
        require(timing['record']=='joint_case_timing' and old.integer(timing['id'])==index and type(timing['H_s'])is int and timing['H_s']==0 and timing['adoptable']is False,'BATTERY_TIMING_IDENTITY_OR_SCOPE')
        elapsed=old.finite(timing['case_through_result_flush_s'])
        for name in('math_s','parse_s','validation_s'):require(0<=old.finite(result[name])<=elapsed,'BATTERY_CASE_CLOCK')
        frame=old.integer(case['frame_id'],100,193);require(frame in times,'BATTERY_FRAME')
        times[frame].append(result['math_s']);queries+=len(case['queries']);accepted+=sum(s['valid']is True for s in result['supports'])
    _,_,prepared=next(inputs);require(prepared['record']=='battery_preparation_summary' and prepared['cases']==2182 and prepared['phase_cases']==1088 and prepared['queries']==15340 and prepared['kinds']==COUNTS,'BATTERY_INPUT_SUMMARY')
    require(next(inputs,None)is None,'BATTERY_TRAILING_INPUT')
    _,_,summary=next(raw);require(next(raw,None)is None,'BATTERY_TRAILING_OUTPUT')
    require(dict(counts)==COUNTS and queries==15340,'BATTERY_KIND_OR_QUERY_COVERAGE')
    require(summary['record']=='joint_summary' and summary['proof_schema']==exact.SCHEMA and summary['mode']==mode and summary['scope']=='battery','BATTERY_SUMMARY_SCHEMA')
    old.check_scope(summary)
    for name,value in [('cases',2182),('queries',15340),('phase_cases',1088),('accepted_supports',accepted),('phase_nonempty',phases[1]),('phase_empty',phases[-1]),('phase_unknown',phases[0]),('ls_certified',phases['ls_raw'])]:
        require(old.integer(summary[name])==value,'BATTERY_SUMMARY_COUNT:'+name)
    require(sum(phases[k]for k in(-1,0,1))==1088,'BATTERY_PHASE_COUNT')
    for name,frame in [('cold100_math_s',100),('frame193_math_s',193)]:require(old.bits_equal([summary[name]],[sum(times[frame])]),'BATTERY_SUMMARY_CLOCK')
    require(old.finite(summary['process_through_before_summary_s'])>=old.finite(summary['cold100_math_s'])+old.finite(summary['frame193_math_s']),'BATTERY_PROCESS_CLOCK')
    all_supports=[p for case in reports for p in case.get('supports',[])];ls_gate=10*strict_ls>=9*1088
    return dict(pass_math=all(c['pass_math']for c in reports)and(mode!='joint'or ls_gate),cases=reports,cases_checked=2182,queries_checked=len(all_supports),
        phase_cases=1088,strict_LS_nonempty=strict_ls,LS_fraction_exact=str(F(strict_ls,1088)),LS_joint_gate_applicable=mode=='joint',LS_joint_gate_pass=ls_gate,
        certificate_pass=sum(p.get('certificate_pass',False)for p in all_supports),tightness_pass=sum(p['pass_math']for p in all_supports),lower_pending=sum(p.get('lower_pending',False)for p in all_supports),
        summary=summary,all_original_cases_retained=True,no_LP_QR_native_or_producer_execution_by_reader=True,producer_numeric_point_used_as_lower=False,
        complete_cost_or_source_evaluated=False,H_s=0,source_gate_pass=False,full_offline_goal_pass=False,adoptable=False)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    for name in('inputs','raw','identity-report','output'):parser.add_argument('--'+name,required=True,type=Path)
    parser.add_argument('--identity-sha256',required=True)
    args=parser.parse_args(argv)
    paths=dict(inputs=args.inputs,raw=args.raw,identity_report=args.identity_report,
        lower_contract=ROOT/'build/contact_exact_support_20261023/battery_lower_contract_before_implementation.json',
        exact_reader=Path(exact.__file__).resolve(),old_reader=Path(old.__file__).resolve(),fraction_math=Path(sys.modules['verify_direction'].__file__).resolve(),reader=Path(__file__).resolve())
    before={};report=dict(pass_math=False,H_s=0,source_gate_pass=False,full_offline_goal_pass=False,adoptable=False)
    try:
        before={name:old.file_sha256(path)for name,path in paths.items()}
        require(before['inputs']==BATTERY_SHA and before['identity_report']==args.identity_sha256,'FROZEN_BATTERY_OR_IDENTITY_REPORT_SHA')
        require(before['lower_contract']==LOWER_CONTRACT_SHA and before['exact_reader']==EXACT_READER_SHA and before['old_reader']==exact.OLD_READER_SHA and before['fraction_math']==exact.FRACTION_SHA,'FROZEN_LOWER_CONTRACT_OR_MATH_SOURCE')
        identity=json.loads(args.identity_report.read_text());qualify_identity(identity,before['inputs'])
        for name,digest in identity['inputs_sha256_after'].items():
            p=Path(name)if Path(name).is_absolute()else ROOT/name
            require(old.file_sha256(p)==digest,'INDEPENDENT_IDENTITY_DEPENDENCY_CHANGED:'+name)
            before[str(p)]=digest
        legacy,hashes=frozen_endpoints();before.update(hashes)
        report=verify(args.inputs,args.raw,identity,legacy)
    except (ValueError,KeyError,TypeError,AssertionError,OverflowError,OSError,StopIteration)as error:
        report.update(pass_math=False,reason=str(error),error_type=type(error).__name__)
    after={name:old.file_sha256(paths[name]if name in paths else Path(name))for name in before if (paths[name]if name in paths else Path(name)).exists()}
    report.update(input_sha256_before=before,input_sha256_after=after,inputs_unchanged=before==after)
    report['pass_math']=report['pass_math']and report['inputs_unchanged']
    with args.output.open('x')as destination:
        json.dump(report,destination,indent=2,allow_nan=False);destination.write('\n');destination.flush();os.fsync(destination.fileno())
    return 0 if report['pass_math']else 1


if __name__=='__main__':raise SystemExit(main())
