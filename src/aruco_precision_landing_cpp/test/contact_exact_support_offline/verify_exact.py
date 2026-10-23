"""Independent exact-basis certificate reader; no producer, solver, or GT import."""
import argparse
from fractions import Fraction as F
import json
import math
import os
from pathlib import Path
import re
import sys

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
sys.path.insert(0,str(HERE.parent/'contact_primal_stream_offline'))
import verify_joint as old
from verify_direction import rank

SCHEMA='contact_exact_basis_v1'
PROTOCOL_SHA='15c79c32fa0a6e89eed7f0a42d1258862a8ddd1b841e645a8bd7933e3835c54a'
SCREEN_SHA='52e3d8225fc5b93289d212ce1cb2d5828128d95dfc75eedc5e34a1f49231bcec'
LOWER_SHA='408e55fc1ce6a8f4cea102c026efd6d343dcc3fb935fd24c6a8b0faecaa74456'
OLD_READER_SHA='170f02011e10c1bc2569dac763f9db63b0e8d612b84b2342e290374f004abd9f'
FRACTION_SHA='b17c77e812343b9e34f7d8ae15069205efb91547aa29c871afb3e9eed3512631'
MAX_FLOAT=float.fromhex('0x1.fffffffffffffp+1023')
require=old.require
load_193_artifacts=old.load_193_artifacts


def rational(value):
    require(type(value)is str and re.fullmatch(r'-?(0|[1-9][0-9]*)(/[1-9][0-9]*)?',value)is not None,'EXACT_RATIONAL_STRING')
    return F(value)


def check_floor(value,weight,underflow):
    """The unique binary64 floor is identified exactly, without a float conversion of λ."""
    require(value>=0,'NEGATIVE_EXACT_LAMBDA')
    w=old.finite(weight)
    require(w>=0 and math.copysign(1.,weight)>0,'NEGATIVE_WEIGHT_OR_NEGATIVE_ZERO')
    require(type(underflow)is bool and underflow==(value>0 and w==0),'POSITIVE_UNDERFLOW_FLAG')
    require(value<=F(MAX_FLOAT),'EXACT_LAMBDA_OVERFLOW')
    if weight==MAX_FLOAT:
        require(value==w,'MAX_FINITE_FLOOR_REQUIRES_EQUALITY')
    else:
        require(w<=value<F(math.nextafter(weight,math.inf)),'NOT_INTEGER_FLOOR_BINARY64_WEIGHT')
    if value==0:
        require(weight==0 and math.copysign(1.,weight)>0,'EXACT_ZERO_NOT_POSITIVE_ZERO')


def eligible(problem,query,support):
    if not any(old.vector(query['q'],problem['columns'])) or support['discovery']['stop']!=1:
        return False
    n=problem['columns']
    if len(support['raw_rows'])!=n:
        return False
    try:
        old.numeric_feasible(problem,support['raw_primal'])
    except (ValueError,TypeError,OverflowError):
        return False
    return True


def check_exact(problem,query,support):
    old.matrix(problem)
    old.attempts(support,problem)
    exact=support['exact'];n=problem['columns']
    require(type(exact['attempted'])is bool and type(exact['valid'])is bool and type(exact['reason'])is str,'EXACT_STATUS_SCHEMA')
    require(0<=old.finite(exact['total_s'])<=old.finite(support['total_s']),'EXACT_CHILD_TIMING')
    require(exact['attempted']==eligible(problem,query,support),'UNIFORM_EXACT_ENTRY_GATE')
    for name in ('rows','lambda_exact','weights','positive_underflow'):
        require(type(exact[name])is list,'EXACT_VECTOR_SCHEMA')
    if not exact['attempted']:
        require(not exact['valid'] and exact['bound']is None and all(exact[k]==[] for k in ('rows','lambda_exact','weights','positive_underflow')),'UNATTEMPTED_EXACT_HAS_RESULT')
        return dict(attempted=False,valid=False)
    require(exact['rows']==support['raw_rows'] and len(exact['rows'])==n,'EXACT_ROWS_NOT_ACTUAL_FRESH_BASIS')
    old.indexed_weights(problem,exact['rows'],[0.]*n)
    require(len(exact['lambda_exact'])in(0,n),'EXACT_LAMBDA_SHAPE')
    values=list(map(rational,exact['lambda_exact']))
    rows,_=old.augmented(problem)
    basis=[rows[i]for i in exact['rows']]
    if exact['valid']:
        require(all(v>=0 for v in values),'NEGATIVE_EXACT_LAMBDA')
    if values:
        require(rank(basis)==n,'EXACT_BASIS_SINGULAR')
        target=old.vector(query['q'],n)
        require(all(sum((a[j]*v for a,v in zip(basis,values)),F(0))==target[j]for j in range(n)),'ACTUAL_TRANSPOSE_SYSTEM_NOT_EXACT')
    if not exact['valid']:
        require(exact['bound']is None,'FAILED_EXACT_HAS_BOUND')
        require(len(exact['weights'])==len(exact['positive_underflow'])<=len(values),'FAILED_EXACT_PARTIAL_SHAPE')
        for value,weight,flag in zip(values,exact['weights'],exact['positive_underflow']):
            check_floor(value,weight,flag)
        return dict(attempted=True,valid=False,reason=exact['reason'],lambda_exact=exact['lambda_exact'],
                    exact_negative_count=sum(v<0 for v in values))
    require(len(values)==len(exact['weights'])==len(exact['positive_underflow'])==n,'EXACT_PROOF_SHAPE')
    require(exact['reason']=='EXACT_BASIS_ACCEPTED' and support['reason']=='EXACT_BASIS_CONSTRUCTION','EXACT_REASON_SOURCE')
    for value,weight,flag in zip(values,exact['weights'],exact['positive_underflow']):
        check_floor(value,weight,flag)
    require(support['valid']is True and support['accepted_source']=='EXACT_BASIS_CONSTRUCTION','VALID_EXACT_NOT_SELECTED')
    require(not support['guard_backend_attempted'],'BACKEND_AFTER_VALID_EXACT')
    require(support['rows']==exact['rows'] and old.bits_equal(support['weights'],exact['weights']),'SELECTED_EXACT_WEIGHTS_OR_ROWS_CHANGED')
    require(old.bits_equal(support['primal'],support['raw_primal']),'EXACT_FRESH_NUMERIC_PRIMAL_CHANGED')
    require(old.bits_equal([support['bound']],[exact['bound']]),'SELECTED_EXACT_BOUND_CHANGED')
    return dict(attempted=True,valid=True,rows=exact['rows'],lambda_exact=exact['lambda_exact'],positive_underflow=exact['positive_underflow'],
                actual_transpose_equations_pass=True,exact_nonnegative=True,integer_floor_verified=True,
                original_numeric_lambda_not_modified_by_reader=True)


def check_support(problem,query,support,lower_point=None):
    proof=check_exact(problem,query,support)
    if support['accepted_source']!='EXACT_BASIS_CONSTRUCTION':
        require(support['accepted_source']!='DISCOVERY_BASIS','LEGACY_BASIS_CANNOT_BYPASS_UNIFORM_EXACT')
        result=old.check_support(problem,query,support,lower_point)
        result['exact']=proof
        return result
    require(proof['valid'],'INVALID_SELECTED_EXACT')
    require(type(support['query_id'])is int and support['query_id']==query['id'] and old.bits_equal(support['q'],query['q']),'QUERY_ID_OR_DIRECTION_CHANGED')
    require(type(support['reason'])is str and old.finite(support['total_s'])>=0 and not support.get('timed_out',False),'SUPPORT_STATUS_OR_TIMEOUT')
    maximum,box=old.numeric_feasible(problem,support['primal'])
    _,weights,rows,bounds=old.indexed_weights(problem,support['rows'],support['weights'])
    q=old.vector(query['q'],problem['columns'])
    rhs=sum((b*w for b,w in zip(bounds,weights)),F(0))
    residual=[q[j]-sum((a[j]*w for a,w in zip(rows,weights)),F(0))for j in range(len(q))]
    exact_upper=rhs+sum(map(abs,residual),F(0));upper=old.finite(support['bound'])
    require(upper>=exact_upper,'UNDERBOUND_EXACT_WEIGHT_CERTIFICATE')
    result=dict(pass_math=False,certificate_pass=True,accepted_source=support['accepted_source'],exact=proof,
        upper_exact=str(upper),certificate_exact=str(exact_upper),rhs_exact=str(rhs),residual_exact=list(map(str,residual)),
        numeric_max_violation=maximum,numeric_box_violation=box,numeric_primal_not_used_as_lower=True,lower_pending=lower_point is None)
    if lower_point is None:
        result['reason']='INDEPENDENT_LOWER_PENDING'
    else:
        old.exact_feasible(problem,lower_point)
        point=[F(v)if type(v)is str else old.finite(v)for v in lower_point]
        lower=sum((a*x for a,x in zip(q,point)),F(0));require(upper>=lower,'LOWER_EXCEEDS_UPPER')
        gap=upper-lower;tolerance=F(1e-7)*max(F(1),abs(lower))
        result.update(lower_exact=str(lower),lower_point_exact=list(map(str,point)),gap_exact=str(gap),tolerance_exact=str(tolerance),
                      pass_math=gap<=tolerance,reason='PASS'if gap<=tolerance else'TIGHTNESS_GAP')
    return result


def check_case(case,digest,result,lowers,artifacts,index):
    require(result['record']=='joint_result' and type(result['id'])is int and result['id']==case['id'],'RESULT_CASE_ID')
    require(result['case_sha256']==digest and result['mode']in('joint','control'),'CASE_LITERAL_OR_MODE')
    require(result['proof_schema']==SCHEMA and result['rows_namespace']=='full_then_implicit_box','EXACT_PROOF_SCHEMA_OR_ROW_NAMESPACE')
    old.check_scope(result)
    for name in('matrix_sha256','key','kind','frame_id','samples','rhs_revision'):
        require(result[name]==case[name],'RESULT_MODEL_IDENTITY')
    for name in('math_s','parse_s','validation_s'):
        require(old.finite(result[name])>=0,'CASE_TIMING')
    identity=old.qualify_193_case(case,artifacts,index)
    require(result['phase']is None and len(result['supports'])==20,'SCREEN_PHASE_OR_QUERY_COVERAGE')
    reports=[]
    for query,support in zip(case['queries'],result['supports']):
        try:
            witness=lowers.get((case['id'],query['id']));point=None
            if witness is not None:
                require(witness['matrix_sha256']==case['matrix_sha256'] and old.bits_equal(witness['q'],query['q']),'LOWER_IDENTITY')
                require(witness['source']['kind']in('FROZEN_CERTIFIED_WITNESS','INDEPENDENT_HIGHS_FULL_PROBLEM'),'PRODUCER_PRIMAL_NOT_INDEPENDENT_LOWER')
                require(all(type(v)is str for v in witness['point_exact']),'LOWER_EXACT_POINT_SCHEMA')
                point=witness['point_exact']
            report=check_support(case['problem'],query,support,point)
            if witness is not None and 'lower_exact'in witness:
                require(report.get('lower_exact')==str(F(witness['lower_exact'])),'LOWER_VALUE_CHANGED')
        except (ValueError,KeyError,TypeError,AssertionError,OverflowError)as error:
            report=dict(pass_math=False,certificate_pass=False,reason=str(error),error_type=type(error).__name__)
        report.update(case_id=case['id'],query_id=query['id']);reports.append(report)
    return dict(case_id=case['id'],identity=identity,supports=reports,pass_math=all(p['pass_math']for p in reports))


def check_screen(inputs,raw,lowers,artifacts):
    require(len(inputs)==7 and len(raw)==13,'SCREEN_RECORD_COVERAGE_OR_REJECTION_PREFIX')
    preparation=inputs[-1][2]
    require(preparation==dict(record='battery_preparation_summary',cases=6,queries=120,phase_cases=0),'INPUT_SUMMARY')
    cases=inputs[:-1]
    for i,(_,_,case)in enumerate(cases):
        require(old.integer(case['id'])==i,'INPUT_CASE_ORDER');old.qualify_193_case(case,artifacts,i)
    expected={(c['id'],q['id'])for _,_,c in cases for q in c['queries']}
    require(set(lowers)<=expected,'EXTRANEOUS_LOWER')
    mode=raw[0][2]['mode'];require(mode in('joint','control'),'MODE')
    reports=[];math_times=[];accepted=0
    for i,(_,digest,case)in enumerate(cases):
        result,timing=raw[2*i][2],raw[2*i+1][2]
        require(result['mode']==mode,'MIXED_MODE')
        try:report=check_case(case,digest,result,lowers,artifacts,i)
        except (ValueError,KeyError,TypeError,AssertionError,OverflowError)as error:
            report=dict(case_id=i,pass_math=False,reason=str(error),error_type=type(error).__name__)
        reports.append(report)
        require(timing['record']=='joint_case_timing' and old.integer(timing['id'])==i and type(timing['H_s'])is int and timing['H_s']==0 and timing['adoptable']is False,'TIMING_IDENTITY_OR_SCOPE')
        elapsed=old.finite(timing['case_through_result_flush_s'])
        for name in('math_s','parse_s','validation_s'):require(0<=old.finite(result[name])<=elapsed,'CASE_CLOCK')
        math_times.append(result['math_s']);accepted+=sum(s['valid']is True for s in result['supports'])
    summary=raw[-1][2]
    require(summary['record']=='joint_summary' and summary['mode']==mode and summary['scope']=='screen' and summary['proof_schema']==SCHEMA,'SUMMARY_SCHEMA')
    old.check_scope(summary)
    for name,value in [('cases',6),('queries',120),('phase_cases',0),('accepted_supports',accepted),('phase_nonempty',0),('phase_empty',0),('phase_unknown',0),('ls_certified',0)]:
        require(old.integer(summary[name])==value,'SUMMARY_COUNT:'+name)
    require(old.finite(summary['cold100_math_s'])==0 and old.bits_equal([summary['frame193_math_s']],[sum(math_times)]) and old.finite(summary['process_through_before_summary_s'])>=old.finite(summary['frame193_math_s']),'SUMMARY_CLOCK')
    proofs=[p for c in reports for p in c.get('supports',[])]
    return dict(proof_schema=SCHEMA,scope='screen',mode=mode,cases=reports,cases_checked=len(reports),queries_checked=len(proofs),
        certificate_pass=sum(p.get('certificate_pass',False)for p in proofs),tightness_pass=sum(p['pass_math']for p in proofs),
        lower_pending=sum(p.get('lower_pending',False)for p in proofs),pass_math=all(c['pass_math']for c in reports),summary=summary,
        no_LP_QR_or_producer_execution_by_reader=True,producer_primal_used_as_lower=False,H_s=0,source_gate_pass=False,full_offline_goal_pass=False,adoptable=False)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',required=True,type=Path);parser.add_argument('--raw',required=True,type=Path)
    parser.add_argument('--lower-witnesses',type=Path);parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args(argv)
    paths=dict(inputs=args.inputs,raw=args.raw,protocol=ROOT/'build/contact_exact_support_20261023/protocol_before_implementation.json',
               reader=Path(__file__).resolve(),old_reader=Path(old.__file__).resolve(),fraction_math=Path(sys.modules['verify_direction'].__file__).resolve())
    if args.lower_witnesses is not None:paths['lower_witnesses']=args.lower_witnesses
    before={};report=dict(pass_math=False,H_s=0,source_gate_pass=False,full_offline_goal_pass=False,adoptable=False)
    try:
        before={name:old.file_sha256(path)for name,path in paths.items()}
        require(before['protocol']==PROTOCOL_SHA and before['old_reader']==OLD_READER_SHA and before['fraction_math']==FRACTION_SHA,'FROZEN_PROTOCOL_OR_MATH_READER_CHANGED')
        require(before['inputs']==SCREEN_SHA,'FROZEN_SCREEN_INPUT_CHANGED')
        if args.lower_witnesses is not None:require(before['lower_witnesses']==LOWER_SHA,'FROZEN_LOWER_FILE_CHANGED')
        artifacts=load_193_artifacts()
        report=check_screen(list(old.records(args.inputs)),list(old.records(args.raw)),old.load_lowers(args.lower_witnesses),artifacts)
        report['original_artifacts_sha256']=artifacts['inputs_sha256']
    except (ValueError,KeyError,TypeError,AssertionError,OverflowError,OSError)as error:
        report.update(pass_math=False,reason=str(error),error_type=type(error).__name__)
    after={name:old.file_sha256(path)for name,path in paths.items()if path.exists()}
    report.update(inputs_sha256_before=before,inputs_sha256_after=after,inputs_unchanged=before==after)
    report['pass_math']=report['pass_math']and report['inputs_unchanged']
    with args.output.open('x')as destination:
        json.dump(report,destination,indent=2,allow_nan=False);destination.write('\n')
        destination.flush();os.fsync(destination.fileno())
    return 0 if report['pass_math']else 1


if __name__=='__main__':raise SystemExit(main())
