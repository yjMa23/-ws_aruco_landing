"""Independent original-row certificates for the persistent LP transaction.

No native library, solver, producer point lower bound or GT is used. Real screen
identity/lower witnesses remain the existing frozen independent inputs.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
import os
from pathlib import Path
import struct
import sys

import verify_api as v

need=v.require


def augmented(problem):
    n=v.integer(problem['columns']);need(n in (2,7), 'DIMENSION')
    a,b=problem['a'],problem['b'];need(type(a)is list and type(b)is list and len(b)<=2048 and len(a)==n*len(b),'PROBLEM_SHAPE')
    a=[v.number(x)for x in a];b=[v.number(x)for x in b]
    rows=[a[i*n:(i+1)*n]for i in range(len(b))]
    rows += [[float((j==k)*sign)for j in range(n)]for k in range(n)for sign in (1,-1)]
    return rows,b+[1.]*(2*n),n


def check_proof(problem,q,raw,revision,mapping,phase=False,lower=None):
    rows,bounds,n=augmented(problem);m=len(problem['b'])
    need(type(raw['revision'])is int and raw['revision']==revision,'RESULT_REVISION')
    need(type(raw['valid'])is bool and type(raw['native_called'])is bool,'RESULT_FLAGS')
    total=v.number(raw['total_s']);need(0<=total<1.,'COMPLETE_QUERY_DEADLINE')
    if not phase and all(v.number(x)==0 for x in q):
        need(len(q)==n and raw['valid'] and not raw['native_called'] and raw['reason']=='ZERO_DIRECTION','ZERO_GATE')
        v.same_tree(raw['weights'],[0.]*(m+2*n),'ZERO_WEIGHTS')
        need(raw['primal']==raw['library_weights']==raw['basis']==raw['basis_rows']==[],'ZERO_FAKE_RAW')
        need(raw['library_to_canonical']==[] and type(raw['status'])is int and raw['status']==-1 and
             type(raw['iterations'])is int and raw['iterations']==0,'ZERO_FAKE_NATIVE_METADATA')
        need(all(raw[name]is False for name in('budget','deadline','callback_error')),'ZERO_FAILED_GUARD')
        v.same_interval(raw['certificate']['B'],(0.,0.),'ZERO_B')
        need(raw['certificate']['C']==[] and raw['certificate']['D']is None and raw['certificate']['S_I']is None,'ZERO_FAKE_CERTIFICATE')
        v.same_interval(raw['certificate']['U'],(0.,0.),'ZERO_UPPER')
        need(raw['certificate']['state']==0,'ZERO_FAKE_NONEMPTY')
        return dict(certificate_pass=True,tight=True,native_solves=0,zero=True)
    need(raw['native_called']is True,'MISSING_NATIVE_SOLVE')
    need(v.native_guard(raw['status'],raw['iterations'],raw['budget'],raw['deadline'],raw['callback_error'],raw['library_weights'],m+2*n),'NATIVE_GUARD')
    need(type(mapping)is list and sorted(mapping)==list(range(m+2*n)) and all(type(i)is int for i in mapping),'EXPECTED_MAPPING')
    v.same_tree(raw['library_to_canonical'],mapping,'COLUMN_IDENTITY')
    need(all(type(i)is int for i in raw['library_to_canonical']),'COLUMN_INTEGER_TYPE')
    weights=[None]*(m+2*n)
    for k,w in zip(mapping,raw['library_weights']):weights[k]=v.number(w)
    v.same_tree(raw['weights'],weights,'CANONICAL_WEIGHTS')
    primal=raw['primal'];need(type(primal)is list and len(primal)==n+int(phase),'ROW_DUAL_SHAPE')
    primal=[v.number(x)for x in primal]
    basis=raw['basis'];r=n+int(phase)
    need(type(basis)is list and len(basis)==1+r+m+2*n and basis[0]==0 and
         all(type(k)is int for k in basis) and sorted(abs(k)for k in basis[1:])==list(range(1,r+m+2*n+1)),'PUBLIC_BASIS')
    actual=[mapping[abs(k)-r-1]for k in basis[1:1+r]if abs(k)>r]
    v.same_tree(raw['basis_rows'],actual,'ACTUAL_BASIS_FACES')
    cert=raw['certificate'];need(type(cert)is dict,'MISSING_CERTIFICATE')
    rhs,c,exact_rhs,exact_c=v.sums(rows,bounds,weights,n)
    v.same_interval(cert['B'],rhs,'ORIGINAL_B');need(len(cert['C'])==n,'C_SHAPE')
    for actual,expected in zip(cert['C'],c):v.same_interval(actual,expected,'ORIGINAL_C')
    if phase:
        need(cert['U']is None,'PHASE_FAKE_UPPER')
        s=v.point(0.)
        for w in weights[:m]:s=v.add(s,v.point(w))
        v.same_interval(cert['S_I'],s,'PHYSICAL_S_I')
        strict=v.strict_point(rows[:m],bounds[:m],primal[:n])
        if s[0]>0:
            proof=v.phase_math(rows,bounds,weights,range(m),n);v.same_interval(cert['D'],proof['D'],'PHASE_D')
            empty=proof['D'][0]>1e-10
        else:need(cert['D']is None,'ZERO_S_FAKE_D');empty=False
        state=1 if strict else -1 if empty else 0
        need(type(cert['state'])is int and cert['state']==state,'PHASE_CLASSIFICATION')
        need(raw['valid']==(state!=0) and raw['reason']==('CERTIFIED'if state else'PHASE_UNKNOWN'),'PHASE_GATE')
        return dict(certificate_pass=True,phase_state=state,native_solves=1)
    need(len(q)==n,'Q_SHAPE');full,box=v.numeric_primal(rows[:m],bounds[:m],primal)
    need(full<=1e-9 and box<=1e-9,'FULL_NUMERIC_POINT')
    proof=v.support_math(rows,bounds,q,weights);v.same_interval(cert['U'],proof['U'],'ORIGINAL_U')
    need(raw['valid'] and raw['reason']=='CERTIFIED' and cert['state']==0 and cert['D']is None and cert['S_I']is None,'SUPPORT_GATE')
    out=dict(certificate_pass=True,tight=False,native_solves=1,exact_upper=proof['exact_upper'],lower_pending=lower is None)
    if lower is not None:
        point=[F(x)if type(x)is str else v.fraction(x)for x in lower]
        need(len(point)==n and all(abs(x)<=1 for x in point),'INDEPENDENT_L_SHAPE_OR_BOX')
        need(all(sum((F(a)*x for a,x in zip(row,point)),F(0))<=F(b)for row,b in zip(rows,bounds)),'INDEPENDENT_L_OUTSIDE_ORIGINAL_P')
        lower_value=sum((v.fraction(a)*x for a,x in zip(q,point)),F(0));upper=F(cert['U'][1])
        need(upper>=lower_value,'L_ABOVE_U');gap=upper-lower_value;tolerance=F(1e-7)*max(F(1),abs(lower_value))
        out.update(tight=gap<=tolerance,lower_exact=str(lower_value),gap_exact=str(gap),tolerance_exact=str(tolerance))
    return out


def fingerprint(x):
    if type(x)in(int,float):return ('number',v.bits(x))
    if type(x)is dict:return tuple((k,fingerprint(vv))for k,vv in sorted(x.items()))
    if type(x)is list:return tuple(map(fingerprint,x))
    return (type(x).__name__,x)


def check_stream(inputs,raw,lowers,synthetic=False):
    need(len(inputs)==7 and len(raw)==13,'COMPLETE_STREAM_COUNTS')
    need(inputs[-1][1]==dict(record='battery_preparation_summary',cases=6,queries=120,phase_cases=0),'INPUT_EOF')
    history={};proofs=[];math_times=[];native=0
    for index,((literal,case),result,timing)in enumerate(zip(inputs[:-1],raw[::2],raw[1::2])):
        need(type(case['id'])is int and type(result['id'])is int and case['id']==index and result['id']==index and result['record']=='joint_result','CASE_ORDER')
        need(result['proof_schema']=='persistent_dual_lp_v1' and result['case_sha256']==hashlib.sha256(literal).hexdigest(),'CASE_LITERAL_SHA')
        for name in ('matrix_sha256','key','kind','frame_id','samples','rhs_revision'):v.same_tree(result[name],case[name],'CASE_IDENTITY:'+name)
        for flag in ('adoptable','source_gate_pass','full_offline_goal_pass'):need(result[flag]is False,'SCOPE:'+flag)
        need(type(result['H_s'])is int and result['H_s']==0 and result['phase']is None,'SCOPE_OR_PHASE')
        p=case['problem'];rows,bounds,n=augmented(p);m=len(p['b'])
        digest=hashlib.sha256(b''.join(struct.pack('<d',v.number(x))for x in p['a']+p['b'])).hexdigest()
        need(digest==case['matrix_sha256'],'FULL_MATRIX_SHA')
        coordinates={k:vv for k,vv in case['spec'].items()if k!='amplitude'};key=tuple(case['key'])
        previous=history.get(key);prefix=(previous is not None and fingerprint(coordinates)==previous['coordinates'] and n==previous['n'] and
            m>=previous['m'] and fingerprint(p['a'][:previous['m']*n])==previous['a'])
        operation=('APPEND'if m>previous['m']else'SAME_A')if prefix else'REBUILD'
        mapping=list(range(m+2*n))
        if prefix:
            mapping=[k if k<previous['m']else m+k-previous['m']for k in previous['mapping']]+list(range(previous['m'],m))
        need(result['update']['operation']==operation and type(result['update']['appended_rows'])is int and
            result['update']['appended_rows']==(m-previous['m']if prefix else 0),'TRANSACTION_LIFECYCLE')
        need(v.number(result['update']['total_s'])>=0,'UPDATE_TIME')
        history[key]=dict(n=n,m=m,a=fingerprint(p['a']),coordinates=fingerprint(coordinates),mapping=mapping)
        need(len(case['queries'])==len(result['supports'])==20,'QUERY_COVERAGE')
        for k,(q,support)in enumerate(zip(case['queries'],result['supports'])):
            need(type(q['id'])is int and q['id']==k and type(support['query_id'])is int and support['query_id']==k,'QUERY_ORDER')
            v.same_tree(support['q'],q['q'],'QUERY_Q')
            proof=check_proof(p,q['q'],support,index,mapping,lower=lowers.get((index,k)))
            proof.update(case_id=index,query_id=k);proofs.append(proof);native+=proof['native_solves']
        math_s=v.number(result['math_s']);need(math_s>=v.number(result['update']['total_s']),'MATH_TIME');math_times.append(math_s)
        need(timing['record']=='joint_case_timing' and type(timing['id'])is int and timing['id']==index and timing['adoptable']is False and timing['H_s']==0,'CASE_TIMING')
        need(v.number(timing['case_through_result_flush_s'])>=math_s,'CASE_TIME_COVERAGE')
    summary=raw[-1];need(summary['record']=='joint_summary' and summary['proof_schema']=='persistent_dual_lp_v1' and summary['scope']==('--synthetic'if synthetic else'--screen'),'SUMMARY_SCOPE')
    for k,value in dict(cases=6,queries=120,phase_cases=0,accepted_supports=120,phase_nonempty=0,phase_empty=0,phase_unknown=0,native_solves=native).items():
        need(type(summary[k])is int and summary[k]==value,'SUMMARY:'+k)
    for flag in ('adoptable','source_gate_pass','full_offline_goal_pass'):need(summary[flag]is False,'SUMMARY_SCOPE:'+flag)
    need(type(summary['H_s'])is int and summary['H_s']==0,'SUMMARY_H')
    need(summary['cold100_math_s']==0 and summary['frame193_math_s']==sum(math_times),'MATH_AGGREGATE')
    return dict(pass_math=all(p['certificate_pass']and p['tight']for p in proofs),proofs=proofs,queries=120,native_solves=native,H_s=0,adoptable=False,source_gate_pass=False,full_offline_goal_pass=False)


def records(path):
    data=path.read_bytes();need(data.endswith(b'\n')and b'\n\n'not in data,'COMPLETE_JSONL')
    def reject(x):raise ValueError('NONSTANDARD_JSON:'+x)
    return [(line,json.loads(line,parse_constant=reject))for line in data.splitlines()]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('inputs','raw','lower-witnesses','output'):parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args();paths=[args.inputs,args.raw,args.lower_witnesses,Path(__file__).resolve(),Path(v.__file__).resolve()]
    sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();before={str(p):sha(p)for p in paths}
    try:
        need(sha(args.inputs)=='52e3d8225fc5b93289d212ce1cb2d5828128d95dfc75eedc5e34a1f49231bcec','FROZEN_SCREEN_SHA')
        need(sha(args.lower_witnesses)=='408e55fc1ce6a8f4cea102c026efd6d343dcc3fb935fd24c6a8b0faecaa74456','FROZEN_LOWERS_SHA')
        sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_primal_stream_offline'))
        import verify_joint as identity
        inputs=records(args.inputs);artifacts=identity.load_193_artifacts()
        for index,(_,case)in enumerate(inputs[:-1]):identity.qualify_193_case(case,artifacts,index)
        witnesses=identity.load_lowers(args.lower_witnesses);lowers={}
        for (ci,qi),w in witnesses.items():
            case=inputs[ci][1];need(w['matrix_sha256']==case['matrix_sha256'],'LOWER_MATRIX')
            v.same_tree(w['q'],case['queries'][qi]['q'],'LOWER_Q')
            need(w['source']['kind']in('FROZEN_CERTIFIED_WITNESS','INDEPENDENT_HIGHS_FULL_PROBLEM'),'INDEPENDENT_LOWER_SOURCE')
            need(all(type(x)is str for x in w['point_exact']),'LOWER_EXACT_STRINGS');lowers[ci,qi]=w['point_exact']
        report=check_stream(inputs,[r for _,r in records(args.raw)],lowers)
        report['identity_inputs_sha256']=artifacts['inputs_sha256'];code=0 if report['pass_math']else 1
    except Exception as error:
        report=dict(pass_math=False,reason=str(error),error_type=type(error).__name__,H_s=0,adoptable=False,source_gate_pass=False,full_offline_goal_pass=False);code=1
    after={str(p):sha(p)for p in paths};report.update(inputs_sha256_before=before,inputs_sha256_after=after,inputs_unchanged=before==after)
    if before!=after:report['pass_math']=False;code=1
    with args.output.open('x')as out:json.dump(report,out,indent=2);out.write('\n');out.flush();os.fsync(out.fileno())
    print(json.dumps(dict(output=str(args.output),pass_math=report['pass_math'])));return code


if __name__=='__main__':raise SystemExit(main())
