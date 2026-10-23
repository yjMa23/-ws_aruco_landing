"""Exact full-P reader independent of anchor Newton/QR computations."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import struct
import sys
sys.path.append(str(Path(__file__).resolve().parent.parent/'contact_square_root_joint_support_offline'))
import verify_synthetic as v
from wire import frames

INPUT_SHA='52e3d8225fc5b93289d212ce1cb2d5828128d95dfc75eedc5e34a1f49231bcec'
LOWER_SHA='408e55fc1ce6a8f4cea102c026efd6d343dcc3fb935fd24c6a8b0faecaa74456'


def grouping(queries):
    groups=[]
    for k,q in enumerate(queries):
        c=q['context'];v.need(c['kind']in('current','future')and type(c['derivative'])is int and c['derivative']in range(3)and type(c['sign'])is int and c['sign']in(-1,1),'CONTEXT')
        if c['kind']=='future':
            v.need(c['derivative']==0 and v.number(c['tau'])>0,'FUTURE_CONTEXT')
            prior=next((g for g in groups if queries[g[0]]['context']['kind']=='future'and queries[g[0]]['context']['sign']==c['sign']),None)
            if prior is not None:
                v.need(v.number(c['tau'])>v.number(queries[prior[-1]]['context']['tau']),'FUTURE_ORDER');prior.append(k);continue
        else:v.need(v.number(c['tau'])==0,'CURRENT_TAU')
        groups.append([k])
    return groups


def support(p,q,s):
    v.need(s['valid']is True,'SUPPORT_NOT_QUALIFIED');rows,bounds=v.problem(dict(problem=p))
    if all(v.number(x)==0 for x in q):
        v.need(s['reason']=='ZERO_DIRECTION'and s['U']==[0.,0.]and len(s['weights'])==len(rows)and all(v.number(x)==0 for x in s['weights']),'ZERO_SUPPORT');return F(0)
    v.need(s['numeric_gate']is True,'NUMERIC_GATE');lower=v.lower_witness(p,q,s['point'],s['witness']);v.inside(lower,s['L']);v.need(s['L']==s['witness']['value'],'LOWER_IDENTITY')
    _,b,c=v.sums(rows,bounds,s);exact=b+sum((abs(v.number(x)-y)for x,y in zip(q,c)),F(0));upper=v.number(s['U'][1])
    v.need(v.number(s['U'][0])<=upper and upper>=exact,'ORIGINAL_RESIDUAL_OUTER')
    v.need(upper-v.number(s['L'][0])<=v.number(1e-9*max(1.,abs(s['L'][0]))),'ORIGINAL_RUNTIME_GAP');return upper


def batch(p,queries,r):
    groups=grouping(queries);anchors=[g[len(g)//2]for g in groups];v.need(r['anchor_query_ids']==anchors,'FIXED_MEDIAN_ANCHORS')
    v.need(len(r['supports'])==len(queries),'SUPPORT_COVERAGE');nonzero=sum(any(q!=0 for q in queries[k]['q'])for k in anchors)
    v.need(r['nonzero_anchors']==nonzero,'ACTUAL_ANCHOR_COUNT')
    # 正常锚点后必须完成全部有限转移；若锚点失败不得补求解。
    anchor_valid=all(r['supports'][k]['valid']is True for k in anchors)
    attempted=sum(s['transferred']is True for s in r['supports']);expected=sum(len(g)-1 for g in groups)
    v.need(r['transfer_attempts']==attempted and attempted<=expected and (anchor_valid or attempted==0),'TRANSFER_COUNT_OR_FALLBACK')
    if r['valid']:v.need(attempted==expected,'PARTIAL_BATCH_CANNOT_PASS')
    proofs=[]
    for g,anchor in zip(groups,anchors):
        for k in g:
            s=r['supports'][k];v.need(s['query_id']==k and s['q']==queries[k]['q']and s['anchor_query_id']==anchor,'DIRECTION_OR_ANCHOR_IDENTITY')
            v.need(type(s['transferred'])is bool and (k!=anchor or not s['transferred']),'TRANSFER_FLAG')
            if s['transferred']:v.need(s['iterations']==0 and s['point']==r['supports'][anchor]['point'],'COMMON_RAW_NO_EXTRA_SOLVE')
            elif k!=anchor:v.need(s['valid']is False,'UNATTEMPTED_CANNOT_PASS')
            proof=dict(query=k,pass_math=False,reason=s['reason']);proofs.append(proof)
            if not s['valid']:continue
            try:support(p,queries[k]['q'],s);proof['pass_math']=True
            except(ValueError,KeyError,TypeError,IndexError)as error:proof['reason']=str(error)
    v.need(type(r['valid'])is bool and all(r[k]is False for k in('source_gate_pass','full_offline_goal_pass')),'BATCH_SCOPE')
    return sorted(proofs,key=lambda p:p['query'])


def verify_synthetic(records):
    v.need(len(records)==7,'SYNTHETIC_COVERAGE');total=0;qualified=0
    for id,r in enumerate(records[:6]):
        v.need(r['record']=='joint_synthetic_case'and r['id']==id,'SYNTHETIC_ID');p,_=v.expected(1 if id==1 else 0)
        if id==4:p['b'][1]=-.75
        if id==5:p['b'][1]=-.1
        qs=[]
        if id!=4:
            for k in range(7):
                sign=-1 if id==3 else 1;q=[1.]*p['columns'];q[1]=(k-3)*.1 if id==2 else 1.+k*.01;q=[x*sign for x in q]
                qs.append(dict(id=k,q=q,context=dict(kind='future',derivative=0,sign=sign,tau=.1+.01*k)))
        v.need(r['problem']==p and r['queries']==qs,'SYNTHETIC_ORIGINAL_INPUT');proofs=batch(p,qs,r);total+=len(qs);qualified+=sum(x['pass_math']for x in proofs)
        v.need(r['valid']is(id not in(2,4)),'EXPECTED_SYNTHETIC_GATE')
        if id!=2:v.need(all(x['pass_math']for x in proofs),'SYNTHETIC_MATH')
        else:v.need(any(not x['pass_math']for x in proofs),'CROSS_FACE_MUST_REJECT')
        rows,bounds=v.problem(r);ph=r['phase']
        if id!=4:v.need(ph['state']==1,'NONEMPTY');v.strict_point(rows,bounds,ph['point'])
        else:
            v.need(ph['state']==-1,'EMPTY_PHASE');w,b,c=v.sums(rows,bounds,ph);si=sum(w[:len(p['b'])],F(0));v.inside(si,ph['S_I'])
            exact=(-b-sum(map(abs,c),F(0)))/si;v.need(F(1e-10)<v.number(ph['D'][0])<=exact,'EMPTY_PHASE_OUTER')
    wire=records[-1];v.need(wire['record']=='wire_types'and type(wire['integer'])is int and type(wire['float'])is float and wire['float']==1.,'WIRE_NUMBER_TYPES')
    v.need(struct.pack('>d',wire['negative_zero'])==bytes.fromhex('8000000000000000')and struct.pack('>d',wire['tiny'])==bytes.fromhex('0000000000000001'),'WIRE_FLOAT_BITS')
    v.need(wire['string']=='你好'and wire['bool']is True and wire['null']is None,'WIRE_OTHER_TYPES')
    return dict(pass_synthetic_math=True,cases=6,supports=total,qualified=qualified,wire_exact_types_and_values=True,source_gate_pass=False,full_offline_goal_pass=False)


def verify_screen(inputs,records,bank,receipt):
    v.need(len(inputs)==7 and len(records)==13,'COMPLETE_SCREEN');lowers={(x['case_id'],x['query_id']):x for x in bank['witnesses']}
    v.need(len(lowers)==120 and bank['all_lower_witnesses_certified']is True,'FROZEN_L_COVERAGE');all_valid=True;timely=True;all_proofs=[];accepted=returned=anchors=transfers=0
    for id in range(6):
        case=json.loads(inputs[id]);r,t=records[2*id:2*id+2];v.need(r['record']=='batch_screen_result'and r['id']==case['id']==t['id']==id and t['record']=='batch_screen_timing','CASE_ORDER')
        v.need(r['input_literal'].encode()==inputs[id]and type(r['revision'])is int and r['revision']==case['rhs_revision'],'LITERAL_VERSION');v.need(case['model_index']==[0,1,78,96,107,268][id]and case['frame_id']==193 and case['current_time']==case['origin']==1009.65 and case['model_reference']==1000.,'CLOCK_MODELS')
        v.need(r['adoptable']is False and t['adoptable']is False,'ADOPTION_SCOPE');v.need(0<=v.number(r['math_s'])<=v.number(t['case_through_result_flush_s']),'COMPLETE_CASE_CLOCK')
        timely&=t['late']is False and v.number(t['case_through_result_flush_s'])<F(.05);all_valid&=r['valid']
        p=case['problem'];rows,bounds=v.problem(case);digest=hashlib.sha256(b''.join(struct.pack('<d',float(x))for x in p['a']+p['b'])).hexdigest();v.need(digest==case['matrix_sha256'],'MATRIX_SHA')
        proofs=batch(p,case['queries'],r);anchors+=r['nonzero_anchors'];transfers+=r['transfer_attempts']
        v.need(type(r['anchor_factorizations'])is int and type(r['lift_factorizations'])is int and 0<=r['anchor_factorizations']<=60*r['nonzero_anchors']and 0<=r['lift_factorizations']<=2,'REAL_FACTORIZATION_COUNTS')
        for k,(q,s,proof)in enumerate(zip(case['queries'],r['supports'],proofs)):
            w=lowers[(id,k)];v.need(w['q']==q['q']and w['matrix_sha256']==digest,'LOWER_IDENTITY');point=list(map(F,w['point_exact']));v.strict_point_exact(rows,bounds,point)
            lower=sum((F(a)*x for a,x in zip(q['q'],point)),F(0));v.need(lower==F(w['lower_exact']),'FROZEN_L_VALUE')
            proof['case']=id;accepted+=s['valid'];returned+=s['returned'];all_proofs.append(proof)
            if proof['pass_math']:
                gap=v.number(s['U'][1])-lower;proof['gap_exact']=str(gap)
                if not 0<=gap<=F(1e-7)*max(F(1),abs(lower)):proof.update(pass_math=False,reason='FROZEN_L_TIGHTNESS')
    v.need(json.loads(inputs[-1])==dict(record='battery_preparation_summary',cases=6,queries=120,phase_cases=0),'ORIGINAL_SUMMARY')
    summary=records[-1];v.need(summary['record']=='batch_screen_summary'and summary['cases']==6 and summary['obligations']==120 and summary['accepted']==accepted and summary['returned']==returned and summary['all_batches_valid_and_ontime']==(all_valid and timely),'SUMMARY')
    v.need(all(summary[k]is False for k in('adoptable','source_gate_pass','full_offline_goal_pass')),'SUMMARY_SCOPE')
    math=all(x['pass_math']for x in all_proofs);cost=timely and type(receipt['parent_outer_ns'])is int and 0<receipt['parent_outer_ns']<=25000000
    work=anchors==42 and transfers==72
    process_ok=type(receipt.get('exit_code'))is int and receipt['exit_code']==0 and receipt.get('protected_unchanged')is True
    return dict(pass_math=math,pass_cost=cost,pass_work_reduction=work,pass_screen=math and cost and work and all_valid and process_ok,
        nonzero_anchors=anchors,transfer_attempts=transfers,accepted=accepted,returned=returned,proofs=all_proofs,source_gate_pass=False,full_offline_goal_pass=False)


def main():
    p=argparse.ArgumentParser();p.add_argument('--raw',type=Path,required=True);p.add_argument('--report',type=Path,required=True)
    for k in('inputs','lowers','receipt'):p.add_argument('--'+k,type=Path)
    a=p.parse_args();raw=a.raw.read_bytes();records=frames(raw)
    if a.inputs:
        inputs=a.inputs.read_bytes();lowers=a.lowers.read_bytes();v.need(hashlib.sha256(inputs).hexdigest()==INPUT_SHA and hashlib.sha256(lowers).hexdigest()==LOWER_SHA,'FROZEN_INPUTS')
        report=verify_screen(inputs.splitlines(),records,json.loads(lowers),json.loads(a.receipt.read_bytes()))
    else:report=verify_synthetic(records)
    report['raw_sha256']=hashlib.sha256(raw).hexdigest();v.need(a.raw.read_bytes()==raw,'RAW_CHANGED')
    with a.report.open('x')as f:json.dump(report,f,indent=2);f.write('\n')
    print(json.dumps({k:v for k,v in report.items()if k!='proofs'}));return 0 if report.get('pass_screen',report.get('pass_synthetic_math'))else 1


if __name__=='__main__':raise SystemExit(main())
