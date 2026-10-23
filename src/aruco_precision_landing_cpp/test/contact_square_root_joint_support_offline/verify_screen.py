"""Fixed original six-model batch screen; exact original P and frozen L only."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import struct
import verify_synthetic as v

INPUT_SHA='52e3d8225fc5b93289d212ce1cb2d5828128d95dfc75eedc5e34a1f49231bcec'
LOWER_SHA='408e55fc1ce6a8f4cea102c026efd6d343dcc3fb935fd24c6a8b0faecaa74456'


def verify(inputs,records,bank,receipt):
    v.need(len(inputs)==7 and len(records)==13,'COMPLETE_STREAM');lowers={}
    for w in bank['witnesses']:
        key=(w['case_id'],w['query_id']);v.need(key not in lowers,'DUPLICATE_LOWER');lowers[key]=w
    v.need(len(lowers)==120 and bank['all_lower_witnesses_certified']is True,'FROZEN_LOWER_COVERAGE')
    proofs=[];accepted=0;returned=0;all_valid=True;all_timing=True
    for id in range(6):
        literal=inputs[id];case=json.loads(literal);r,t=records[2*id:2*id+2]
        v.need(r['record']=='batch_screen_result'and r['id']==case['id']==t['id']==id and t['record']=='batch_screen_timing','CASE_ORDER')
        v.need(r['input_literal'].encode()==literal and type(r['revision'])is int and r['revision']==case['rhs_revision'],'LITERAL_OR_REVISION')
        v.need(case['model_index']==[0,1,78,96,107,268][id]and case['kind']=='state_193'and case['frame_id']==193 and case['current_time']==case['origin']==1009.65 and case['model_reference']==1000.,'ORIGINAL_CLOCK_MODEL')
        v.need(type(r['valid'])is bool and type(t['late'])is bool,'RESULT_FLAG');all_valid&=r['valid']
        v.need(all(r[k]is False for k in('adoptable','source_gate_pass','full_offline_goal_pass'))and t['adoptable']is False,'SCOPE')
        v.need(0<=v.number(r['math_s'])<=v.number(t['case_through_result_flush_s']),'CASE_TIMING_COVERAGE')
        all_timing&=not t['late']and v.number(t['case_through_result_flush_s'])<F(.05)
        rows,bounds=v.problem(dict(problem=case['problem']));p=case['problem'];n=p['columns']
        digest=hashlib.sha256(b''.join(struct.pack('<d',float(x))for x in p['a']+p['b'])).hexdigest();v.need(digest==case['matrix_sha256'],'ORIGINAL_MATRIX_SHA')
        v.need(len(case['queries'])==len(r['supports'])==20,'QUERY_COVERAGE')
        for k,(q,s)in enumerate(zip(case['queries'],r['supports'])):
            v.need(q['id']==s['query_id']==k and json.dumps(q['q'])==json.dumps(s['q']),'DIRECTION_IDENTITY')
            w=lowers[(id,k)];v.need(w['matrix_sha256']==digest and w['q']==q['q'],'LOWER_IDENTITY')
            point=[F(x)for x in w['point_exact']];v.need(len(point)==n,'LOWER_DIMENSION')
            v.need(all(sum((a*x for a,x in zip(row,point)),F(0))<=b for row,b in zip(rows,bounds)),'LOWER_ORIGINAL_FULL_P')
            lower=sum((v.number(a)*x for a,x in zip(q['q'],point)),F(0));v.need(lower==F(w['lower_exact']),'FROZEN_LOWER_VALUE')
            v.need(type(s['valid'])is bool and type(s['returned'])is bool,'SUPPORT_FLAG');accepted+=s['valid'];returned+=s['returned']
            proof=dict(case=id,query=k,pass_math=False,reason=s['reason']);proofs.append(proof)
            if not s['valid']:continue
            try:
                v.need(s['returned']and type(s['iterations'])is int and 0<=s['iterations']<=60,'ITERATION_GUARD')
                if all(x==0 for x in q['q']):
                    v.need(s['reason']=='ZERO_DIRECTION'and len(s['weights'])==len(rows)and all(v.number(x)==0 for x in s['weights'])and s['U']==[0.,0.],'ZERO_SUPPORT')
                else:
                    v.need(s['numeric_gate']is True,'ORIGINAL_NUMERIC_GATE');local=v.lower_witness(p,q['q'],s['point'],s['witness']);v.inside(local,s['L']);v.need(s['L']==s['witness']['value'],'LOWER_IDENTITY');_,rhs,c=v.sums(rows,bounds,s)
                    exact=rhs+sum((abs(v.number(a)-b)for a,b in zip(q['q'],c)),F(0))
                    v.need(v.number(s['U'][0])<=v.number(s['U'][1])and v.number(s['U'][1])>=exact,'ORIGINAL_RESIDUAL_OUTER');v.need(v.number(s['U'][1])-v.number(s['L'][0])<=v.number(1e-9*max(1.,abs(s['L'][0]))),'ORIGINAL_RUNTIME_GAP')
                upper=v.number(s['U'][1]);gap=upper-lower;tolerance=F(1e-7)*max(F(1),abs(lower))
                proof.update(gap_exact=str(gap),lower_exact=str(lower),tolerance_exact=str(tolerance));v.need(0<=gap<=tolerance,'FIXED_TIGHTNESS')
                proof['pass_math']=True
            except(ValueError,KeyError,TypeError,IndexError)as e:proof['reason']=str(e)
    v.need(json.loads(inputs[-1])==dict(record='battery_preparation_summary',cases=6,queries=120,phase_cases=0),'INPUT_SUMMARY')
    summary=records[-1];v.need(summary['record']=='batch_screen_summary'and summary['cases']==6 and summary['obligations']==120 and summary['accepted']==accepted and summary['returned']==returned,'COMPLETE_SUMMARY')
    v.need(summary['all_batches_valid_and_ontime']==(all_valid and all_timing)and all(summary[k]is False for k in('adoptable','source_gate_pass','full_offline_goal_pass')),'SUMMARY_GATE')
    math=all(x['pass_math']for x in proofs);cost=all_timing and type(receipt['parent_outer_ns'])is int and 0<receipt['parent_outer_ns']<=25000000
    return dict(pass_math=math,pass_cost=cost,all_batches_valid=all_valid,pass_screen=math and cost and all_valid,cases=6,queries=120,returned=returned,accepted=accepted,
        fixed_L_full_P_checked=120,proofs=proofs,source_gate_pass=False,full_offline_goal_pass=False)


def main():
    p=argparse.ArgumentParser()
    for k in('inputs','raw','lowers','receipt','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();files={k:getattr(a,k).read_bytes()for k in('inputs','raw','lowers','receipt')}
    v.need(hashlib.sha256(files['inputs']).hexdigest()==INPUT_SHA and hashlib.sha256(files['lowers']).hexdigest()==LOWER_SHA,'FROZEN_INPUTS')
    report=verify(files['inputs'].splitlines(),[json.loads(x)for x in files['raw'].splitlines()],json.loads(files['lowers']),json.loads(files['receipt']))
    report['inputs_sha256']={k:hashlib.sha256(x).hexdigest()for k,x in files.items()};v.need(all(getattr(a,k).read_bytes()==x for k,x in files.items()),'INPUTS_CHANGED')
    with a.output.open('x')as out:json.dump(report,out,indent=2);out.write('\n')
    print(json.dumps({k:v for k,v in report.items()if k!='proofs'}));return 0 if report['pass_screen']else 1


if __name__=='__main__':raise SystemExit(main())
