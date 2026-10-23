"""Exact original-row and recorded-LLT analysis. No solver or iteration replay."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import struct

CASE_FILE_SHA='9e0c03088a84e3b0da9d536a716f5e6d27514249581c913829e5c41970490857'


def need(ok,reason):
    if not ok:raise ValueError(reason)


def number(x):
    need(type(x)in(int,float)and math.isfinite(x),'FINITE_NUMBER');return float(x)


def bits(x):return struct.pack('<d',number(x))


def matrix(record,name,rows,cols,nonfinite=False):
    x=record[name];need(type(x)is dict and type(x['rows'])is int and type(x['columns'])is int and x['rows']==rows and x['columns']==cols,'MATRIX_SHAPE:'+name)
    need(type(x['values'])is list and len(x['values'])==rows*cols,'MATRIX_COVERAGE:'+name)
    labels={'NaN':float('nan'),'+Infinity':float('inf'),'-Infinity':float('-inf')}
    values=[labels[v]if nonfinite and type(v)is str and v in labels else number(v)for v in x['values']]
    return [values[r*cols:(r+1)*cols]for r in range(rows)]


def same_matrix(actual,expected,name):
    need(len(actual)==len(expected)and all(len(a)==len(b)for a,b in zip(actual,expected)),'MATRIX_DIMENSION:'+name)
    need(all(bits(a)==bits(b)for aa,bb in zip(actual,expected)for a,b in zip(aa,bb)),'MATRIX_IDENTITY:'+name)


def residual_inside(actual,exact,terms,count):
    # 至多2p+4次运算，γ界兼容不同求和结合次序；绝对项覆盖次正规舍入。
    eps=F(1,2**53);k=2*count+4;gamma=k*eps/(1-k*eps)
    error=gamma*sum(map(abs,terms),F(0))+F(k,2**1074)/(1-k*eps)
    need(abs(F(number(actual))-exact)<=error,'RESIDUAL_STATE_OUTSIDE_FORWARD_ERROR')


def determinant(a):return a[0][0]*a[1][1]-a[0][1]*a[1][0]


def analyze(g,d,h,factor):
    need(len(h)==len(factor)==2 and all(len(row)==2 for row in h+factor),'TWO_DIMENSIONAL_LLT')
    if not all(math.isfinite(x)for row in h+factor for x in row)or not all(math.isfinite(x)for x in d):
        return dict(mechanism='NONFINITE_RATIO_OR_MATRIX',mechanism_proved=False)
    need(all(x>=0 for x in d),'NEGATIVE_RATIO')
    exact=[[sum((F(di)*F(row[i])*F(row[j])for row,di in zip(g,d)),F(0))for j in range(2)]for i in range(2)]
    for i in range(2):
        for j in range(2):
            terms=[F(di)*F(row[i])*F(row[j])for row,di in zip(g,d)]
            residual_inside(h[i][j],exact[i][j],terms,len(g))
    det=determinant(exact);effective=[[F(h[0][0]),F(h[1][0])],[F(h[1][0]),F(h[1][1])]];actual_det=determinant(effective)
    report=dict(exact_rounded_ratio_gram=[[str(x)for x in row]for row in exact],exact_gram_det=str(det),
        recorded_effective_H_det=str(actual_det),recorded_upper_minus_lower_exact=str(F(h[0][1])-F(h[1][0])),
        formation_error_exact=[[str(F(h[i][j])-exact[i][j])for j in range(2)]for i in range(2)],
        mechanism_proved=False,condition_is_not_original_unscaled_LP=True)
    if det>0 and exact[0][0]>0:
        trace=exact[0][0]+exact[1][1];report.update(condition_lower_exact=str(trace*trace/(4*det)),condition_upper_exact=str(trace*trace/det))
    if h[0][0]<=0:
        report.update(replayed_failed_pivot=0,replayed_pivot=h[0][0]);same_matrix(factor,h,'FACTOR_BEFORE_FIRST_PIVOT')
    else:
        l00=math.sqrt(h[0][0]);l10=h[1][0]/l00;pivot=h[1][1]-l10*l10
        same_matrix([[factor[0][0],factor[1][0],factor[1][1],factor[0][1]]],[[l00,l10,h[1][1],h[0][1]]],'EIGEN_UNBLOCKED_FACTOR')
        report.update(replayed_failed_pivot=1,replayed_pivot=pivot)
        if pivot>0:report['mechanism']='UNEXPLAINED_LLT_FAILURE';return report
    if det>0 and exact[0][0]>0:
        report['mechanism']='GRAM_FORMATION_LOST_SPD'if actual_det<=0 or effective[0][0]<=0 else'LLT_ROUNDING_BREAKDOWN'
        report['mechanism_proved']=True
    elif any(x==0 for x in d):report['mechanism']='ROUNDED_RATIO_RANK_LOSS'
    else:report['mechanism']='EXACT_ROUNDED_RATIO_GRAM_NOT_SPD'
    return report


def verify(literal,result,trace):
    case=json.loads(literal);p=case['problem'];n=p['columns'];m=len(p['b']);rows=m+4
    need(type(n)is int and n==2 and len(p['a'])==2*m and m<=2048,'ORIGINAL_SHAPE')
    need(case['id']==case['model_index']==0 and case['kind']=='state_193'and case['frame_id']==193 and case['origin']==case['current_time']==1009.65 and case['model_reference']==case['spec']['reference']==case['spec']['first']==1000.,'ORIGINAL_CLOCK_AND_IDENTITY')
    need(len(case['queries'])==20 and all(type(x['id'])is int and x['id']==k for k,x in enumerate(case['queries'])),'ALL_TWENTY_DIRECTIONS')
    digest=hashlib.sha256(b''.join(bits(x)for x in p['a']+p['b'])).hexdigest();need(digest==case['matrix_sha256'],'ORIGINAL_MATRIX_SHA')
    need(result['record']=='case0_diagnostic_result'and result['input_literal'].encode()==literal and type(result['revision'])is int and result['revision']==case['rhs_revision'],'ACTUAL_INPUT_LITERAL')
    need(result['valid']is False and result['reason']=='LLT_FAILURE'and result['returned']==0,'ORIGINAL_FAILURE_REPRODUCED')
    need(trace['record']=='case0_llt_failure'and type(trace['lane'])is int and 0<=trace['lane']<20 and type(trace['iteration'])is int and 0<=trace['iteration']<60,'TRACE_CONTEXT')
    need(type(trace['factor_info'])is int and trace['factor_info']==1 and trace['nearest']is True and type(trace['mxcsr'])is int and trace['mxcsr']&0xe040==0,'LLT_OR_ROUNDING_ENVIRONMENT')
    need(all(record[k]is False for record in(result,trace)for k in('adoptable','source_gate_pass','full_offline_goal_pass')),'SCOPE')
    original=[[number(x)for x in p['a'][2*i:2*i+2]]for i in range(m)]+[[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]]
    bounds=list(map(number,p['b']))+[1.]*4;rho=[1./max(1.,abs(b),*(abs(x)for x in row))for row,b in zip(original,bounds)]
    g=[[x*r for x in row]for row,r in zip(original,rho)];h=[b*r for b,r in zip(bounds,rho)]
    same_matrix(matrix(trace,'G_original',rows,2),original,'ORIGINAL_A_BOX');same_matrix(matrix(trace,'h_original',rows,1),[[x]for x in bounds],'ORIGINAL_B_BOX')
    same_matrix(matrix(trace,'rho',rows,1),[[x]for x in rho],'SCALE');same_matrix(matrix(trace,'G',rows,2),g,'PREPARED_G');same_matrix(matrix(trace,'h',rows,1),[[x]for x in h],'PREPARED_H')
    q=case['queries'][trace['lane']]['q'];same_matrix([trace['q']],[q],'DIRECTION')
    c=[x[0]for x in matrix(trace,'c',2,1)];same_matrix([c],[[-number(x)for x in q]],'OBJECTIVE')
    x=[z[0]for z in matrix(trace,'x',2,1)];s=[z[0]for z in matrix(trace,'s',rows,1)];w=[z[0]for z in matrix(trace,'w',rows,1)]
    need(min(s)>0 and min(w)>0,'POSITIVE_INTERIOR_STATE');d=[z[0]for z in matrix(trace,'diagonal',rows,1,True)]
    for wi,si,di in zip(w,s,d):
        expected=wi/si
        need((math.isinf(expected)and di==expected)or bits(di)==bits(expected),'ACTUAL_WEIGHT_RATIO')
    rp=[z[0]for z in matrix(trace,'rp',rows,1)];rd=[z[0]for z in matrix(trace,'rd',2,1)]
    for i,row in enumerate(g):
        terms=[F(a)*F(b)for a,b in zip(row,x)]+[F(s[i]),-F(h[i])];residual_inside(rp[i],sum(terms,F(0)),terms,2)
    for j in range(2):
        terms=[F(row[j])*F(wi)for row,wi in zip(g,w)]+[F(c[j])];residual_inside(rd[j],sum(terms,F(0)),terms,rows)
    available=[];seen=set();need(type(trace['available_points'])is list,'AVAILABLE_POINT_LIST')
    for point in trace['available_points']:
        k=point['query_id'];need(type(k)is int and 0<=k<20 and k not in seen and point['done']is True and type(point['iterations'])is int and 0<=point['iterations']<=trace['iteration'],'AVAILABLE_POINT_CONTEXT');seen.add(k)
        need(type(point['point'])is list and len(point['point'])==2,'AVAILABLE_POINT_SHAPE');u=list(map(number,point['point']))
        slacks=[F(b)-sum((F(a)*F(z)for a,z in zip(row,u)),F(0))for row,b in zip(original,bounds)]
        need(min(slacks)>=0,'AVAILABLE_POINT_OUTSIDE_ORIGINAL_P');available.append(dict(query_id=k,min_slack_exact=str(min(slacks))))
    report=analyze(g,d,matrix(trace,'H',2,2,True),matrix(trace,'factor_raw',2,2,True))
    report.update(pass_identity_and_state=True,case_id=0,lane=trace['lane'],iteration=trace['iteration'],rows=rows,
        all_original_constraints_and_twenty_q_unchanged=True,no_new_solver_or_GT=True,old_screen_status_unchanged='STOP',
        available_points_checked=available,source_gate_pass=False,full_offline_goal_pass=False)
    return report


def main():
    p=argparse.ArgumentParser()
    for k in('input','stdout','stderr','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();files={k:getattr(a,k).read_bytes()for k in('input','stdout','stderr')};need(hashlib.sha256(files['input']).hexdigest()==CASE_FILE_SHA,'FROZEN_CASE_FILE')
    need(all(len(x.splitlines())==1 for x in files.values()),'ONE_INPUT_ONE_RESULT_ONE_TRACE')
    report=verify(files['input'].splitlines()[0],json.loads(files['stdout']),json.loads(files['stderr']));report['inputs_sha256']={k:hashlib.sha256(v).hexdigest()for k,v in files.items()}
    need(all(getattr(a,k).read_bytes()==v for k,v in files.items()),'ORIGINALS_CHANGED')
    with a.output.open('x')as out:json.dump(report,out,indent=2,allow_nan=False);out.write('\n')
    print(json.dumps({k:v for k,v in report.items()if k not in('exact_rounded_ratio_gram','formation_error_exact')},allow_nan=False))
    return 0 if report['mechanism_proved']else 1


if __name__=='__main__':raise SystemExit(main())
