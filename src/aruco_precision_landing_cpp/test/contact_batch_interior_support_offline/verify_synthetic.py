"""Independent Fraction reader of the fixed analytic batch-IPM cases; no solver."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path


def need(ok,reason):
    if not ok:raise ValueError(reason)


def number(x):
    need(type(x)in(int,float)and math.isfinite(x),'FINITE_NUMBER');return F(x)


def inside(x,interval):
    need(type(interval)is list and len(interval)==2,'INTERVAL_SHAPE')
    need(number(interval[0])<=x<=number(interval[1]),'EXACT_VALUE_OUTSIDE')


def problem(raw):
    p=raw['problem'];n=p['columns'];need(type(n)is int and n in(2,7),'DIMENSION')
    need(len(p['a'])==n*len(p['b']),'MATRIX_SHAPE');rows=[list(map(number,p['a'][i:i+n]))for i in range(0,len(p['a']),n)]
    bounds=list(map(number,p['b']))
    for j in range(n):
        for sign in(1,-1):rows.append([F(sign*(j==k))for k in range(n)]);bounds.append(F(1))
    return rows,bounds


def strict_point(rows,bounds,point):
    need(type(point)is list and len(point)==len(rows[0]),'POINT_SHAPE');p=list(map(number,point))
    need(all(sum((a*x for a,x in zip(row,p)),F(0))<=b for row,b in zip(rows,bounds)),'ORIGINAL_POINT_INFEASIBLE');return p


def sums(rows,bounds,proof):
    weights=proof['weights'];need(type(weights)is list and len(weights)==len(rows),'WEIGHT_COVERAGE')
    w=list(map(number,weights));need(min(w)>=0,'NEGATIVE_MULTIPLIER')
    rhs=sum((x*b for x,b in zip(w,bounds)),F(0));c=[sum((x*row[j]for x,row in zip(w,rows)),F(0))for j in range(len(rows[0]))]
    inside(rhs,proof['B']);need(len(proof['C'])==len(c),'COLUMN_COVERAGE')
    for value,interval in zip(c,proof['C']):inside(value,interval)
    return w,rhs,c


def expected(id):
    n=7 if id==1 else 2;p=dict(columns=n,a=[],b=[])
    for j in range(n):
        for sign in(1,-1):p['a'].extend([float(sign*(j==k))for k in range(n)]);p['b'].append(.5)
    qs=[]
    if id<=1:
        for j in range(n):
            for sign in(1,-1):qs.append([float(sign*(j==k))for k in range(n)])
    if id in(2,3):p['b'][1]=-.1
    if id==2:qs=[[1.,1.],[-1.,0.]]
    if id in(4,6):p['b'][1]=-.75
    if id==5:
        for r in range(4):
            scale=1e-6 if r%2 else 1e6;p['b'][r]*=scale
            for j in range(2):p['a'][2*r+j]*=scale
        qs=[[1.,-1.]]
    if id==6:qs=[[0.,0.]]
    if id==7:p['b'][0]=p['b'][1]=0.
    return p,qs


def verify(records):
    need(len(records)==9,'RECORD_COVERAGE');proofs=[];total=0
    for id,r in enumerate(records[:8]):
        p,qs=expected(id);need(r['id']==id and type(r['revision'])is int and r['revision']==1,'CASE_IDENTITY')
        need(json.dumps(r['problem'],sort_keys=True)==json.dumps(p,sort_keys=True)and json.dumps(r['queries'])==json.dumps(qs),'ORIGINAL_ANALYTIC_INPUT');rows,bounds=problem(r)
        need(r['valid']is(id not in(4,6,7)),'EXPECTED_CLASSIFICATION')
        need(all(r[k]is False for k in('actual_physical_input_read','source_gate_pass','full_offline_goal_pass')),'SCOPE')
        need(len(r['supports'])==len(qs),'SUPPORT_COVERAGE');total+=len(qs)
        for k,(q,s)in enumerate(zip(qs,r['supports'])):
            need(s['valid']is True and type(s['iterations'])is int and 0<=s['iterations']<=60,'SUPPORT_STATUS')
            if id==6:
                need(s['reason']=='ZERO_DIRECTION'and len(s['weights'])==len(rows)and all(number(x)==0 for x in s['weights'])and s['U']==[0.,0.],'ZERO_SUPPORT');continue
            point=strict_point(rows,bounds,s['point']);_,rhs,c=sums(rows,bounds,s);q=list(map(number,q))
            exact=rhs+sum((abs(a-b)for a,b in zip(q,c)),F(0));need(type(s['U'])is list and len(s['U'])==2 and number(s['U'][0])<=number(s['U'][1]),'UPPER_INTERVAL')
            need(number(s['U'][1])>=exact,'SUPPORT_OUTER')
            lower=sum((a*x for a,x in zip(q,point)),F(0));inside(lower,s['L'])
            analytic=F(1)if id==5 or id==2 and k==0 else -number(.1)if id==2 else F(1,2)
            gap=number(s['U'][1])-analytic;need(0<=gap<=F(1e-7)*max(F(1),abs(analytic)),'ANALYTIC_TIGHTNESS')
            proofs.append(dict(id=id,query=k,gap_exact=str(gap),nonnegative=True,strict_point=True))
        phase=r['phase'];state=phase['state'];need(type(state)is int and state in(-1,0,1),'PHASE_STATE')
        if id==7:need(state==0,'BOUNDARY_NOT_EMPTY');continue
        need(state==(-1 if id in(4,6)else 1),'PHASE_CLASSIFICATION')
        if state==1:
            strict_point(rows,bounds,phase['point'])
            need(phase['method']==('SUPPORT_POINT'if id==2 else'PHASE_INTERIOR'if id==3 else'CURRENT_FULL_POINT'),'PHASE_METHOD')
            if phase['method']=='SUPPORT_POINT':
                index=phase['support_index'];need(type(index)is int and 0<=index<len(qs)and phase['point']==r['supports'][index]['point'],'FUSED_POINT_IDENTITY')
        else:
            w,rhs,c=sums(rows,bounds,phase);physical=sum(w[:len(p['b'])],F(0));inside(physical,phase['S_I']);need(number(phase['S_I'][0])>0,'PHYSICAL_SUM')
            exact=(-rhs-sum(map(abs,c),F(0)))/physical
            need(F(1e-10)<number(phase['D'][0])<=exact,'EMPTY_OUTER')
    need(total==22 and records[-1]==dict(record='synthetic_summary',requests=8,supports=22,actual_physical_input_read=False,source_gate_pass=False,full_offline_goal_pass=False),'COMPLETE_SUMMARY')
    return dict(pass_synthetic_math=True,requests=8,supports=total,nonzero_support_proofs=proofs,
        no_actual_physical_source_or_GT=True,source_gate_pass=False,full_offline_goal_pass=False)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--raw',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);a=parser.parse_args()
    raw=a.raw.read_bytes();report=verify([json.loads(line)for line in raw.splitlines()]);report['raw_sha256']=hashlib.sha256(raw).hexdigest()
    need(a.raw.read_bytes()==raw,'RAW_CHANGED')
    with a.output.open('x')as out:json.dump(report,out,indent=2);out.write('\n')
    print(json.dumps({k:v for k,v in report.items()if k!='nonzero_support_proofs'}))


if __name__=='__main__':main()
