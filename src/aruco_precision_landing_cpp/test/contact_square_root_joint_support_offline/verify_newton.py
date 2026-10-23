"""Exact original w/s Newton/KKT reader, no QR/solver/LP replay."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path

TRACE_SHA='225445d5b389f90eaadc54826ddc1cd696b8f205ad86d756c193154bf68e1501'
LIMIT=F(1e-12)


def need(ok,reason):
    if not ok:raise ValueError(reason)


def number(x):
    need(type(x)in(int,float)and math.isfinite(x),'FINITE_NUMBER');return F(x)


def vector(raw,n):
    need(type(raw)is list and len(raw)==n,'VECTOR_SHAPE');return list(map(number,raw))


def matrix(r,m,n):
    need(type(r)is dict and type(r['rows'])is int and r['rows']==m and type(r['columns'])is int and r['columns']==n,'MATRIX_DIMENSION')
    values=vector(r['values'],m*n);return [values[i*n:(i+1)*n]for i in range(m)]


def norm(x):return max(map(abs,x),default=F(0))


def matnorm(a):return max((sum(map(abs,row),F(0))for row in a),default=F(0))


def matvec(a,x):return [sum((ai*xi for ai,xi in zip(row,x)),F(0))for row in a]


def transpose(a):return [list(row)for row in zip(*a)]


def rational(x):return dict(numerator_hex=hex(x.numerator),denominator_hex=hex(x.denominator),approx=float(x))


def check(g,s,w,rp,rd,rc,dx,ds,dw):
    m=len(g);n=len(g[0]);need(m>=n and len(s)==len(w)==len(rp)==len(rc)==len(ds)==len(dw)==m and len(rd)==len(dx)==n,'KKT_SHAPE')
    need(min(s)>0 and min(w)>0,'POSITIVE_STATE');gt=transpose(g);d=[wi/si for wi,si in zip(w,s)]
    h=[[sum((d[k]*g[k][i]*g[k][j]for k in range(m)),F(0))for j in range(n)]for i in range(n)]
    t=[rci/si-di*rpi for rci,si,di,rpi in zip(rc,s,d,rp)]
    rhs=[a-b for a,b in zip(matvec(gt,t),rd)];hx=matvec(h,dx)
    eliminated=norm([a-b for a,b in zip(hx,rhs)])/max(F(1),matnorm(h)*norm(dx)+norm(rhs))
    primal=norm([a+b+c for a,b,c in zip(matvec(g,dx),ds,rp)])/max(F(1),matnorm(g)*norm(dx)+norm(ds)+norm(rp))
    dual=norm([a+b for a,b in zip(matvec(gt,dw),rd)])/max(F(1),matnorm(gt)*norm(dw)+norm(rd))
    comp=norm([si*dwi+wi*dsi+rci for si,dwi,wi,dsi,rci in zip(s,dw,w,ds,rc)])/max(F(1),norm(s)*norm(dw)+norm(w)*norm(ds)+norm(rc))
    errors=dict(eliminated=eliminated,primal=primal,dual=dual,complementarity=comp)
    return dict(pass_newton=all(x<=LIMIT for x in errors.values()),scaled_backward_errors={k:rational(v)for k,v in errors.items()},
        threshold=rational(LIMIT),original_exact_weight_ratio=True)


def verify(input_bytes,output_bytes,trace_bytes):
    need(hashlib.sha256(trace_bytes).hexdigest()==TRACE_SHA,'FROZEN_DIAGNOSTIC_TRACE')
    need(len(trace_bytes.splitlines())==len(input_bytes.splitlines())==len(output_bytes.splitlines())==1,'SINGLE_STEP_RECORD')
    trace=json.loads(trace_bytes);r=json.loads(input_bytes);out=json.loads(output_bytes)
    expected=dict(record='recorded_affine_input',trace_sha256=TRACE_SHA,**{k:trace[k]for k in('G','s','w','rp','rd')})
    need(r==expected,'ORIGINAL_DIAGNOSTIC_STATE');need(out['record']=='recorded_affine_result'and out['input_literal'].encode()==input_bytes.rstrip(b'\n'),'INPUT_LITERAL')
    need(all(out[k]is False for k in('adoptable','source_gate_pass','full_offline_goal_pass')),'SCOPE')
    m=r['G']['rows'];n=r['G']['columns'];need(m==350 and n==2 and trace['lane']==10 and trace['iteration']==27,'FAILURE_CONTEXT')
    g=matrix(r['G'],m,n);s=[x[0]for x in matrix(r['s'],m,1)];w=[x[0]for x in matrix(r['w'],m,1)]
    rp=[x[0]for x in matrix(r['rp'],m,1)];rd=[x[0]for x in matrix(r['rd'],n,1)];rc=vector(out['rc'],m)
    need(rc==[F(float(si)*float(wi))for si,wi in zip(s,w)],'ORIGINAL_BINARY64_AFFINE_PRODUCT')
    report=check(g,s,w,rp,rd,rc,vector(out['dx'],n),vector(out['ds'],m),vector(out['dw'],m))
    report.update(case_id=0,lane=10,iteration=27,linear_steps=1,LP_iterations=0,source_gate_pass=False,full_offline_goal_pass=False)
    return report


def main():
    p=argparse.ArgumentParser()
    for k in('input','output','trace','report'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();data={k:getattr(a,k).read_bytes()for k in('input','output','trace')};report=verify(**{k+'_bytes':v for k,v in data.items()})
    report['inputs_sha256']={k:hashlib.sha256(v).hexdigest()for k,v in data.items()}
    need(all(getattr(a,k).read_bytes()==v for k,v in data.items()),'INPUTS_CHANGED')
    with a.report.open('x')as out:json.dump(report,out,indent=2);out.write('\n')
    print(json.dumps(dict(pass_newton=report['pass_newton'],errors={k:v['approx']for k,v in report['scaled_backward_errors'].items()},source_gate_pass=False)))
    return 0 if report['pass_newton']else 1


if __name__=='__main__':raise SystemExit(main())
