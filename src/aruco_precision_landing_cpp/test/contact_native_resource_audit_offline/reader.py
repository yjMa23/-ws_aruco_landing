"""Exact full-row certificate/fixed-point audit and conditional prepare budget."""
import argparse
from fractions import Fraction as F
import json
import hashlib
import math
from pathlib import Path
from common import need,select,source,fixture,same


def number(v):
    need(type(v) in (int,float) and math.isfinite(v),'FINITE_NUMBER');return F(v)


def costs(records):
    totals={k:0. for k in ('prepare_s','solve_s','certify_s','total_s')}
    for r in records:
        t={k:float(number(r[k])) for k in totals};need(all(v>=0 for v in t.values()),'NONNEGATIVE_CLOCK')
        need(abs(t['prepare_s']+t['solve_s']+t['certify_s']-t['total_s'])<=1e-12,'COMPLETE_NATIVE_STAGE_CLOCK')
        for k,v in t.items():totals[k]+=v
    need(totals['total_s']>0,'NONZERO_ACTUAL_NATIVE_COST')
    fraction=totals['prepare_s']/totals['total_s'];gate=totals['prepare_s']>=.001 and fraction>=.2
    return dict(totals=totals,prepare_fraction=fraction,accounting_without_prepare_s=totals['solve_s']+totals['certify_s'],
                cost_precondition=gate,scope='held solve/certify cost accounting only; not future runtime/CPU-cache/WCET/source bound')


def strict(p,point):
    n=p['columns'];need(len(point)==n,'STRICT_POINT_SHAPE')
    for i,b in enumerate(p['b']):need(sum((number(a)*x for a,x in zip(p['a'][i*n:(i+1)*n],point)),F(0))<=number(b),'ALL_ORIGINAL_POINT_ROWS')
    need(all(-1<=x<=1 for x in point),'POINT_UNIT_BOX')


def certificate(p,q,r):
    n=p['columns'];need(len(r['dual'])==len(p['b']) and len(r['primal'])==n,'RAW_NATIVE_SHAPE')
    raw=list(map(number,r['dual']));primal=list(map(number,r['primal']));weights=[max(F(0),v) for v in raw]
    columns=[F(0)]*n;rhs=F(0)
    for i,w in enumerate(weights):
        rhs+=w*number(p['b'][i])
        for k in range(n):columns[k]+=w*number(p['a'][i*n+k])
    residual=[number(v)-a for v,a in zip(q,columns)];safe=rhs+sum(map(abs,residual),F(0));bound=number(r['bound'])
    need(bound>=safe,'FULL_ORIGINAL_CERTIFICATE_OUTER')
    violation=max([sum((number(a)*x for a,x in zip(p['a'][i*n:(i+1)*n],primal)),F(0))-number(b) for i,b in enumerate(p['b'])]+[abs(x)-1 for x in primal])
    return dict(negative_duals=sum(v<0 for v in raw),negative_mass=str(-sum((v for v in raw if v<0),F(0))),
                exact_unit_box_residual=str(sum(map(abs,residual),F(0))),certificate_slack=str(bound-safe),numeric_primal_max_violation=str(violation))


def result_state(req,r,p):
    need(type(r['id']) is int and r['id']==req['id'] and r['phase'] is False and type(r['valid']) is bool and type(r['status']) is int and type(r['iterations']) is int and 0<=r['iterations']<=100,'ORIGINAL_RAW_STATUS')
    need(len(r['dual'])==len(p['b']) and len(r['primal'])==p['columns'],'RAW_NATIVE_SHAPE')
    if not r['valid']:
        need(r['bound'] is None,'NO_BOUND_ON_FAILURE');return False
    need(r['status']==0,'STATUS0_ONLY');number(r['bound']);return True


def verify(root,actual):
    original=source(root);expected=select(original);data=json.loads((actual/'manifest.json').read_bytes())
    need(same(data,expected) and (actual/'input.txt').read_bytes()==fixture(expected),'ALL_REAL_INPUTS_NO_ARCHIVED_OPTIMUM')
    records=[json.loads(line,parse_constant=lambda _: (_ for _ in ()).throw(ValueError('nonfinite raw'))) for line in (actual/'raw.jsonl').read_text().splitlines()]
    need(len(records)==132,'ALL132_RAW_REQUESTS');models={m['id']:m for m in data['models']};details=[];failed=[]
    for req,r in zip(data['requests'],records):
        p=models[req['leaf']]['problem']
        if not result_state(req,r,p):failed.append(r['id']);continue
        detail=certificate(p,req['q'],r)
        q=next(q for q in original['groups'][req['group']]['queries'] if q['leaf']==req['leaf']);point=list(map(F,q['point_exact']))
        strict(original['models'][req['leaf']]['problem'],point)
        lower=F(q['constant_exact'])+sum((number(a)*x for a,x in zip(req['q'],point)),F(0));upper=F(q['constant_exact'])+number(r['bound']);gap=upper-lower
        need(gap>=0,'SAME_FIXED_LOWER_COMPATIBLE');detail.update(id=req['id'],leaf=req['leaf'],group=req['group'],gap_exact=str(gap),tight_1e9=gap<=F(1e-9)*max(F(1),abs(lower)));details.append(detail)
    timing=costs(records);process=json.loads((actual/'process.json').read_text());need(process['raw_sha256']==hashlib.sha256((actual/'raw.jsonl').read_bytes()).hexdigest(),'ACTUAL_RAW_IDENTITY');need(process['exit_code']==0 and process['full_parent_s']>=timing['totals']['total_s'],'ACTUAL_FULL_PARENT_NOT_KERNEL')
    return dict(valid_certificates=len(details),failed_ids=failed,all132_valid=not failed,
        all_original_fixed_points_strict=len(details)==132,tight_1e9=sum(d['tight_1e9'] for d in details),details=details,
        **timing,allow_allocation_only_implementation=not failed and timing['cost_precondition'],
        stop_allocation_only=bool(failed) or not timing['cost_precondition'],full_parent_s=process['full_parent_s'],
        source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();report=verify(a.root.resolve(),a.actual.resolve())
    with a.output.open('x') as f:json.dump(report,f,indent=2);f.write('\n')
    print(json.dumps({k:v for k,v in report.items() if k!='details'}))
