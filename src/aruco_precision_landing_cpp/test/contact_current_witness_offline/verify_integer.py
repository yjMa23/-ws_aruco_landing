"""Separate integer arithmetic: same paid strict point, residual outer, full-P upper/lower."""
import argparse
import json
from pathlib import Path
from evidence import HERE,module,need,dump,cpj,same
math=module('current_witness_integer',HERE/'contact_current_cohort_offline/integer_reader.py')
D=math.D;add=math.add;mul=math.mul;le=math.le;neg=math.neg;absolute=math.absolute;maximum=math.maximum


def verify(data,records):
    need([r['record'] for r in records]==['upper','upper','lower','proof','summary'],'integer full pair')
    m=data['model'];p=m['problem'];n=p['columns'];q=data['queries'][1];l=records[2];proof=records[3]
    point_report=math.ip.audit(dict(models=[m]),records);x=list(map(D,l['witness']['point']))
    need(l['witness']['kind']=='POINT' and same(l['witness']['point'],records[1]['raw']['backend']['primal']),'integer paid native source')
    rows=[p['a'][i*n:(i+1)*n] for i in range(len(p['b']))];b=list(p['b'])
    for k in range(n):
        for sign in (1,-1):rows.append([sign if j==k else 0 for j in range(n)]);b.append(1)
    rhs=D(q['constant_interval'][1]);cols=[(0,0)]*n
    need(len(proof['rows'])==len(proof['weights']) and len(set(proof['rows']))==len(proof['rows']),'integer proof shape')
    for i,w in zip(proof['rows'],proof['weights']):
        need(type(i) is int and 0<=i<len(rows) and type(w) in (int,float) and w>=0,'integer finite nonnegative original rows');rhs=add(rhs,mul(D(w),D(b[i])))
        for k in range(n):cols[k]=add(cols[k],mul(D(w),D(rows[i][k])))
    for k,(lo,hi) in enumerate(proof['residual']):
        residual=add(D(q['q'][k]),neg(cols[k]));need(le(D(lo),residual) and le(residual,D(hi)),'integer residual outer');rhs=add(rhs,maximum(absolute(D(lo)),absolute(D(hi))))
    need(le(rhs,D(proof['upper'])),'integer full original upper');lower=D(q['constant_interval'][0])
    for a,v in zip(q['q'],x):lower=add(lower,mul(D(a),v))
    need(le(D(proof['lower']),lower),'integer original strict lower');gap=add(D(proof['upper']),neg(D(proof['lower'])));threshold=mul(D(1e-9),maximum((1,0),absolute(D(proof['lower']))))
    need(le(gap,threshold)==proof['tight'],'integer actual tightness')
    return dict(pass_integer_original_proof=True,strict_point_report=point_report,tight=proof['tight'],no_Fraction_arithmetic=True,source_gate_pass=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();data=json.loads(a.input.read_bytes())
    with (a.actual/'raw.cpj').open('rb') as f:records=[v for _,_,v in cpj.records(f)]
    r=verify(data,records);dump(a.output,r);print(json.dumps(r))
