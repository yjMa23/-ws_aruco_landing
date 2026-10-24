"""Integer rational certificate/fixed-point check; no Fraction or float point rounding."""
import argparse
import json
import math
from pathlib import Path
from common import need,select,source,same


def rational(n,d):
    need(d>0,'POSITIVE_DENOMINATOR');g=math.gcd(n,d);return n//g,d//g


def number(v):
    need(type(v) in (int,float) and math.isfinite(v),'FINITE_NUMBER')
    return (v,1) if type(v) is int else v.as_integer_ratio()


def add(a,b):
    n,d=a;m,e=b;g=math.gcd(d,e);return rational(n*(e//g)+m*(d//g),d*(e//g))


def mul(a,b):
    n,d=a;m,e=b;g=math.gcd(n,e);h=math.gcd(m,d);return (n//g)*(m//h),(d//h)*(e//g)


def neg(a):return -a[0],a[1]
def absolute(a):return abs(a[0]),a[1]
def le(a,b):return a[0]*b[1]<=b[0]*a[1]


def point(v):
    parts=v.split('/');need(len(parts)<=2,'EXACT_POINT_FORMAT');return rational(int(parts[0]),int(parts[1]) if len(parts)==2 else 1)


def strict(p,x):
    n=p['columns'];need(len(x)==n,'INTEGER_POINT_DIMENSION')
    for i,b in enumerate(p['b']):
        value=(0,1)
        for k in range(n):value=add(value,mul(number(p['a'][i*n+k]),x[k]))
        need(le(value,number(b)),'INTEGER_ALL_ORIGINAL_ROWS')
    need(all(le(absolute(v),(1,1)) for v in x),'INTEGER_UNIT_BOX')


def certificate(p,q,r):
    n=p['columns'];need(len(r['dual'])==len(p['b']),'INTEGER_DUAL_DIMENSION');cols=[(0,1)]*n;rhs=(0,1)
    for i,raw in enumerate(r['dual']):
        parsed=number(raw);w=parsed if parsed[0]>=0 else (0,1);rhs=add(rhs,mul(w,number(p['b'][i])))
        for k in range(n):cols[k]=add(cols[k],mul(w,number(p['a'][i*n+k])))
    for k,v in enumerate(q):rhs=add(rhs,absolute(add(number(v),neg(cols[k]))))
    need(le(rhs,number(r['bound'])),'INTEGER_FULL_CERTIFICATE')


def verify(root,actual):
    original=source(root);data=select(original);need(same(data,json.loads((actual/'manifest.json').read_bytes())),'INTEGER_INPUT_IDENTITY')
    records=[json.loads(l) for l in (actual/'raw.jsonl').read_text().splitlines()];need(len(records)==132,'INTEGER_ALL132');models={m['id']:m for m in data['models']};checked=0;failed=[]
    for q,r in zip(data['requests'],records):
        need(q['id']==r['id'] and r['phase'] is False,'INTEGER_REQUEST_ORDER')
        if r['valid'] is False:failed.append(r['id']);continue
        need(r['valid'] is True and r['status']==0,'INTEGER_VALID_STATUS');certificate(models[q['leaf']]['problem'],q['q'],r)
        old=next(v for v in original['groups'][q['group']]['queries'] if v['leaf']==q['leaf']);x=list(map(point,old['point_exact']));strict(original['models'][q['leaf']]['problem'],x);checked+=1
    return dict(exact_integer_certificates=checked,strict_original_points=checked,failed_ids=failed,no_Fraction_arithmetic=True,
                source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();report=verify(a.root.resolve(),a.actual.resolve())
    with a.output.open('x') as f:json.dump(report,f,indent=2);f.write('\n')
    print(json.dumps(report))
