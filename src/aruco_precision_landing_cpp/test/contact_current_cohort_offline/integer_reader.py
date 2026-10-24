"""Separate integer-power-of-two arithmetic for every completed proof and strict point."""
import argparse
import json
from pathlib import Path
from common import module,need,dump
HERE=Path(__file__).resolve().parent.parent
ip=module('cohort_integer_points',HERE/'contact_demand_witness_offline/integer_reader.py')
cpj=module('cohort_integer_cpj',HERE/'contact_prediction_journal_offline/independent_journal.py')
D=ip.dyadic;add=ip.add;mul=ip.multiply;le=ip.less_equal


def neg(a):return -a[0],a[1]
def absolute(a):return abs(a[0]),a[1]
def maximum(a,b):return b if le(a,b) else a

def constant(s):
    parts=s.split('/');n=int(parts[0]);d=int(parts[1]) if len(parts)==2 else 1
    need(d>0 and d&(d-1)==0,'dyadic exact constant');return n,d.bit_length()-1


def verify(inputs,actual):
    expected=json.loads((inputs/'expected.json').read_bytes())['queries'];certificates=groups=tight_count=0;point_reports=[]
    for axis in range(6):
        data=json.loads((inputs/f'axis{axis}.json').read_bytes())
        with (actual/f'axis{axis}.cpj').open('rb') as f:records=[v for _,_,v in cpj.records(f)]
        point_reports.append(ip.audit(data,records));points={}
        for r in records:
            if r['record']=='lower' and r['admitted']:
                w=r['witness'];points[r['group'],r['leaf']]=ip.mix(w['point'],w['center'],w['tau']) if w['kind']=='MIX' else list(map(D,w['point']))
            if r['record']!='group':continue
            g=r['id'];qmap={q['leaf']:q for q in expected[axis][g]};need(set(qmap)=={p['leaf'] for p in r['proofs']} and len(qmap)==len(r['proofs']),'integer whole cohort');upper=None
            for proof in r['proofs']:
                q=qmap[proof['leaf']];m=data['models'][proof['leaf']];p=m['problem'];n=p['columns'];rows=[p['a'][i*n:(i+1)*n] for i in range(len(p['b']))];b=list(p['b'])
                for k in range(n):
                    for sign in (1,-1):rows.append([sign if j==k else 0 for j in range(n)]);b.append(1)
                rhs=constant(q['constant_exact']);cols=[(0,0)]*n
                need(len(proof['rows'])==len(proof['weights']) and len(set(proof['rows']))==len(proof['rows']),'integer certificate shape')
                for i,w in zip(proof['rows'],proof['weights']):
                    need(type(i) is int and 0<=i<len(rows) and type(w) in (int,float) and w>=0,'integer nonnegative original rows');wd=D(w);rhs=add(rhs,mul(wd,D(b[i])))
                    for k in range(n):cols[k]=add(cols[k],mul(wd,D(rows[i][k])))
                for k,(lo,hi) in enumerate(proof['residual']):
                    residual=add(D(q['q'][k]),neg(cols[k]));need(le(D(lo),residual) and le(residual,D(hi)),'integer exact residual outer');rhs=add(rhs,maximum(absolute(D(lo)),absolute(D(hi))))
                need(le(rhs,D(proof['upper'])),'integer complete upper');upper=D(proof['upper']) if upper is None else maximum(upper,D(proof['upper']));certificates+=1
            li=r['lower_leaf'];point=points[r['lower_group'],li];query=qmap[li];lower=constant(query['constant_exact'])
            for v,q in zip(point,query['q']):lower=add(lower,mul(v,D(q)))
            need(le(D(r['lower']),lower) and le(upper,D(r['upper'])) and le(D(r['upper']),upper),'integer cohort upper and strict lower')
            gap=add(upper,neg(D(r['lower'])));threshold=mul(D(1e-9),maximum((1,0),absolute(D(r['lower']))));tight=le(gap,threshold)
            need(tight==r['tight'],'integer tightness');tight_count+=tight;groups+=1
    return dict(integer_certificates=certificates,groups=groups,tight_groups=tight_count,point_reports=point_reports,no_Fraction_arithmetic=True,source_gate_pass=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('inputs','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();r=verify(a.inputs,a.actual);dump(a.output,r);print(json.dumps(r))
