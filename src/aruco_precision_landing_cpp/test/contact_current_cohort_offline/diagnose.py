"""Read-only failing current witness choice; zero native calls and no qualification replay."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
from common import SOURCE,SOURCE_SHA,hashed,module,need,dump
HERE=Path(__file__).resolve().parent.parent
cpj=module('diagnose_cpj',HERE/'contact_prediction_journal_offline/independent_journal.py')


def residuals(p,x):
    n=p['columns'];x=list(map(F,x));need(len(x)==n,'point dimension')
    return [sum((F(a)*v for a,v in zip(p['a'][i*n:(i+1)*n],x)),F(0))-F(b) for i,b in enumerate(p['b'])]+[v-1 for v in x]+[-v-1 for v in x]


def numeric(p,x):
    if len(x)!=p['columns'] or any(abs(v)>1.+1e-9 for v in x):return False
    for i,b in enumerate(p['b']):
        v=-b
        for k in range(p['columns']):v+=p['a'][i*p['columns']+k]*x[k]
        if v>1e-9:return False
    return True


def diagnose(root,inputs,actual):
    source=json.loads(hashed(root/SOURCE,SOURCE_SHA).read_bytes());data=json.loads((inputs/'axis5.json').read_bytes())
    with (actual/'axis5.cpj').open('rb') as f:records=[v for _,_,v in cpj.records(f)]
    need(records[-1]['value']==dict(group=2,kind='failure',reason='COHORT_NOT_TIGHT'),'fixed failure')
    u=next(r for r in records if r['record']=='upper' and r['group']==1 and r['leaf']==0)
    l=next(r for r in records if r['record']=='lower' and r['group']==1 and r['leaf']==0)
    g=next(r for r in records if r['record']=='group' and r['id']==1)
    expected=json.loads((inputs/'expected.json').read_bytes())['queries'][5][1];q=expected[0];p=data['models'][0]['problem'];c=F(q['constant_exact'])
    need(u['q']==q['q'] and u['numeric']!=u['raw']['backend']['primal'] and l['bound_raw']==u['numeric'] and l['phase_called'] and l['witness']['kind']=='POINT','actual first-feasible choice')
    proposal=u['raw']['backend']['primal'];center=l['phase']['primal'][:-1];rs=residuals(p,proposal);slack=[-v for v in residuals(p,center)];need(min(slack)>0,'strict phase center')
    tau=max((r/(r+s) for r,s in zip(rs,slack) if r>0),default=F(0));need(0<=tau<1,'exact sufficient mix')
    mixed=[(1-tau)*F(x)+tau*F(y) for x,y in zip(proposal,center)];need(max(residuals(p,mixed))<=0,'all exact original rows mixed point')
    value=lambda x:c+sum((F(a)*F(v) for a,v in zip(q['q'],x)),F(0))
    fixed=[]
    for item in expected:
        m=data['models'][item['leaf']];old=next(v for v in source['groups'][11]['queries'] if v['leaf']==m['id']);point=list(map(F,old['point_exact']))
        need(max(residuals(m['problem'],point))<=0,'archived strict point evaluation only')
        fixed.append(F(item['constant_exact'])+sum((F(a)*v for a,v in zip(item['q'],point)),F(0)))
    return dict(axis=5,group=1,local_leaf=0,global_model=data['models'][0]['id'],revision=data['models'][0]['revision'],
                actual_gap_exact=str(F(g['upper'])-F(g['lower'])),actual_gap=float(F(g['upper'])-F(g['lower'])),
                native_numeric_gate=numeric(p,proposal),selected_numeric_gate=numeric(p,u['numeric']),native_exact_max_violation=str(max(rs)),
                ignored_native_objective=float(value(proposal)),selected_numeric_objective=float(value(u['numeric'])),phase_objective=float(value(center)),
                diagnostic_exact_mix_tau=str(tau),diagnostic_exact_mix_point=list(map(str,mixed)),diagnostic_mix_upper_gap=float(F(g['upper'])-value(mixed)),
                fixed_original_strict_point_global_gap=float(F(g['upper'])-max(fixed)),raw_negative_duals=sum(v<0 for v in u['raw']['backend']['dual']),
                no_new_native_calls=True,not_runtime_witness_or_correction=True,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','inputs','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();r=diagnose(a.root,a.inputs,a.actual);dump(a.output,r);print(json.dumps({k:v for k,v in r.items() if k!='diagnostic_exact_mix_point'}))
