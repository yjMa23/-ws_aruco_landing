"""First actually paid strict lower before further discovery; all old proof/clock gates retained."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_deferred_support_offline'))
import verify_deferred as previous
need=previous.need;cpj=previous.cpj;live=previous.live


def initial_lowers(data,records):
    parts=live.physical.streams(records);result=[]
    for owner,(part,clock)in enumerate(parts):
        if not clock['complete']:
            result.append(dict(owner=owner,verified=False,partial_prefix_not_certified=True));continue
        transactions=[r for r in part if r['record']in ('upper','lower')and r['group']==0]
        need(len(transactions)>=2 and transactions[0]['record']=='upper'and transactions[1]['record']=='lower','first paid upper immediately followed by strict lower')
        u,l=transactions[:2];model=data['axes'][owner//2]['models'][u['leaf']]
        need(u['admitted']is True and l['admitted']is True and u['leaf']==l['leaf'] and u['revision']==l['revision']==model['revision'] and live.same(u['q'],l['q']),'first strict lower same paid P/q/version')
        point=live.demand.lower(model,dict(q=l['q']),l);direction=next(r for r in part if r['record']=='directions'and r['group']==0);declared=direction['queries'][u['leaf']];cm=live.physical.cohort.continuous.current_math
        reference=cm.reference(data['reference_axes'][owner//2]['curve'],data['origin'],0,(direction['tau'],direction['tau']));constant=F(declared['pad'])+direction['sign']*(F(model['spec']['offset'])-reference[0]);value=constant+sum((F(q)*x for q,x in zip(l['q'],point)),F(0));group=next(r for r in part if r['record']=='group'and r['id']==0)
        result.append(dict(owner=owner,verified=True,first_leaf=u['leaf'],first_lower_phase=l['phase_called'],first_strict_point_value_exact=str(value),first_strict_point_value=float(value),final_stored_global_lower=group['lower'],final_lower_minus_first_point_value=float(F(group['lower'])-value),final_proofs_below_first_point=sum(F(p['upper'])<=value+F(1e-9)*max(F(1),abs(value))for p in group['proofs']),members=len(group['proofs']),intermediate_runtime_L_not_recorded=True,retrospective_final_proof_counts_are_not_initial_data=True))
    return result


def audit(root,input_path,actual):
    with (actual/'raw.cpj').open('rb')as f:wire=[r for _,_,r in cpj.records(f)]
    if wire[0]['record']=='setup':need(wire[0]['initial_strict_lower']is True,'explicit initial strict lower source')
    report=previous.audit(root,input_path,actual)
    if wire[0]['record']=='setup':report['initial_strict_lower']=initial_lowers(json.loads(input_path.read_bytes()),list(map(previous.expand,wire)))
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();result=audit(a.root,a.input,a.actual)
    with a.output.open('x')as out:json.dump(result,out,indent=2,allow_nan=False);out.write('\n')
    print(json.dumps(result))
