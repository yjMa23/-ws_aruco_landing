"""Independent full-original-row witness/proof and causal provenance checks, no solver."""
import argparse
from fractions import Fraction as F
import json
import lzma
import math
from pathlib import Path
from evidence import HERE,SOURCE,SOURCE_SHA,RAW,RAW_SHA,hashed,module,need,same,dump,cpj,finite_tree
old=module('current_witness_fraction',HERE/'contact_demand_witness_offline/reader.py')


def bind(root,input_path):
    source=json.loads(hashed(root/SOURCE,SOURCE_SHA).read_bytes());m=source['models'][186];data=json.loads(input_path.read_bytes());finite_tree(data)
    wanted=dict(id=m['id'],axis=m['axis'],revision=m['revision'],problem=m['problem'],samples=m['samples'],observed=m['observed_time'],spec=m['original_spec'])
    need(set(data)=={'model','queries'} and same(data['model'],wanted) and m['revision']==34 and m['samples']==171,'literal original full P/spec/version runtime whitelist')
    query_proof=None
    with lzma.open(hashed(root/RAW,RAW_SHA),'rt') as stream:
        for line in stream:
            r=json.loads(line)
            if r['record']=='current_query_proof' and r['frame_id']==193 and r['axis']==5 and r['leaf']==m['key'][3]:query_proof=r;break
    need(query_proof is not None and same(query_proof['spec'],m['original_spec']) and query_proof['rhs_revision']==m['revision'] and query_proof['query_time']==m['observed_time']==1009.65,'original observed query identity')
    need(len(data['queries'])==2,'fixed pair');queries=[]
    for i,q in enumerate(data['queries']):
        actual=query_proof['supports'][i];need(set(q)=={'q','constant_interval'} and same(q['q'],actual['q']) and actual['derivative']==0 and actual['sign']==2*i-1 and actual['tau']==0.,'original actual p pair')
        exact=F(actual['pad'])+(2*i-1)*F(m['original_spec']['offset']);lo,hi=old.interval(q['constant_interval']);need(lo<=exact<=hi,'exact same constant outer')
        queries.append(dict(q=q['q'],constant_exact=str(exact)))
    return m,queries


def verify(m,queries,records,timing,runner,launcher):
    need([r['record'] for r in records]==['upper','upper','lower','proof','summary'],'complete cold pair records')
    for i,r in enumerate(records[:2]):
        need(type(r['group']) is int and type(r['revision']) is int and r['group']==i and r['revision']==m['revision'] and r['leaf']==0 and same(r['q'],queries[i]['q']),'same current upper P q revision')
        old.upper(m,queries[i],r)
    u=records[1];l=records[2];proof=records[3];summary=records[4]
    need(type(l['group']) is int and type(l['revision']) is int and l['group']==1 and l['revision']==m['revision'] and l['leaf']==0 and same(l['q'],queries[1]['q']),'current lower identity')
    point=old.lower(m,queries[1],l);upper=old.certificate(m,queries[1],proof);exact=F(queries[1]['constant_exact'])+sum((F(q)*x for q,x in zip(queries[1]['q'],point)),F(0));lower=F(proof['lower'])
    need(lower<=exact<=upper,'strict affine lower bound');gap=upper-lower;tight=gap<=F(1e-9)*max(F(1),abs(lower));need(type(proof['tight']) is bool and proof['tight']==tight,'certified tightness')
    need(records[0]['raw']['backend_attempted'] is False and u['raw']['backend_attempted'] is True and l['phase_called'] is False,'actual paid cold pair no extra phase')
    need(l['witness']['kind']=='POINT' and same(l['witness']['point'],u['raw']['backend']['primal']),'same transaction native strict point selected')
    candidates=[u['numeric'],u['raw']['fallback']['primal'],u['raw']['backend']['primal']]
    need(any(same(l['bound_raw'],p) for p in candidates),'numeric gate source paid this upper')
    need(same(summary,dict(record='summary',groups=2,tight=tight,H_s=0,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)),'no source/goal qualification')
    need(timing['record']=='timing' and timing['tight']==tight and type(runner['exit']) is int and type(launcher['exit']) is int and runner['exit']==launcher['exit']==0 and runner['failure'] is None,'normal output flush and exit')
    clocks=[timing['internal_inclusive_ms'],runner['subprocess_through_fsync_ms'],launcher['launcher_total_ms']]
    need(all(type(v) in (int,float) and math.isfinite(v) and v>=0 for v in clocks) and clocks[0]<=clocks[1]<=clocks[2],'inclusive nested scopes')
    cost=clocks[0]<=5. and clocks[2]<=50.
    return dict(pass_math=True,tight=tight,gap_exact=str(gap),gap=float(gap),native_calls=1,phase_calls=0,actual_new_pair_complete=True,internal_inclusive_ms=clocks[0],runner_through_fsync_ms=clocks[1],launcher_total_ms=clocks[2],cost_gate=cost,root_cause_gate=tight and cost,
                observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,new_complete_window_executed=False,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


def audit(root,input_path,actual):
    m,queries=bind(root,input_path)
    with (actual/'raw.cpj').open('rb') as f:records=[v for _,_,v in cpj.records(f)]
    files=['native.stderr','runner.json','launcher.json'];values=[json.loads((actual/p).read_bytes()) for p in files]
    for v in values:finite_tree(v)
    return verify(m,queries,records,*values)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();r=audit(a.root,a.input,a.actual);dump(a.output,r);print(json.dumps(r))
