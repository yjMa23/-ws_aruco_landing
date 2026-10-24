"""Original-P subgradient/weighted-median reader, independent of candidate search."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
from ray import check,need,exact
from audit import paid,physical


def optimum(q,c,v,beta):
    """Weighted median of affine residual roots; no breakpoint objective search."""
    slope=beta;roots={}
    for x,y in zip(q,v):
        if not y:continue
        root=x/y;weight=abs(y);slope+=weight if root<=0 else-weight
        if root>0:roots[root]=roots.get(root,F(0))+2*weight
    if beta+sum(map(abs,v))<0:return None
    alpha=F(0)
    if slope<0:
        for alpha,change in sorted(roots.items()):
            slope+=change
            if slope>=0:break
        need(slope>=0,'bounded ray has a median')
    return alpha,c+alpha*beta+sum((abs(x-alpha*y)for x,y in zip(q,v)),F(0))


def earlier_source(record,expected,index):
    need(type(record)is dict and physical.same(record,expected)and type(record['event'])is int and 0<=record['event']<index,'actual earlier same-owner source, preserving metadata types')


def verify(root,path):
    report=json.loads(path.read_bytes());parent=(root/'build/contact_initial_strict_lower_20261025').resolve();input_path=parent.parent/'frozen_execution/input.json';raw_path=parent.parent/'actual/raw.cpj';data=json.loads(input_path.read_bytes());need(physical.same(data,physical.prepared(root)),'original complete P/spec/observations/reference binding');need(report['input_sha256']==hashlib.sha256(input_path.read_bytes()).hexdigest()and report['parent_raw_sha256']==hashlib.sha256(raw_path.read_bytes()).hexdigest(),'same paid original evidence');need(report['kind']=='STATIC_IDEAL_CAUSAL_RAY_NECESSARY_AUDIT'and report['parent_verified']is True,'static audit only')
    with raw_path.open('rb')as f:original=[paid.previous.expand(r)for _,_,r in paid.cpj.records(f)]
    parts=physical.streams(original);cost=json.loads((parent/'cost_attribution.json').read_text());owners=[];checked=0;selected=0
    need(len(report['entries'])==12,'all owner prefixes')
    for id,((part,clock),entries)in enumerate(zip(parts,report['entries'])):
        axis=id//2;sign=id%2*2-1;models=data['axes'][axis]['models'];pool=[];index=0;lowers={r['id']:F(r['lower'])for r in part if r['record']=='group'};directions={r['group']:r for r in part if r['record']=='directions'}
        for r in part:
            if r['record']!='upper':continue
            item=entries[index];leaf=r['leaf'];group=r['group'];model=models[leaf];rows,bounds=physical.row.demand.original(model);q=list(map(F,r['q']));direction=directions[group];reference=physical.cohort.continuous.current_math.reference(data['reference_axes'][axis]['curve'],data['origin'],0,(direction['tau'],direction['tau']));c=F(direction['queries'][leaf]['pad'])+sign*(F(model['spec']['offset'])-reference[0]);need(physical.same([item['group'],item['leaf'],item['revision']],[group,leaf,r['revision']]) and r['revision']==model['revision']and physical.same(item['q'],r['q'])and F(item['constant'])==c and physical.same(item['pool_before'],len(pool)),'same actual query and paid prefix')
            best=c+sum(map(abs,q));direct=best;winner=None;unsupported=0
            for source in pool:
                ids=source['rows'];w=list(map(F,source['weights']));v=[sum((weight*rows[i][k]for i,weight in zip(ids,w)),F(0))for k in range(len(q))];beta=sum((weight*bounds[i]for i,weight in zip(ids,w)),F(0));answer=optimum(q,c,v,beta)
                if answer is None:unsupported+=1;continue
                alpha,value=answer;direct=min(direct,c+beta+sum((abs(x-y)for x,y in zip(q,v)),F(0)))
                if value<best:best=value;winner=(source,alpha)
            need(F(item['upper'])==best and F(item['direct_upper'])==direct and item['unsupported_rays']==unsupported,'independent optimal value of every available original ray')
            if winner is None:need(item['selected']is None,'no fabricated ray')
            else:
                source,alpha=winner;p=item['selected'];earlier_source(p['source'],source,index);need(F(p['alpha'])==alpha,'independent optimum alpha');need(check(model,q,c,source['rows'],source['weights'],p)==best,'original full residual and independent subgradient');selected+=1
            threshold=lowers[group]+F(1e-9)*max(F(1),abs(lowers[group]));need(F(item['optimistic_final_L'])==lowers[group] and item['covered']==(best<=threshold)and type(item['covered'])is bool and type(item['direct_covered'])is bool and item['direct_covered']==(direct<=threshold),'honest final-L-only diagnostic');need(item['paid_upper_ms']==r['total_s']*1000 and item['native_was_attempted']is r['raw']['backend_attempted'],'original paid upper cost retained');need(all(F(x)>=0 for x in r['weights']),'original nonnegative oracle');ids=[i for i,x in enumerate(r['weights'])if F(x)>0];pool.append(dict(event=index,group=group,leaf=leaf,revision=r['revision'],rows=ids,weights=[r['weights'][i]for i in ids]));index+=1;checked+=1
        need(index==len(entries),'all actual upper queries');o=cost['per_owner'][id];removed=sum(x['paid_upper_ms']for x in entries if x['covered']);owners.append(dict(owner=id,axis=axis,requests=len(entries),covered=sum(x['covered']for x in entries),direct_covered=sum(x['direct_covered']for x in entries),native_requests=sum(x['native_was_attempted']for x in entries),native_covered=sum(x['native_was_attempted']and x['covered']for x in entries),optimistically_removed_backend_upper_ms=removed,retained_backend_and_owner_ms=o['backend_elapsed_ms']-removed+o['owner_outside_frame_ms']))
    need(physical.same(report['owners'],owners),'all retained owner costs');coverage=[dict(axis=a,requests=sum(o['requests']for o in owners if o['axis']==a),covered=sum(o['covered']for o in owners if o['axis']==a),direct_covered=sum(o['direct_covered']for o in owners if o['axis']==a))for a in range(6)]
    for r in coverage:r['half_coverage_gate']=2*r['covered']>=r['requests']
    floor=cost['partition']['before_first_owner_ms']+max(o['retained_backend_and_owner_ms']for o in owners);gate=all(coverage[a]['half_coverage_gate']for a in (2,4,5))and floor<=25.;need(physical.same(report['coverage'],coverage) and report['requests']==checked==173 and report['optimistic_remaining_core_ms']==floor and report['necessary_gate']is gate,'complete fixed necessary gates')
    for key in ('all_frame_provider_and_postjoin_assumed_free','covered_upper_assumed_free_but_its_later_ray_retained','optimistic_final_L_never_runtime_input','static_audit_cost_is_not_source_runtime'):need(report[key]is True,'explicit ideal retrospective diagnostic')
    for key in ('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):need(report[key]is False,'no static source/window qualification')
    for key in ('new_complete_window_s','observation_to_publication_ms','handover_ms','command_adoption_ms'):need(report[key]is None,'unexecuted causal clocks are null')
    t=report['static_costs_ms'];need(all(exact(v)>=0 for v in t.values())and abs(t['total']-sum(v for k,v in t.items()if k!='total'))<1e-6,'all diagnostic time scopes')
    return dict(pass_math=True,requests=checked,selected_rays=selected,coverage=coverage,optimistic_remaining_core_ms=floor,necessary_gate=gate,static_only=True,no_online_avoidance_or_timing_claim=True,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('root','input','output'):p.add_argument('--'+key,type=Path,required=True)
    a=p.parse_args();result=verify(a.root,a.input)
    with a.output.open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(result))
