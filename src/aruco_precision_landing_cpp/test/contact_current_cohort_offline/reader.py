"""Independent Fraction full-P proofs and 80-digit continuous geometry, no producer replay."""
import argparse
from collections import Counter
from fractions import Fraction as F
import json
import lzma
from pathlib import Path
import sys
from common import SOURCE,SOURCE_SHA,RAW,RAW_SHA,need,same,hashed,module,dump,finite_tree,cost_gate
HERE=Path(__file__).resolve().parent.parent
# Existing independent arithmetic, never the native encoder/solver.
demand=module('cohort_demand_reader',HERE/'contact_demand_witness_offline/reader.py')
cpj=module('cohort_cpj_reader',HERE/'contact_prediction_journal_offline/independent_journal.py')
sys.path.insert(0,str(HERE/'contact_persistent_forest_offline'))
continuous=module('cohort_continuous_reader',HERE/'contact_persistent_forest_offline/verify_stream.py')


def bind(root,inputs):
    source=json.loads(hashed(root/SOURCE,SOURCE_SHA).read_bytes());old=None;proofs={}
    with lzma.open(hashed(root/RAW,RAW_SHA),'rt') as f:
        for line in f:
            r=json.loads(line)
            if r['record']=='frame' and r['id']==193:old=r
            if r['record']=='current_query_proof' and r['frame_id']==193:proofs[r['axis'],r['leaf']]=r
    reference=json.loads((inputs/'reference.json').read_bytes())
    need(same(reference,dict(origin=old['origin'],reference=old['axes'],original_continuous=old['continuous'])),'old reference exact')
    expected=[];axis_inputs=[]
    for axis in range(6):
        data=json.loads((inputs/f'axis{axis}.json').read_bytes());finite_tree(data)
        need(set(data)=={'axis','models','observed','jerk'} and data['axis']==axis and data['observed']==1009.65 and data['jerk']==old['axes'][axis]['physical_jerk_cap'],'runtime whitelist')
        originals=[m for m in source['models'] if m['axis']==axis];need(len(originals)==len(data['models']),'full model class');groups=[[] for _ in range(6)]
        for i,(m,x) in enumerate(zip(originals,data['models'])):
            r=proofs[axis,m['key'][3]]
            wanted=dict(id=m['id'],axis=axis,revision=m['revision'],problem=m['problem'],spec=m['original_spec'],observed=m['observed_time'],interval=r['interval'],key=m['key'],samples=m['samples'])
            need(same(x,wanted) and r['rhs_revision']==m['revision'] and same(r['spec'],m['original_spec']),'literal original P spec version all rows box')
            for g,q in enumerate(r['supports']):
                d,sign=g//2,2*(g%2)-1;need(q['tau']==0. and q['derivative']==d and q['sign']==sign,'current q identity')
                groups[g].append(dict(leaf=i,id=m['id'],revision=m['revision'],q=q['q'],constant_exact=str(F(q['pad'])+sign*F(m['original_spec']['offset'] if d==0 else 0.)),pad=q['pad']))
        cap=continuous.physical_cap(old['axes'][axis]['retained'],3);need(F(data['jerk'])>=cap,'original physical jerk')
        expected.append(groups);axis_inputs.append(data)
    need(same(json.loads((inputs/'expected.json').read_bytes()),dict(queries=expected,source_sha256=SOURCE_SHA,raw_sha256=RAW_SHA)),'independent expected q/pad/constant')
    need(sum(len(x['models']) for x in axis_inputs)==275,'275 full P');return axis_inputs,expected,reference


def axis_audit(data,groups,records):
    models=data['models'];families=[];points={};details=[];pending_u=[];pending_l=[];declared=None;done=None;failure=None;counts=Counter();g=0
    for idx,r in enumerate(records):
        if r['record']=='frame':
            v=r['value'];finite_tree(v)
            if v['kind']=='boot':need(idx==0 and type(v['axis']) is int and v['axis']==data['axis'],'boot first');continue
            need(idx==len(records)-1 and v['kind'] in ('done','failure'),'terminal final')
            if v['kind']=='done':need(g==6 and not pending_u and not pending_l and declared is None,'complete done');done=v
            else:need(type(v.get('group')) is int and v['group']==g,'failure current group');failure=v
            continue
        need(g<6 and failure is None and done is None,'record group range');qmap={q['leaf']:q for q in groups[g]};kind=r['record']
        if kind=='directions':
            need(declared is None and type(r['group']) is int and type(r['axis']) is int and r['group']==g and r['axis']==data['axis'] and r['derivative']==g//2 and r['sign']==2*(g%2)-1,'direction group')
            declared=r['queries'];need(len(declared)==len(models),'all current directions')
            for i,q in enumerate(declared):
                expected=qmap[i];need(set(q)=={'leaf','id','revision','q','constant_interval'} and same({k:q[k] for k in ('leaf','id','revision','q')},{k:expected[k] for k in ('leaf','id','revision','q')}),'literal old q and version')
                lo,hi=demand.interval(q['constant_interval']);need(lo<=F(expected['constant_exact'])<=hi,'exact constant outer')
            continue
        need(declared is not None,'directions before work')
        if kind in ('upper','lower'):
            i=r['leaf'];need(type(i) is int and i in qmap and type(r['group']) is int and type(r['revision']) is int and r['group']==g and r['revision']==models[i]['revision'] and same(r['q'],qmap[i]['q']),'actual transaction identity');counts[kind]+=1
            if kind=='upper':
                counts['native']+=r['raw']['backend_attempted'];pending_u.append(r)
                if r['admitted']:demand.upper(models[i],qmap[i],r)
            else:
                counts['phase']+=r['phase_called'];counts['native']+=r['phase_called'];pending_l.append(r)
                need(any(u['leaf']==i for u in pending_u),'lower after real current upper')
                if r['admitted']:points[g,i]=demand.lower(models[i],qmap[i],r)
            continue
        need(kind=='group' and type(r['id']) is int and type(r['axis']) is int and r['id']==g and r['axis']==data['axis'] and all(x['admitted'] for x in pending_u+pending_l),'completed group identity')
        need([v['leaf'] for v in r['visits']]==[v['leaf'] for v in pending_u] and [v['leaf'] for v in r['lower_requests']]==[v['leaf'] for v in pending_l],'all discovery events')
        events={v['leaf']:v for v in pending_u};need(len(events)==len(pending_u),'one visit per leaf')
        for v in r['visits']:need(v['weights']==events[v['leaf']]['weights'] and v['point_interval']==[],'actual upper weights')
        for v,l in zip(r['lower_requests'],pending_l):need(v['point_interval']==l['point_interval'] and v['weights']==[],'strict point only')
        for f in r['families_added']:
            need(f['id']==len(families) and f['axis']==data['axis'] and f['columns']==models[0]['problem']['columns'] and f['original_rows']==len(models[0]['problem']['b']) and 0<len(f['rows'])<=f['columns'],'family shape')
            if f['source_group']<0:need(f['source_group']==f['source_leaf']==-1 and f['rows'] in ([f['original_rows']-2],[f['original_rows']-1]),'analytic original rows')
            else:need(f['source_group']==g and f['source_leaf'] in events and f['rows']==[k for k,w in enumerate(events[f['source_leaf']]['weights']) if w>0],'actual new family')
            families.append(f)
        proofs={p['leaf']:p for p in r['proofs']};need(len(proofs)==len(r['proofs']) and set(proofs)==set(qmap),'all original obligations');high=[]
        for i,p in proofs.items():
            fid=p['family']
            if fid>=0:
                need(type(fid) is int and fid<len(families),'existing family');f=families[fid]
                need(f['axis']==models[i]['axis'] and f['columns']==models[i]['problem']['columns'] and f['original_rows']==len(models[i]['problem']['b']) and p['rows']==f['rows'],'target full original rows')
            elif fid==-2:need(i in events and list(zip(p['rows'],p['weights']))==[(k,w) for k,w in enumerate(events[i]['weights']) if w>0],'direct current certificate')
            else:need(fid==-1 and p['rows']==p['weights']==[],'zero original unit box')
            high.append(demand.certificate(models[i],qmap[i],p))
        lg,li=r['lower_group'],r['lower_leaf'];need(type(lg) is int and type(li) is int and (lg,li) in points and li in qmap and lg<=g,'actual strict point provenance')
        lower=F(r['lower']);upper=max(high);exact=F(qmap[li]['constant_exact'])+sum((F(a)*v for a,v in zip(qmap[li]['q'],points[lg,li])),F(0))
        need(lower<=exact and upper==F(r['upper']) and lower<=upper,'global rigorous lower and upper');tight=upper-lower<=F(1e-9)*max(F(1),abs(lower));need(r['tight']==tight,'tightness decision')
        details.append(dict(group=g,obligations=len(models),tight=tight,gap_exact=str(upper-lower),upper=r['upper'],math_ms=r['math_ms']))
        g+=1;declared=None;pending_u=[];pending_l=[]
    if done:
        need(done['groups']==6 and done['obligations']==6*len(models) and done['upper_calls']==counts['upper'] and done['lower_calls']==counts['lower'] and done['native_calls']==counts['native'] and done['phases']==counts['phase'],'actual counters')
        highs=[x['upper'] for x in details];need(done['highs']==highs,'reported current supports');a=done['formed']
        need(a['current_lower']==[-highs[2*d] for d in range(3)] and a['current_upper']==[highs[2*d+1] for d in range(3)] and a['physical_jerk_cap']==data['jerk'] and a['current_time']==data['observed'] and a['H_s']==0 and done['source_gate_pass'] is False,'formed current box')
    return dict(complete=done is not None and failure is None,groups=g,obligations=sum(x['obligations'] for x in details),counts=dict(counts),details=details,failure=failure,done=done)


def window(snapshot,axes,origin,held=None):
    need(len(snapshot['cells'])==200 and snapshot['H_s']==0 and snapshot['not_reachable_window'] is True,'all continuous cells');cm=continuous.current_math;geom=continuous.geometry
    reference=axes if held is None else held;runs=[];active=False;left=0.;right=0.;inside=0;best=None
    for k,cell in enumerate(snapshot['cells']):
        period=(F(k/200.),F((k+1)/200.));need([cell['start'],cell['end']]==[k/200.,(k+1)/200.],'original closed grid');error=[]
        for j,a in enumerate(axes):
            row=[]
            for d in range(3):
                expected=cm.error(a,origin,d,period)
                if held is not None and a['curve']['mean_pva']!=held[j]['curve']['mean_pva']:
                    delta=[(F(x)-F(y),F(x)-F(y)) for x,y in zip(a['curve']['mean_pva'],held[j]['curve']['mean_pva'])]
                    expected=cm.add(expected,cm.poly(delta,d,cm.elapsed(a['curve'],origin,period)))
                lo,hi=map(F,cell['axis_error'][j][d]);need(lo<=expected[0]<=expected[1]<=hi and max(expected[0]-lo,hi-expected[1])<F(1e-8),'full Taylor coefficient/jerk outer');row.append((lo,hi))
            error.append(row)
        required=geom.gap([a['curve'] for a in reference],origin,period,error);need(F(cell['ideal_gap_budget_m'])>=required and F(cell['ideal_gap_budget_m'])-required<F(1e-7),'same reference ideal geometry')
        radii=[[max(map(abs,pair))+F(2e-10) for pair in a] for a in error]
        for d in (0,1):need(F(cell['balls'][d])**2>=sum((radii[j][d]**2 for j in range(3)),F(0)),'position velocity balls')
        need(F(cell['balls'][2])>=sum((radii[j][0] for j in range(3,6)),F(0)),'orientation ball')
        need(F(cell['balls'][3])>=sum((radii[j][1] for j in range(3,6)),F(0))+(F(snapshot['rate'][0])+F(snapshot['rate'][1]))*radii[3][0]+F(snapshot['rate'][1])*radii[4][0]+F(2e-10),'rate ball')
        in_task=F(origin)+period[1]<=1030;good=in_task and cell['ideal_gap_budget_m']<.005
        need(cell['inside_original_task']==in_task and cell['ideal_cell_sufficient']==good,'unchanged physical gate')
        if in_task:best=cell['ideal_gap_budget_m'] if best is None else min(best,cell['ideal_gap_budget_m'])
        if good:
            inside+=1
            if not active:left=cell['start'];active=True
            right=cell['end']
        elif active:runs.append([left,right]);active=False
    if active:runs.append([left,right])
    for j in (4,5):need(F(snapshot['rate'][j-4])>=max(map(abs,cm.reference(reference[j]['curve'],origin,1,(0,1)))),'held nominal rate')
    longest=max((F(b)-F(a) for a,b in runs),default=F(0))
    need(same(snapshot['runs'],runs) and snapshot['ideal_inside_cells']==inside and snapshot['minimum_inside_ideal_gap_m']==best and F(snapshot['longest_ideal_run_s'])<=longest and longest-F(snapshot['longest_ideal_run_s'])<F(1e-12),'all continuous runs')
    return dict(runs=runs,longest_s=float(longest),cells=200)


def audit(root,inputs,actual):
    data,expected,reference=bind(root,inputs);axes=[];raw=[]
    old=dict(reference['original_continuous']);runs=[];left=None
    for cell in old['cells']:
        if cell['ideal_cell_sufficient']:
            if left is None:left=cell['start']
            right=cell['end']
        elif left is not None:runs.append([left,right]);left=None
    if left is not None:runs.append([left,right])
    old['runs']=runs;old_window=window(old,reference['reference'],reference['origin'])
    for a in range(6):
        with (actual/f'axis{a}.cpj').open('rb') as f:records=[v for tag,payload,v in cpj.records(f)]
        r=axis_audit(data[a],expected[a],records);raw.append(r)
        if r['done']:axes.append(r['done']['formed'])
    complete=all(r['complete'] and all(x['tight'] for x in r['details']) for r in raw);transaction=json.loads((actual/'transaction.json').read_bytes()) if (actual/'transaction.json').exists() else None
    if transaction is not None:finite_tree(transaction)
    launcher=json.loads((actual/'launcher.json').read_bytes());finite_tree(launcher)
    worker_bound=max((r['done']['elapsed_before_done_ms'] for r in raw if r['done']),default=None)
    result=dict(old_window=old_window,pass_completed_group_math=True,transaction_available=transaction is not None,launcher=launcher,query_delivery_ms=None if transaction is None else transaction['query_delivery_ms'],query_delivery_lower_bound_ms=worker_bound,complete=complete,completed_groups=sum(r['groups'] for r in raw),obligations=sum(r['obligations'] for r in raw),axes=raw,pass_math=complete,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    if complete and transaction is not None and (actual/'comparison.json').exists():
        comp=json.loads((actual/'comparison.json').read_bytes());finite_tree(comp)
        need(same(json.loads((actual/'comparison_input.json').read_bytes()),dict(origin=reference['origin'],reference=reference['reference'],axes=axes)),'comparison full input identity')
        windows={k:window(comp[k],reference['reference'] if k=='old' else axes,reference['origin'],reference['reference'] if k=='held' else None) for k in ('old','own','held')}
        old=reference['original_continuous'];need(same([{k:v for k,v in c.items()} for c in comp['old']['cells']],old['cells']),'original old200 cells unchanged')
        no_worse=all(F(a['current_lower'][d])>=F(b['current_lower'][d])-F(1e-9)*max(F(1),abs(F(b['current_lower'][d]))) and F(a['current_upper'][d])<=F(b['current_upper'][d])+F(1e-9)*max(F(1),abs(F(b['current_upper'][d]))) for a,b in zip(axes,reference['reference']) for d in range(3))
        improvement=windows['held']['longest_s']-windows['old']['longest_s'];window_gate=improvement>=.005-1e-12 and windows['held']['longest_s']>=.160-1e-12
        clock=json.loads((actual/'completion_clock.json').read_bytes());cost=cost_gate(transaction,clock) and launcher['exit']==0 and launcher['launcher_total_ms']<=450.
        need(launcher['launcher_total_ms']>=clock['parent_including_report_fsync_ms'],'launcher includes imports transaction and exit')
        need(transaction['exits']==[0]*6 and not transaction['failures'] and transaction['completed_axes']==6 and transaction['adoptable'] is False and transaction['observation_to_publication_ms'] is None and transaction['handover_ms'] is None and transaction['command_adoption_ms'] is None,'actual complete clocks and no source claim')
        result.update(windows=windows,no_worse_current_box=no_worse,window_gain_s=improvement,window_gate=window_gate,cost_gate=cost,query_delivery_ms=transaction['query_delivery_ms'],parent_including_report_fsync_ms=clock['parent_including_report_fsync_ms'],development_pass=complete and no_worse and window_gate and cost)
    else:result.update(development_pass=False,cost_gate=False,window_gate=False,windows=None,reason='incomplete or loose cohort; missing candidate window; retained parent report failure')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','inputs','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();r=audit(a.root,a.inputs,a.actual);dump(a.output,r);print(json.dumps({k:v for k,v in r.items() if k!='axes'}))
