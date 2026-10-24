"""Independent all376 endpoint proofs and closed-cell analytic curvature/chord geometry."""
import argparse
from fractions import Fraction as F
import json
import math
from pathlib import Path
from row_chord_data import prepared,HERE,cohort,module,need,same,dump,finite_tree,cpj
old=module('row_chord_demand_math',HERE/'contact_demand_witness_offline/reader.py')
demand=old
from collections import Counter

def endpoint_audit(data,groups,records,signs=(-1,1,-1,1),upper_check=None,family_check=None):
    models=data['models'];families=[];points={};details=[];pending_u=[];pending_l=[];declared=None;counts=Counter();g=0
    for idx,r in enumerate(records):
        need(g<len(signs),'record group range');qmap={q['leaf']:q for q in groups[g]};kind=r['record']
        if kind=='directions':
            need(declared is None and type(r['group']) is int and type(r['axis']) is int and r['group']==g and r['axis']==data['axis'] and r['derivative']==0 and r['sign']==signs[g],'direction group')
            declared=r['queries'];need(len(declared)==len(models),'all current directions')
            for i,q in enumerate(declared):
                expected=qmap[i];need(set(q)=={'leaf','id','revision','q','constant_interval','pad'} and same({k:q[k] for k in ('leaf','id','revision','q')},{k:expected[k] for k in ('leaf','id','revision','q')}),'declared endpoint q and version')
                lo,hi=demand.interval(q['constant_interval']);need(lo<=F(expected['constant_exact'])<=hi,'exact constant outer')
            continue
        need(declared is not None,'directions before work')
        if kind in ('upper','lower'):
            i=r['leaf'];need(type(i) is int and i in qmap and type(r['group']) is int and type(r['revision']) is int and r['group']==g and r['revision']==models[i]['revision'] and same(r['q'],qmap[i]['q']),'actual transaction identity');counts[kind]+=1
            if kind=='upper':
                counts['native']+=r['raw']['backend_attempted'];pending_u.append(r)
                if r['admitted']:(upper_check or demand.upper)(models[i],qmap[i],r)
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
                need(f['axis']==models[i]['axis'] and f['columns']==models[i]['problem']['columns'] and f['original_rows']==len(models[i]['problem']['b']),'target full original family')
                if family_check:family_check(models[i],qmap[i],f,p)
                else:need(p['rows']==f['rows'],'target full original rows')
            elif fid==-2:need(i in events and list(zip(p['rows'],p['weights']))==[(k,w) for k,w in enumerate(events[i]['weights']) if w>0],'direct current certificate')
            else:need(fid==-1 and p['rows']==p['weights']==[],'zero original unit box')
            high.append(demand.certificate(models[i],qmap[i],p))
        lg,li=r['lower_group'],r['lower_leaf'];need(type(lg) is int and type(li) is int and (lg,li) in points and li in qmap and lg<=g,'actual strict point provenance')
        lower=F(r['lower']);upper=max(high);exact=F(qmap[li]['constant_exact'])+sum((F(a)*v for a,v in zip(qmap[li]['q'],points[lg,li])),F(0))
        need(lower<=exact and upper==F(r['upper']) and lower<=upper,'global rigorous lower and upper');tight=upper-lower<=F(1e-9)*max(F(1),abs(lower));need(r['tight']==tight,'tightness decision');need(tight,'fixed endpoint tightness gate')
        details.append(dict(group=g,obligations=len(models),tight=tight,gap_exact=str(upper-lower),upper=r['upper'],math_ms=r['math_ms']))
        g+=1;declared=None;pending_u=[];pending_l=[]
    need(g==len(signs) and not pending_u and not pending_l and declared is None,'all complete endpoint groups')
    return dict(complete=True,groups=g,obligations=sum(x['obligations'] for x in details),counts=dict(counts),details=details)

def coefficients(spec,left,right,d):
    g=cohort.continuous.geometry;v=g.iv;interval=g.interval;s=interval(left,right);w=v(spec['frequency']);sn=g.mp.iv.sin(w*s);cs=g.mp.iv.cos(w*s)
    if d==0:terms=[v(1),s,sn,cs-v(1),s*cs,-s*sn,v(0)]
    else:terms=[v(0),v(0),-w*w*sn,-w*w*cs,-2*w*sn-w*w*s*cs,-2*w*cs+w*w*s*sn,v(0)]
    if not spec['harmonic']:terms=[v(1),s] if d==0 else [v(0),v(0)]
    return [term*v(scale) for term,scale in zip(terms,spec['scale'])]


def direction_rounding(spec,s,sign,q):
    geom=cohort.continuous.geometry;coefs=coefficients(spec,s,s,0)
    return sum((max(map(abs,geom.bounds(sign*x-geom.iv(z)))) for x,z in zip(coefs,q)),F(0))


def chord_maximum(a,b,c):
    a,b,c=F(a),F(b),F(c);need(c>=0,'nonnegative bow')
    if c==0 or abs(b-a)>=c:return max(a,b)
    return (a+b)/2+c/4+(b-a)**2/(4*c)


def check_clocks(timing,runner,launcher,math_gate,improved):
    finite_tree([timing,runner,launcher])
    need(timing['record']=='timing' and type(runner['exit']) is int and runner['exit']==(0 if math_gate and improved else 1) and type(launcher['exit']) is int and launcher['exit']==0 and runner['failure'] is None,'retained status and clocks')
    for result in (runner,launcher):
        need(all(result[k] is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'no clock-only source qualification')
    values=[timing[k]for k in ('dom_ms','core_inclusive_ms','internal_inclusive_ms')]+[runner['subprocess_through_fsync_ms'],launcher['launcher_total_ms']]
    need(all(type(x)in (float,int)for x in values),'numeric actual clock values');dom,core,internal,subprocess,whole=values
    need(0<=dom and 0<=core<=internal<=subprocess<=whole and abs(dom+core-internal)<1e-6,'inclusive clock scopes')
    return core<=25. and whole<=450.


def audit(root,input_path,actual):
    data=json.loads(input_path.read_bytes());finite_tree(data);need(same(data,prepared(root)),'original all94 P/spec/reference whitelist');models=data['models'];origin=data['origin'];a,b=data['a'],data['b'];mean=data['reference_axes'][2]['curve']['mean_pva']
    with (actual/'raw.cpj').open('rb') as f:records=[v for _,_,v in cpj.records(f)]
    if any(r['record']=='failure' for r in records):return dict(pass_math=False,complete=False,failure=[r for r in records if r['record']=='failure'],development_pass=False,source_gate_pass=False,full_offline_goal_pass=False)
    directions=[r for r in records if r['record']=='directions'];need(len(directions)==4,'all four endpoint groups');expected=[];geom=cohort.continuous.geometry;cm=cohort.continuous.current_math;v=geom.iv;bounds=geom.bounds
    for group,r in enumerate(directions):
        tau=(a,b)[group//2];sign=2*(group%2)-1;need(r['group']==group and r['tau']==tau and r['sign']==sign and r['derivative']==0 and len(r['queries'])==94,'future position endpoint protocol');queries=[]
        ref=cm.reference(data['reference_axes'][2]['curve'],origin,0,(tau,tau));need(ref[0]==ref[1],'exact quadratic endpoint')
        for i,q in enumerate(r['queries']):
            m=models[i];spec=m['spec'];s=F(origin)+F(tau)-F(spec['reference']);rounding=direction_rounding(spec,s,sign,q['q']);R=F(spec['amplitude'])*F(spec['radius'])**2*s*s/2
            need(F(q['pad'])>=R+rounding+F(2e-10) and F(q['pad'])-R-rounding-F(2e-10)<F(1e-7),'unchanged physical endpoint padding')
            exact=F(q['pad'])+sign*(F(spec['offset'])-ref[0]);lo,hi=old.interval(q['constant_interval']);need(lo<=exact<=hi,'exact constant enclosure')
            queries.append(dict(leaf=i,id=m['id'],revision=m['revision'],q=q['q'],constant_exact=str(exact),pad=q['pad']))
        expected.append(queries)
    endpoint_records=[r for r in records if r['record'] in ('directions','upper','lower','group')];endpoint=endpoint_audit(dict(models=models,axis=2),expected,endpoint_records)
    points={}
    for r in endpoint_records:
        if r['record']=='lower':points[r['group'],r['leaf']]=old.lower(models[r['leaf']],expected[r['group']][r['leaf']],r)
    groups=[r for r in records if r['record']=='group'];need([r['id']for r in groups]==list(range(4)),'all4 results');lower=[None,None]
    for i,r in enumerate(groups):
        tau=(a,b)[i//2];sign=2*(i%2)-1;leaf=r['lower_leaf'];m=models[leaf];spec=m['spec'];s=F(origin)+F(tau)-F(spec['reference']);point=points[r['lower_group'],leaf]
        value=v(sign*(F(spec['offset'])-cm.reference(data['reference_axes'][2]['curve'],origin,0,(tau,tau))[0])+F(spec['amplitude'])*F(spec['radius'])**2*s*s/2+F(2e-10))
        for q,x in zip(coefficients(spec,s,s,0),point):value+=sign*q*v(x)
        lo,hi=bounds(value);stored=list(map(F,r['analytic_lower_interval']));need(stored[0]<=lo<=hi<=stored[1] and stored[1]-stored[0]<F(1e-8),'analytic endpoint strict lower')
        lower[i%2]=stored[0] if lower[i%2] is None else max(lower[i%2],stored[0])
    chords=[r for r in records if r['record']=='chord'];need(len(chords)==94 and [r['leaf']for r in chords]==list(range(94)),'all188 continuous obligations');upper=[None,None]
    for i,r in enumerate(chords):
        m=models[i];spec=m['spec'];need(r['id']==m['id'] and r['revision']==m['revision'],'chord current identity');left=F(origin)+F(a)-F(spec['reference']);right=F(origin)+F(b)-F(spec['reference'])
        required=abs(F(mean[2]))+sum((max(map(abs,bounds(q))) for q in coefficients(spec,left,right,2)),F(0));M=F(r['curvature']);need(M>=required,'analytic whole-cell curvature')
        c=M*(F(b)-F(a))**2/2
        for sign in (0,1):
            p0=next(p for p in groups[sign]['proofs'] if p['leaf']==i);p1=next(p for p in groups[sign+2]['proofs'] if p['leaf']==i)
            exact=chord_maximum(p0['upper'],p1['upper'],c);U=F(r['upper'][sign]);need(U>=exact and U-exact<F(1e-8),'complete nonnegative chord maximum');upper[sign]=U if upper[sign] is None else max(upper[sign],U)
    comparisons=[r for r in records if r['record']=='comparison'];summaries=[r for r in records if r['record']=='summary'];need(len(comparisons)==len(summaries)==1 and records[-1] is summaries[0],'complete output');comp=comparisons[0];summary=summaries[0];need(list(map(F,comp['upper']))==upper and list(map(F,comp['lower']))==lower,'global continuous extrema')
    gaps=[U-L for U,L in zip(upper,lower)];need(all(x>=0 for x in gaps),'continuous L below U');math_gate=all(x<=F(50e-6) for x in gaps);need(comp['math_gate']==math_gate,'continuous tightness gate')
    baseline=comp['baseline'];counts={'continuous_derivative_intervals':0,'continuous_snapshots':0};cohort.continuous.check_continuous(dict(axes=data['reference_axes'],continuous=baseline,origin=origin),counts)
    oldcell=baseline['cells'][31];new=comp['new_cell'];need(new['start']==a and new['end']==b,'same closed cell')
    errors=new['axis_error'];need(errors[2][0]==[-float(upper[0]),float(upper[1])],'new signed closed interval')
    for j in range(6):
        for d in range(3):
            if (j,d)!=(2,0):need(same(errors[j][d],oldcell['axis_error'][j][d]),'preserve other baseline errors')
    rational=[[tuple(map(F,pair))for pair in axis]for axis in errors];budget=F(new['ideal_gap_budget_m']);required=geom.gap([r['curve']for r in data['reference_axes']],origin,(F(a),F(b)),rational)
    need(required<=budget and budget-required<F(1e-7),'same six-axis physical gap budget');radii=[[max(map(abs,pair))+F(2e-10)for pair in axis]for axis in rational]
    for d in (0,1):need(F(new['balls'][d])**2>=sum((radii[j][d]**2 for j in range(3)),F(0)),'recomputed translational balls')
    need(F(new['balls'][2])>=sum((radii[j][0]for j in range(3,6)),F(0)),'recomputed angle ball')
    need(F(new['balls'][3])>=sum((radii[j][1]for j in range(3,6)),F(0))+(F(baseline['rate'][0])+F(baseline['rate'][1]))*radii[3][0]+F(baseline['rate'][1])*radii[4][0]+F(2e-10),'recomputed angular rate ball')
    improvement=F(oldcell['ideal_gap_budget_m'])-budget;improved=budget<F(.005) and improvement>=F(.0005);need(comp['improvement_gate']==improved and summary['math_gate']==math_gate and summary['improvement_gate']==improved,'fixed development gates')
    counts=endpoint['counts'];need(summary['groups']==4 and summary['obligations']==376 and summary['chord_obligations']==188 and summary['upper_calls']==counts['upper'] and summary['lower_calls']==counts['lower'] and summary['native_calls']==counts['native'] and summary['phases']==counts['phase'],'all actual work accounted')
    need(summary['H_s']==0 and summary['source_gate_pass'] is False and summary['adoptable'] is False and summary['full_offline_goal_pass'] is False,'no source qualification')
    timing=json.loads((actual/'native.stderr').read_bytes());runner=json.loads((actual/'runner.json').read_bytes());launcher=json.loads((actual/'launcher.json').read_bytes());cost=check_clocks(timing,runner,launcher,math_gate,improved)
    core=timing['core_inclusive_ms'];whole=launcher['launcher_total_ms']
    residual=max(sum(max(map(abs,pair))for pair in p['residual'])for g in groups for p in g['proofs']);duals=[x for r in endpoint_records if r['record']=='upper' and r['raw']['backend'] is not None for x in r['raw']['backend']['dual']]
    return dict(pass_math=True,endpoint_groups=4,endpoint_obligations=376,chord_obligations=188,endpoint_details=endpoint['details'],max_residual_l1_upper_m=residual,actual_backend_negative_duals=sum(x<0 for x in duals),counts=counts,continuous_gaps_m=list(map(float,gaps)),continuous_math_gate=math_gate,old_cell_budget_m=float(F(oldcell['ideal_gap_budget_m'])),new_cell_budget_m=float(budget),improvement_m=float(improvement),improvement_gate=improved,core_inclusive_ms=core,dom_ms=timing['dom_ms'],internal_inclusive_ms=timing['internal_inclusive_ms'],launcher_total_ms=whole,cost_gate=cost,development_pass=math_gate and improved and cost,
                old_complete_window_s=baseline['longest_ideal_run_s'],new_complete_window_executed=False,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();r=audit(a.root,a.input,a.actual);dump(a.output,r);print({k:v for k,v in r.items()})
