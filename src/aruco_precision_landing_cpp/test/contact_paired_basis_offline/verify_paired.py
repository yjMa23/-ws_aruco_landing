"""Exact original-row sign transfer, residuals, whole physical cell and paid-L diagnostics."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline'))
from physical_data import prepared,row,cohort,module,need,same,finite_tree,cpj
HERE=Path(__file__).resolve().parent.parent
physical=module('paired_physical_frames',HERE/'contact_physical_interpolation_offline/verify_physical.py')
paid=module('paired_original_paid_reader',HERE/'contact_initial_strict_lower_offline/verify_initial_lower.py')
demand=row.demand


def rank(matrix):
    a=[list(map(F,r))for r in matrix];n=len(a);k=0
    for col in range(n):
        pivot=next((i for i in range(k,n)if a[i][col]),None)
        if pivot is None:continue
        a[k],a[pivot]=a[pivot],a[k];v=a[k][col];a[k]=[x/v for x in a[k]]
        for i in range(k+1,n):
            v=a[i][col];a[i]=[x-v*y for x,y in zip(a[i],a[k])]
        k+=1
    return k


def basis(model,record):
    finite_tree(record);rows,bounds=demand.original(model);n=model['problem']['columns'];need(type(record['ready'])is bool and record['id']==model['id'] and record['revision']==model['revision'],'current basis identity')
    need(type(record['total_s'])in (int,float)and record['total_s']>=0,'actual complete basis cost');pairs=record['pairs'];scales=record['scale']
    if not record['ready']:need(pairs==scales==[]and isinstance(record['reason'],str),'explicit failed preparation');return
    need(len(pairs)==len(scales)==n and len({tuple(p)for p in pairs})==n,'n distinct selected pairs')
    for pair,scale in zip(pairs,scales):
        need(len(pair)==2 and all(type(i)is int and 0<=i<len(rows)for i in pair),'original pair indices');a,b=pair
        need(any(rows[a]) and next(x for x in rows[a]if x)>0 and all(x==-y for x,y in zip(rows[a],rows[b])),'exact canonical opposite original rows')
        for i in pair:need((bounds[i],i)==min((value,j)for j,(other,value)in enumerate(zip(rows,bounds))if other==rows[i]),'tightest original rhs and first tie')
        expected=float(bounds[a])/2.+float(bounds[b])/2.;need(type(scale)is float and scale>0. and scale==expected,'fixed numeric half width scaling')
    need(rank([[rows[pair[0]][k]for pair in pairs]for k in range(n)])==n,'exact selected full rank')


def proposal(model,query,prep,record):
    finite_tree(record);need(record['valid']is True and type(record['unitbox'])is bool and record['unitbox']==(not prep['ready']) and record['id']==model['id'] and record['revision']==model['revision'] and same(record['q'],query['q']),'current valid proposal identity')
    need(type(record['total_s'])in (int,float)and record['total_s']>=0,'complete query cost');expected={};w=record['signed_coefficients']
    if prep['ready']:
        need(len(w)==model['problem']['columns'],'all signed coefficients')
        for pair,scale,value in zip(prep['pairs'],prep['scale'],w):
            value=value/scale
            if value!=0.:index=pair[value<0.];expected[index]=expected.get(index,0.)+abs(value)
    else:need(w==[],'no fabricated fallback coefficients')
    need(record['rows']==sorted(expected) and record['weights']==[expected[i]for i in sorted(expected)],'negative signed terms transferred, never clipped')
    return demand.certificate(model,query,record)


def owner(data,axis,sign,records):
    models=data['axes'][axis]['models'];n=len(models);index=1;preps=[];kernel=F(0);proposals={};groups=[]
    for leaf in range(n):
        r=records[index];index+=1;need(r['record']=='pair_basis'and r['leaf']==leaf,'ordered complete preparation');basis(models[leaf],r);preps.append(r);kernel+=F(r['total_s'])
    for group in range(2):
        directions=records[index];index+=1;tau=(data['a'],data['b'])[group];need(directions['record']=='directions'and directions['group']==group and directions['axis']==axis and directions['sign']==sign and directions['tau']==tau and directions['derivative']==0 and len(directions['queries'])==n,'ordered original complete directions');bounds=[]
        ref=cohort.continuous.current_math.reference(data['reference_axes'][axis]['curve'],data['origin'],0,(tau,tau));need(ref[0]==ref[1],'exact quadratic reference')
        for leaf,q in enumerate(directions['queries']):
            model=models[leaf];spec=model['spec'];s=F(data['origin'])+F(tau)-F(spec['reference']);need(q['leaf']==leaf and q['id']==model['id']and q['revision']==model['revision'] and len(q['q'])==model['problem']['columns'],'original model q identity')
            required=F(spec['amplitude'])*F(spec['radius'])**2*s*s/2+row.direction_rounding(spec,s,sign,q['q'])+F(2e-10);need(F(q['pad'])>=required and F(q['pad'])-required<F(1e-7),'original frequency remainder and rounding pad');constant=F(q['pad'])+sign*(F(spec['offset'])-ref[0]);lo,hi=demand.interval(q['constant_interval']);need(lo<=constant<=hi,'exact same constant outer')
            query=dict(q=q['q'],constant_exact=str(constant));r=records[index];index+=1;need(r['record']=='proposal'and r['group']==group and r['leaf']==leaf,'all ordered proposals');value=proposal(model,query,preps[leaf],r);bounds.append(value);proposals[group,leaf]=r;kernel+=F(r['total_s'])
        r=records[index];index+=1;need(r['record']=='proposal_group'and r['group']==group and r['proposals']==n and r['LP_lower']is None and F(r['upper'])==max(bounds),'complete proposal-only group');groups.append(r)
    upper=None
    for leaf,model in enumerate(models):
        r=records[index];index+=1;spec=model['spec'];required=abs(F(data['reference_axes'][axis]['curve']['mean_pva'][2]))
        if spec['harmonic']:required+=F(spec['amplitude'])*max(map(abs,map(F,model['interval'])))**2
        need(r['record']=='physical_interpolation'and r['leaf']==leaf and r['id']==model['id']and r['revision']==model['revision'],'all original physical interpolation obligations');M=F(r['curvature']);need(M>=required and M-required<F(1e-8),'original true physical curvature')
        exact=row.chord_maximum(proposals[0,leaf]['upper'],proposals[1,leaf]['upper'],M*(F(data['b'])-F(data['a']))**2/2);U=F(r['upper']);need(U>=exact and U-exact<F(1e-8),'whole physical curve upper');upper=U if upper is None else max(upper,U)
    r=records[index];need(index==len(records)-1 and r['record']=='owner_end'and r['groups']==2 and r['proposals']==2*n and r['interpolation_obligations']==n and F(r['upper'])==upper and r['native_calls']==0 and r['source_gate_pass']is False and r['adoptable']is False,'complete owner no runtime LP or adoption')
    return dict(upper=upper,proposals=proposals,groups=groups,kernel_ms=float(kernel*1000),fallbacks=sum(r['unitbox']for r in proposals.values()))


def clocks(parts,timing,runner,launcher,summary,complete):
    finite_tree([timing,runner,launcher]);need(timing['record']=='timing'and type(runner['exit'])is int and runner['exit']==(0 if complete else 1)and runner['failure']is None and launcher['exit']==0,'retained exits');need(all(r[k]is False for r in (runner,launcher)for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'no standalone source qualification')
    values=[timing[k]for k in ('dom_ms','core_inclusive_ms','internal_inclusive_ms')]+[runner['subprocess_through_fsync_ms'],launcher['launcher_total_ms']];need(all(type(x)in (int,float)for x in values),'actual finite clock types');dom,core,internal,subprocess,whole=values;need(0<=dom and 0<=core<=internal<=subprocess<=whole and abs(dom+core-internal)<1e-6,'complete clock scopes');need(len(parts)==12 and 0<=summary['joined_ms']<=core,'all owners join inside core')
    for part,clock in parts:need(0<=clock['begin_ms']<=clock['finish_ms']<=summary['joined_ms'],'all slow owner clocks retained')
    return core<=25. and whole<=450.


def geometry(data,comparison,upper):
    baseline=comparison['baseline'];counts={'continuous_derivative_intervals':0,'continuous_snapshots':0};cohort.continuous.check_continuous(dict(axes=data['reference_axes'],continuous=baseline,origin=data['origin']),counts);old=baseline['cells'][31];new=comparison['new_cell'];need(new['start']==data['a']and new['end']==data['b']and comparison['new_complete_window_executed']is False,'same original cell not complete new window')
    for j in range(6):
        need(new['axis_error'][j][0]==[-float(upper[j][0]),float(upper[j][1])],'all new position bounds')
        for d in (1,2):need(same(new['axis_error'][j][d],old['axis_error'][j][d]),'old derivative comparison unchanged')
    error=[[tuple(map(F,pair))for pair in axis]for axis in new['axis_error']];g=cohort.continuous.geometry;budget=F(new['ideal_gap_budget_m']);required=g.gap([r['curve']for r in data['reference_axes']],data['origin'],(F(data['a']),F(data['b'])),error);need(required<=budget and budget-required<F(1e-7),'same original full cell geometry');radii=[[max(map(abs,pair))+F(2e-10)for pair in axis]for axis in error]
    for d in (0,1):need(F(new['balls'][d])**2>=sum((radii[j][d]**2 for j in range(3)),F(0)),'translational balls')
    need(F(new['balls'][2])>=sum((radii[j][0]for j in range(3,6)),F(0)),'angle ball');need(F(new['balls'][3])>=sum((radii[j][1]for j in range(3,6)),F(0))+(F(baseline['rate'][0])+F(baseline['rate'][1]))*radii[3][0]+F(baseline['rate'][1])*radii[4][0]+F(2e-10),'angular-rate ball');gate=budget<F(.005)and F(old['ideal_gap_budget_m'])-budget>=F(.0005);need(comparison['geometry_gate']==gate,'reported standalone geometry gate');return gate,float(budget),old['ideal_gap_budget_m'],baseline['longest_ideal_run_s']


def audit(root,input_path,actual):
    data=json.loads(input_path.read_bytes());finite_tree(data);need(same(data,prepared(root)),'same complete original275 input, no paid-L seed')
    with (actual/'raw.cpj').open('rb')as f:records=[r for _,_,r in cpj.records(f)]
    if any(r['record']=='failure'for r in records):return dict(pass_math=False,complete=False,candidate_gate=False,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    need(records[0]['kind']=='PAIRED_BASIS_INITIAL_PROPOSAL'and records[0]['paid_L_in_runtime_input']is False,'explicit initial-only source');parts=physical.streams(records);summary=records[-1];complete=all(clock['complete']for part,clock in parts);timing=json.loads((actual/'native.stderr').read_bytes());runner=json.loads((actual/'runner.json').read_bytes());launcher=json.loads((actual/'launcher.json').read_bytes());cost=clocks(parts,timing,runner,launcher,summary,complete)
    if not complete:return dict(pass_math=False,complete=False,failures=[part[-1]for part,clock in parts if not clock['complete']],candidate_gate=False,cost_gate=cost,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    owners=[owner(data,id//2,id%2*2-1,part)for id,(part,clock)in enumerate(parts)];upper=[[owners[2*j+k]['upper']for k in (0,1)]for j in range(6)];need([[F(x)for x in pair]for pair in records[-2]['upper']]==upper,'same six signed physical bounds');geo,budget,oldbudget,oldwindow=geometry(data,records[-2],upper)
    need(summary['all_owners_complete']is True and summary['groups']==24 and summary['proposals']==1100 and summary['interpolation_obligations']==550 and summary['geometry_gate']==geo and summary['native_calls']==summary['strict_calls']==summary['H_s']==0 and all(summary[k]is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'complete standalone counts no qualification')
    reference=(root/'build/contact_initial_strict_lower_20261025').resolve().parent;reference_input=reference/'frozen_execution/input.json';reference_actual=reference/'actual';need(input_path.read_bytes()==reference_input.read_bytes(),'same paid reference input');old=paid.audit(root,reference_input,reference_actual);need(old['pass_math']and old['complete'],'parent strict LP proof, not its failed timing')
    with (reference_actual/'raw.cpj').open('rb')as f:oldrecords=[paid.previous.expand(r)for _,_,r in cpj.records(f)]
    coverage={j:dict(axis=j,requests=0,covered=0)for j in range(6)};gaps=[]
    for id,((part,clock),(oldpart,oldclock))in enumerate(zip(parts,physical.streams(oldrecords))):
        original_groups={r['id']:r for r in oldpart if r['record']=='group'}
        for (group,leaf),p in owners[id]['proposals'].items():gaps.append(dict(owner=id,group=group,leaf=leaf,gap_to_paid_global_L=float(F(p['upper'])-F(original_groups[group]['lower']))))
        for r in oldpart:
            if r['record']!='upper':continue
            candidate=owners[id]['proposals'][r['group'],r['leaf']];need(same(candidate['q'],r['q'])and candidate['revision']==r['revision'],'same historical query/version comparison');L=F(original_groups[r['group']]['lower']);c=coverage[id//2];c['requests']+=1;c['covered']+=F(candidate['upper'])<=L+F(1e-9)*max(F(1),abs(L))
    for r in coverage.values():r['half_coverage_gate']=2*r['covered']>=r['requests']
    covered=all(coverage[j]['half_coverage_gate']for j in (2,4,5));need(sum(r['requests']for r in coverage.values())==173,'all original paid upper obligations');diagnostics=[]
    for id,(part,clock)in enumerate(parts):
        duration=clock['finish_ms']-clock['begin_ms'];need(0<=owners[id]['kernel_ms']<=duration,'all preparation/query cost included');diagnostics.append(dict(owner=id,elapsed_ms=duration,kernel_ms=owners[id]['kernel_ms'],outside_kernel_ms=duration-owners[id]['kernel_ms']))
    return dict(pass_math=True,complete=True,proposals=1100,physical_interpolation_obligations=550,coverage=list(coverage.values()),optimistic_coverage_gate=covered,paid_L_not_used_by_producer=True,coverage_is_not_online_avoidance=True,gaps_to_paid_global_L=gaps,unitbox_fallbacks=sum(o['fallbacks']for o in owners),geometry_gate=geo,new_cell_budget_m=budget,old_cell_budget_m=oldbudget,old_complete_window_s=oldwindow,new_complete_window_executed=False,cost_gate=cost,core_inclusive_ms=timing['core_inclusive_ms'],dom_ms=timing['dom_ms'],internal_inclusive_ms=timing['internal_inclusive_ms'],runner_through_fsync_ms=runner['subprocess_through_fsync_ms'],launcher_total_ms=launcher['launcher_total_ms'],per_owner=diagnostics,candidate_gate=covered and cost,development_pass=False,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();result=audit(a.root,a.input,a.actual)
    with a.output.open('x')as out:json.dump(result,out,indent=2,allow_nan=False);out.write('\n')
    print(json.dumps({k:v for k,v in result.items()if k!='gaps_to_paid_global_L'}))
