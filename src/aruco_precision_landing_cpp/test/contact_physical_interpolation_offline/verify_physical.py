"""Independent original-row endpoint proofs, physical interpolation and whole transaction clocks."""
import argparse
from collections import Counter
from fractions import Fraction as F
import json
from pathlib import Path
from physical_data import prepared,cohort,row,need,same,dump,finite_tree,cpj


def streams(records):
    need(records and records[0]['record']=='setup' and records[-1]['record']=='summary','complete outer records');out=[];i=1
    for owner in range(12):
        axis,side=divmod(owner,2);sign=side*2-1;start=i
        while i<len(records) and records[i]['record']!='owner_clock':i+=1
        need(i<len(records),'all owner clocks');part=records[start:i];clock=records[i];i+=1
        need(part and part[0]['record']=='owner_begin' and part[-1]['record'] in ('owner_end','owner_failure'),'owner record boundaries')
        need(all(type(r['axis'])is int and type(r['sign'])is int and r['axis']==axis and r['sign']==sign for r in (part[0],part[-1],clock)),'ordered original axis sign owners')
        need(clock['begin_ms']==part[0]['begin_ms'] and type(clock['complete'])is bool and clock['complete']==(part[-1]['record']=='owner_end'),'actual owner completion')
        out.append((part,clock))
    tail=records[i:];need(len(tail) in (1,2) and tail[-1]['record']=='summary' and (len(tail)==1 or tail[0]['record']=='comparison'),'single aggregate after all owners');return out


def owner_audit(data,axis,sign,records,upper_check=None,family_check=None):
    models=data['axes'][axis]['models'];ref=data['reference_axes'][axis]['curve'];mean=ref['mean_pva'];origin=data['origin'];a,b=data['a'],data['b'];cm=cohort.continuous.current_math;geom=cohort.continuous.geometry;v=geom.iv;bounds=geom.bounds
    directions=[r for r in records if r['record']=='directions'];need(len(directions)==2,'two signed endpoint groups');expected=[]
    for group,r in enumerate(directions):
        tau=(a,b)[group];need(r['group']==group and r['axis']==axis and r['sign']==sign and r['tau']==tau and r['derivative']==0 and len(r['queries'])==len(models),'fixed endpoint directions');queries=[]
        reference=cm.reference(ref,origin,0,(tau,tau));need(reference[0]==reference[1],'exact quadratic endpoint')
        for leaf,q in enumerate(r['queries']):
            m=models[leaf];spec=m['spec'];s=F(origin)+F(tau)-F(spec['reference']);required=F(spec['amplitude'])*F(spec['radius'])**2*s*s/2+row.direction_rounding(spec,s,sign,q['q'])+F(2e-10)
            need(F(q['pad'])>=required and F(q['pad'])-required<F(1e-7),'original physical frequency and rounding pad');exact=F(q['pad'])+sign*(F(spec['offset'])-reference[0])
            queries.append(dict(leaf=leaf,id=m['id'],revision=m['revision'],q=q['q'],pad=q['pad'],constant_exact=str(exact)))
        expected.append(queries)
    endpoint=[r for r in records if r['record'] in ('directions','upper','lower','group')];proof=row.endpoint_audit(dict(models=models,axis=axis),expected,endpoint,signs=(sign,sign),upper_check=upper_check,family_check=family_check);points={}
    for r in endpoint:
        if r['record']=='lower':points[r['group'],r['leaf']]=row.old.lower(models[r['leaf']],expected[r['group']][r['leaf']],r)
    groups=[r for r in records if r['record']=='group'];lower=None
    for group,r in enumerate(groups):
        tau=(a,b)[group];leaf=r['lower_leaf'];spec=models[leaf]['spec'];s=F(origin)+F(tau)-F(spec['reference']);point=points[r['lower_group'],leaf]
        value=v(sign*(F(spec['offset'])-cm.reference(ref,origin,0,(tau,tau))[0])+F(spec['amplitude'])*F(spec['radius'])**2*s*s/2+F(2e-10))
        for q,x in zip(row.coefficients(spec,s,s,0),point):value+=sign*q*v(x)
        lo,hi=bounds(value);stored=list(map(F,r['analytic_lower_interval']));need(stored[0]<=lo<=hi<=stored[1] and stored[1]-stored[0]<F(1e-8),'analytic paid endpoint LP outer lower');lower=stored[0] if lower is None else max(lower,stored[0])
    interp=[r for r in records if r['record']=='physical_interpolation'];need(len(interp)==len(models) and [r['leaf']for r in interp]==list(range(len(models))),'all physical interpolation obligations');upper=None
    retained={r['id']:r for r in data['reference_axes'][axis]['retained']} if 'retained'in data['reference_axes'][axis] else None
    for leaf,r in enumerate(interp):
        m=models[leaf];spec=m['spec'];need(r['id']==m['id'] and r['revision']==m['revision'],'physical current version');w=m['interval'];required=abs(F(mean[2]))
        if spec['harmonic']:
            need(len(w)==2 and w[0]<=w[1],'original physical frequency domain');required+=F(spec['amplitude'])*max(map(abs,map(F,w)))**2
        if retained is not None:
            physical=retained[m['key'][3]];need(physical['cap']==spec['amplitude'] and same(physical['interval'],w),'original physical cap and domain')
        M=F(r['curvature']);need(M>=required and M-required<F(1e-8),'true physical curvature, not whole LP relaxed curve');c=M*(F(b)-F(a))**2/2
        p0=next(p for p in groups[0]['proofs']if p['leaf']==leaf);p1=next(p for p in groups[1]['proofs']if p['leaf']==leaf);exact=row.chord_maximum(p0['upper'],p1['upper'],c);U=F(r['upper']);need(U>=exact and U-exact<F(1e-8),'whole physical curve interpolation maximum');upper=U if upper is None else max(upper,U)
    end=records[-1];counts=proof['counts'];need(end['groups']==2 and end['obligations']==2*len(models) and end['interpolation_obligations']==len(models) and F(end['upper'])==upper and F(end['lower'])==lower,'complete owner result')
    need(all(end[k]==counts[v]for k,v in [('upper_calls','upper'),('lower_calls','lower'),('native_calls','native'),('phases','phase')]) and end['source_gate_pass'] is False and end['adoptable'] is False,'actual owner counters and no adoption')
    return dict(upper=upper,lower=lower,counts=counts,endpoint_details=proof['details'])


def clocks(parts,timing,runner,launcher,summary,math_gate,improved):
    need(len(parts)==12,'all12 owner clocks required');cost=row.check_clocks(timing,runner,launcher,math_gate,improved);joined=summary['joined_ms'];need(type(joined)in (float,int) and 0<=joined<=timing['core_inclusive_ms'],'all owners joined before complete core')
    durations=[]
    for part,clock in parts:
        begin,end=clock['begin_ms'],clock['finish_ms'];need(type(begin)in (int,float) and type(end)in (int,float) and 0<=begin<=end<=joined,'complete owner causal CPU clock');durations.append(end-begin)
    return cost,durations


def diagnostics(parts,timing,summary):
    owners=[];residuals=[0.]*6;negative=0
    for id,(part,clock)in enumerate(parts):
        frame=sum(r['math_ms']for r in part if r['record']=='group');transactions=[r for r in part if r['record']in ('upper','lower')];backend=1000*sum(r['total_s']for r in transactions)
        native=1000*(sum(r['raw']['backend']['total_s']for r in part if r['record']=='upper' and r['raw']['backend_attempted'])+sum(r['phase']['total_s']for r in part if r['record']=='lower' and r['phase_called']))
        duration=clock['finish_ms']-clock['begin_ms'];need(0<=native<=backend<=frame<=duration,'each independent owner inclusive elapsed ledger')
        owners.append(dict(axis=id//2,sign=id%2*2-1,owner_elapsed_ms=duration,frame_with_callbacks_ms=frame,backend_elapsed_ms=backend,native_elapsed_ms=native,backend_other_ms=backend-native,frame_other_ms=frame-backend,owner_outside_frame_ms=duration-frame))
        for r in part:
            if r['record']=='group':residuals[id//2]=max(residuals[id//2],max(sum(max(map(abs,pair))for pair in p['residual'])for p in r['proofs']))
            if r['record']=='upper' and r['raw']['backend'] is not None:negative+=sum(x<0 for x in r['raw']['backend']['dual'])
    first=min(clock['begin_ms']for part,clock in parts);last=max(clock['finish_ms']for part,clock in parts);joined=summary['joined_ms'];need(0<=first<=last<=joined<=timing['core_inclusive_ms'],'main partition includes all owners')
    return dict(before_first_owner_ms=first,parallel_owners_wall_ms=last-first,after_last_owner_to_join_ms=joined-last,after_join_to_complete_flush_ms=timing['core_inclusive_ms']-joined,per_owner=owners,overlapping_owner_elapsed_values_must_not_be_added_to_core=True,max_residual_l1_upper_by_axis=residuals,actual_backend_negative_duals=negative)


def audit(root,input_path,actual,upper_check=None,record_transform=None,family_check=None):
    data=json.loads(input_path.read_bytes());finite_tree(data);need(same(data,prepared(root)),'original all275 model physical reference whitelist')
    with (actual/'raw.cpj').open('rb')as f:records=[r for _,_,r in cpj.records(f)]
    if record_transform:records=[record_transform(r)for r in records]
    if any(r['record']=='failure'for r in records):return dict(pass_math=False,complete=False,development_pass=False,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    parts=streams(records);summary=records[-1]
    if not all(clock['complete']for part,clock in parts):
        verified=[dict(owner=id,proof=owner_audit(data,id//2,id%2*2-1,part,upper_check=upper_check,family_check=family_check)['counts'])for id,(part,clock)in enumerate(parts)if clock['complete']]
        timing=json.loads((actual/'native.stderr').read_bytes());runner=json.loads((actual/'runner.json').read_bytes());launcher=json.loads((actual/'launcher.json').read_bytes());cost,durations=clocks(parts,timing,runner,launcher,summary,False,False)
        need(summary['all_owners_complete'] is False and summary['math_gate'] is False and summary['improvement_gate'] is False and all(summary[k]is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'partial failure cannot qualify')
        return dict(pass_math=False,complete=False,verified_complete_owners=verified,failures=[part[-1]for part,clock in parts if not clock['complete']],failed_owner_partial_prefix_certified=False,owner_durations_ms=durations,cost_gate=cost,development_pass=False,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    outputs=[owner_audit(data,id//2,id%2*2-1,part,upper_check=upper_check,family_check=family_check)for id,(part,clock)in enumerate(parts)];comp=records[-2];upper=[[outputs[2*j+k]['upper']for k in range(2)]for j in range(6)];lower=[[outputs[2*j+k]['lower']for k in range(2)]for j in range(6)]
    need([[F(v)for v in pair]for pair in comp['upper']]==upper and [[F(v)for v in pair]for pair in comp['lower']]==lower,'global six-axis signed bounds');math_gate=True
    for j in range(6):
        for k in range(2):
            exact=upper[j][k]-lower[j][k];stored=F(comp['gaps'][j][k]);need(0<=exact<=stored and stored-exact<F(1e-12),'outward tightness diagnostic');math_gate&=stored<=F(50e-6)
    baseline=comp['baseline'];counts={'continuous_derivative_intervals':0,'continuous_snapshots':0};cohort.continuous.check_continuous(dict(axes=data['reference_axes'],continuous=baseline,origin=data['origin']),counts);old=baseline['cells'][31];new=comp['new_cell'];need(new['start']==data['a'] and new['end']==data['b'],'same original cell')
    for j in range(6):
        need(new['axis_error'][j][0]==[-float(upper[j][0]),float(upper[j][1])],'six new position intervals')
        for d in (1,2):need(same(new['axis_error'][j][d],old['axis_error'][j][d]),'preserve comparison derivatives')
    error=[[tuple(map(F,pair))for pair in axis]for axis in new['axis_error']];g=cohort.continuous.geometry;budget=F(new['ideal_gap_budget_m']);required=g.gap([r['curve']for r in data['reference_axes']],data['origin'],(F(data['a']),F(data['b'])),error);need(required<=budget and budget-required<F(1e-7),'same original whole-cell geometry')
    radii=[[max(map(abs,pair))+F(2e-10)for pair in axis]for axis in error]
    for d in (0,1):need(F(new['balls'][d])**2>=sum((radii[j][d]**2 for j in range(3)),F(0)),'new translational balls')
    need(F(new['balls'][2])>=sum((radii[j][0]for j in range(3,6)),F(0)),'new angle ball');need(F(new['balls'][3])>=sum((radii[j][1]for j in range(3,6)),F(0))+(F(baseline['rate'][0])+F(baseline['rate'][1]))*radii[3][0]+F(baseline['rate'][1])*radii[4][0]+F(2e-10),'new angular-rate ball')
    improved=budget<F(.005) and F(old['ideal_gap_budget_m'])-budget>=F(.0005);need(comp['math_gate']==math_gate and comp['improvement_gate']==improved and summary['math_gate']==math_gate and summary['improvement_gate']==improved,'frozen necessary math and improvement gates');total=Counter()
    for r in outputs:total.update(r['counts'])
    need(summary['all_owners_complete'] is True and summary['owners']==12 and summary['groups']==24 and summary['obligations']==1100 and summary['interpolation_obligations']==550,'all original obligations')
    need(all(summary[k]==total[v]for k,v in [('upper_calls','upper'),('lower_calls','lower'),('native_calls','native'),('phases','phase')]) and summary['H_s']==0 and all(summary[k]is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'complete actual counters no source qualification')
    timing=json.loads((actual/'native.stderr').read_bytes());runner=json.loads((actual/'runner.json').read_bytes());launcher=json.loads((actual/'launcher.json').read_bytes());cost,durations=clocks(parts,timing,runner,launcher,summary,math_gate,improved)
    return dict(pass_math=True,complete=True,groups=24,endpoint_obligations=1100,interpolation_obligations=550,counts=dict(total),continuous_gaps=comp['gaps'],continuous_math_gate=math_gate,old_cell_budget_m=old['ideal_gap_budget_m'],new_cell_budget_m=float(budget),improvement_gate=improved,core_inclusive_ms=timing['core_inclusive_ms'],dom_ms=timing['dom_ms'],internal_inclusive_ms=timing['internal_inclusive_ms'],runner_through_fsync_ms=runner['subprocess_through_fsync_ms'],launcher_total_ms=launcher['launcher_total_ms'],owner_durations_ms=durations,transaction_diagnostics=diagnostics(parts,timing,summary),cost_gate=cost,development_pass=math_gate and improved and cost,old_complete_window_s=baseline['longest_ideal_run_s'],new_complete_window_executed=False,LP_endpoint_lower_is_not_physical_trajectory_lower=True,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();result=audit(a.root,a.input,a.actual);dump(a.output,result);print(result)
