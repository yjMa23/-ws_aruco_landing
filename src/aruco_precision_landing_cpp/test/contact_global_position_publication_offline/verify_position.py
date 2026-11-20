"""Independent full-P global groups, physical 200-cell output and inclusive cost ledger."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import sys
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_global_physical_publication_preflight_offline'))
    import physical
finally:
    sys.path[:]=_saved
old=physical.old
need=old.need


def members(data,mapping,axis):
    models=sorted(data['axes'][axis]['models'],key=lambda m:m['id']);routes={}
    for index,owner in enumerate(mapping['owners']):
        if owner['axis']!=axis:continue
        need(len(owner['model_ids'])==len(owner['original_leaf_ids']),'ORIGINAL_OWNER_SHAPE')
        for local,(id_,original)in enumerate(zip(owner['model_ids'],owner['original_leaf_ids'])):
            need(id_ not in routes,'UNIQUE_ORIGINAL_MEMBER');routes[id_]=(index,local,original)
    need(set(routes)=={m['id']for m in models},'COMPLETE_ORIGINAL_AXIS')
    for m in models:need(routes[m['id']][2]==m['key'][3],'ORIGINAL_LEAF_IDENTITY')
    return models,routes


def axis_audit(data,mapping,axis,records):
    models,routes=members(data,mapping,axis);mean=data['reference_axes'][axis]['curve']['mean_pva'];families=[];pending=[];strict={};queries=None;ordinal=0;proof_records=[];all_queries=[];failures=[];failed=[];proposals=[];end=None;begin=None;counts=dict(upper=0,lower=0,native=0,phase=0);owner_counts={i:dict(upper=0,lower=0,native=0,phase=0)for i,a in enumerate(mapping['owners'])if a['axis']==axis};endpoints={};current_declaration=None
    for index,r in enumerate(records):
        kind=r['record'];need(r.get('axis')==axis,'SAME_AXIS_RECORD')
        if kind=='axis_begin':
            need(index==0 and begin is None,'SINGLE_AXIS_BEGIN');begin=r['begin_ns'];expected=[dict(id=m['id'],owner_index=routes[m['id']][0],local_leaf=routes[m['id']][1],revision=m['revision'])for m in models];need(r['mapping']==expected and r['complete_original_members']is True,'EXACT_BACKEND_ROUTE');continue
        if kind=='directions':
            need(queries is None and ordinal<4 and not failed,'ONE_GLOBAL_REQUEST');need(r['ordinal']==ordinal and r['group']==ordinal,'GLOBAL_FIXED_ORDER');adapted={**r,'ordinal':(0,1,6,7)[ordinal]};queries,_=old.direction(models,mean,data['origin'],adapted,adapted['ordinal'],ordinal);current_declaration=r;pending=[];continue
        if kind in ('upper','lower'):
            need(queries is not None,'CURRENT_DIRECTION_BEFORE_BACKEND');leaf=r['leaf'];need(type(leaf)is int and 0<=leaf<len(models),'CURRENT_GLOBAL_LEAF');m=models[leaf];owner,local,_=routes[m['id']];need(r['owner_index']==owner and r['local_leaf']==local and r['group']==ordinal and r['revision']==m['revision'] and old.same(r['q'],queries[leaf]['q']),'SAME_ORIGINAL_BACKEND_QUERY')
            native=r['raw']['backend_attempted']if kind=='upper'else r['phase_called'];counts[kind]+=1;counts['native']+=native;owner_counts[owner][kind]+=1;owner_counts[owner]['native']+=native
            if kind=='upper':
                if r['admitted']:old.provider.upper(m,queries[leaf],r)
            else:
                counts['phase']+=r['phase_called'];owner_counts[owner]['phase']+=r['phase_called']
                if r['admitted']:strict[ordinal,leaf]=old.row.demand.lower(m,queries[leaf],r)
            pending.append(r);continue
        if kind=='group':
            need(queries is not None and r['id']==ordinal and r['ordinal']==ordinal and r['tau']==current_declaration['tau'] and r['derivative']==0 and r['sign']==current_declaration['sign'] and r['analytic_zero']is False,'SAME_FULL_GLOBAL_GROUP');need(len(r['proofs'])==len(models) and sorted(p['leaf']for p in r['proofs'])==list(range(len(models))),'ALL_ORIGINAL_PROOFS')
            if r['tight']:
                all_queries.append(queries);proof_records.extend([current_declaration]+pending+[r]);families.extend(r['families_added'])
            else:failed.append(old.failed_group_certificate(models,queries,r,pending,families,strict,axis,ordinal))
            for p in r['proofs']:endpoints[models[p['leaf']]['id'],ordinal]=p['upper']
            queries=None;pending=[];ordinal+=1;continue
        if kind=='coefficient_proposal':
            need(ordinal==4 and queries is None and not failed,'PROPOSALS_AFTER_ALL_GLOBAL_GROUPS');leaf=r['leaf'];need(type(leaf)is int and 0<=leaf<len(models) and models[leaf]['spec']['harmonic'],'ORIGINAL_HARMONIC_LEAF');m=models[leaf];coordinate,sign=r['coordinate'],r['sign'];need(coordinate in (2,3)and sign in (-1,1),'FIXED_COEFFICIENT_REQUEST');q=[0.]*m['problem']['columns'];q[coordinate]=float(sign)
            need(old.same(q,r['q']) and r['id']==m['id'] and r['revision']==m['revision'] and r['constant_interval']==[0.,0.]and r['tight']is False and r['lower']is None and r['native_calls']==0 and len(r['proofs'])==1,'NO_DISCOVERY_OR_FAKE_COEFFICIENT_QUALIFICATION');p=r['proofs'][0];need(p['leaf']==leaf,'COEFFICIENT_CURRENT_LEAF');query=dict(q=q,constant_exact='0')
            if p['family']>=0:need(p['family']<len(families),'EXISTING_CURRENT_FAMILY');old.completed.family(m,query,families[p['family']],p)
            else:need(p['family']==-1 and p['rows']==p['weights']==p['signed_weights']==[],'REAL_COEFFICIENT_BOX')
            need(old.row.demand.certificate(m,query,p)==F(r['upper']),'FULL_COEFFICIENT_CERTIFICATE');proposals.append((leaf,coordinate,sign));continue
        if kind=='axis_end':need(end is None,'SINGLE_AXIS_END');end=r;continue
        need(kind=='axis_failure'and index==len(records)-1,'KNOWN_RETAINED_AXIS_RECORD');failures.append(r)
        for c in r['counts']:
            need(c['index']in owner_counts,'ORIGINAL_FAILED_OWNER');expected=owner_counts[c['index']];need(all(c[k]==expected[t]for k,t in (('upper_calls','upper'),('lower_calls','lower'),('native_calls','native'),('phases','phase'))),'ALL_FAILED_EXECUTED_CALLS')
    endpoint_proof=old.row.endpoint_audit(dict(models=models,axis=axis),all_queries,proof_records,signs=[(-1,1,-1,1)[i]for i in range(len(all_queries))],upper_check=old.provider.upper,family_check=old.completed.family)if all_queries else None
    complete=bool(end and not failures and queries is None and ordinal==4 and not failed)
    result=dict(complete=complete,begin_ns=begin,verified_groups=len(all_queries),recorded_groups=ordinal,pending_group=queries is not None,failed_groups=failed,failures=failures,counts=counts,owner_counts=owner_counts,coefficients=len(proposals),endpoint_proof=endpoint_proof,leaves=[])
    if not complete:return result
    need(proposals==[(leaf,c,s)for leaf,m in enumerate(models)if m['spec']['harmonic']for c in (2,3)for s in (-1,1)],'ALL_COEFFICIENTS_IN_FIXED_ORDER');need(end['groups']==4 and end['coefficients']==len(proposals) and end['source_gate_pass']is False and end['adoptable']is False and len(end['leaves'])==len(models),'FULL_AXIS_BUSINESS')
    for m,l in zip(models,end['leaves']):
        upper=[[endpoints[m['id'],2*e+s]for s in range(2)]for e in range(2)];M,acc,J=physical.constants(m,mean);need(l['id']==m['id']and l['axis']==axis and l['revision']==m['revision']and old.same(upper,l['upper']),'SAME_TRANSACTION_ENDPOINTS');need(F(l['curvature'])>=M and F(l['curvature'])-M<F(1e-8)and F(l['jerk'])>=J and F(l['jerk'])-J<F(1e-8),'ORIGINAL_PHYSICAL_CAPS');a,b=map(F,l['acceleration']);need(a<=acc[0]<=acc[1]<=b and acc[0]-a<F(1e-8)and b-acc[1]<F(1e-8),'ORIGINAL_PHYSICAL_ACCELERATION')
    result['leaves']=end['leaves'];return result


def check_snapshot(data,leaves,snapshot,expected_errors=None):
    """Check all original gates; optional expected must be independently certified by caller, never copied from snapshot."""
    need(len(snapshot['cells'])==200 and snapshot['H_s']==0 and snapshot['not_reachable_window']is True,'FULL200_NO_QUALIFICATION');models=[m for a in data['axes']for m in a['models']];by_id={l['id']:l for l in leaves};need(set(by_id)=={m['id']for m in models}and len(leaves)==len(models),'ALL_ORIGINAL_ENDPOINTS');endpoints={m['id']:[[-by_id[m['id']]['upper'][e][0],by_id[m['id']]['upper'][e][1]]for e in range(2)]for m in models};means=[a['curve']['mean_pva']for a in data['reference_axes']];expected=physical.errors(models,endpoints,means) if expected_errors is None else expected_errors;geometry=old.geometry;curves=[a['curve']for a in data['reference_axes']];rates=[max(abs(F(means[j][1])),abs(F(means[j][1])+F(means[j][2])))for j in (4,5)];need(all(F(got)>=value and F(got)-value<F(1e-8)for got,value in zip(snapshot['rate'],rates)),'SAME_NOMINAL_RATES');good=0
    for k,cell in enumerate(snapshot['cells']):
        need(cell['start']==k/200. and cell['end']==(k+1)/200.,'ORIGINAL_GRID');error=[]
        for axis in range(6):
            row=[]
            for d in range(3):
                lo,hi=map(F,cell['axis_error'][axis][d]);a,b=expected[k][axis][d];need(lo<=a<=b<=hi and a-lo<F(1e-7)and hi-b<F(1e-7),'CURRENT_PHYSICAL_FUNCTION_OUTER');row.append((lo,hi))
            error.append(row)
        budget=F(cell['ideal_gap_budget_m']);required=geometry.gap(curves,data['origin'],(F(cell['start']),F(cell['end'])),error);need(required<=budget and budget-required<F(1e-7),'ORIGINAL_FULL_FOOTPOINT_GEOMETRY');radii=[[max(map(abs,pair))+F(2e-10)for pair in a]for a in error]
        for d in (0,1):need(F(cell['balls'][d])**2>=sum((radii[j][d]**2 for j in range(3)),F(0)),'ORIGINAL_TRANSLATION_BALLS')
        need(F(cell['balls'][2])>=sum((radii[j][0]for j in range(3,6)),F(0)),'ORIGINAL_ANGLE_BALL');need(F(cell['balls'][3])>=sum((radii[j][1]for j in range(3,6)),F(0))+(F(snapshot['rate'][0])+F(snapshot['rate'][1]))*radii[3][0]+F(snapshot['rate'][1])*radii[4][0]+F(2e-10),'ORIGINAL_ANGULAR_RATE_BALL');task=F(data['origin'])+F(cell['end'])<=1030;accepted=task and budget<F(.005);need(cell['inside_original_task']is task and cell['ideal_cell_sufficient']is accepted,'ORIGINAL_TASK_AND_5MM_GATE');good+=accepted
    longest,runs=old.run(snapshot['cells']);need(snapshot['ideal_inside_cells']==good and F(snapshot['longest_ideal_run_s'])<=longest and longest-F(snapshot['longest_ideal_run_s'])<F(1e-12),'EXACT_CONTINUOUS_FULL_RUN');return longest,runs


def cost_gates(timing,runner,launcher,summary,clocks,axis_clocks,mapping,axis_reports,owner_begins):
    values=[timing[k]for k in ('dom_ns','core_ns','internal_ns')]+[runner['subprocess_through_fsync_ns'],launcher['launcher_total_ns'],summary['prepared_ns'],summary['joined_ns']];need(all(type(v)is int and v>=0 for v in values),'INTEGER_COMPLETE_CLOCKS');dom,core,internal,parent,whole,prepared,joined=values;need(dom+core==internal and prepared<=joined<=core<=internal<=parent<=whole,'COMPLETE_INCLUSIVE_SCOPES');need(runner['exit']==0 and runner['failure']is None and runner['subprocess_executed']is True and launcher['exit']==0,'ACTUAL_PROCESS_COMPLETION');need(len(clocks)==len(mapping['owners'])and len(axis_clocks)==6,'ALL_ORIGINAL_CLOCKS');durations=[]
    for axis,(clock,report)in enumerate(zip(axis_clocks,axis_reports)):
        need(clock['axis']==axis and clock['complete']is True and type(clock['begin_ns'])is int and type(clock['finish_ns'])is int and prepared<=clock['begin_ns']<=clock['finish_ns']<=joined and clock['begin_ns']==report['begin_ns'],'GLOBAL_COORDINATION_CLOCK')
    for index,(clock,assignment)in enumerate(zip(clocks,mapping['owners'])):
        begin,ready,end=[clock[k]for k in ('begin_ns','ready_ns','finish_ns')];axis=assignment['axis'];need(all(type(v)is int for v in (begin,ready,end))and 0<=begin<=ready<=prepared and end==axis_clocks[axis]['finish_ns']and end<=joined and begin==owner_begins[index],'COLD_OWNER_INCLUDES_ALL_WAIT_AND_AXIS_WORK');need(clock['id']==index and clock['axis']==axis and clock['owner']==assignment['owner']and clock['complete']is True and clock['includes_wait_copy_coordination_and_axis_output']is True,'ORIGINAL_PARTITION_CLOCK_IDENTITY');counts=axis_reports[axis]['owner_counts'][index];need(all(clock[k]==counts[t]for k,t in (('upper_calls','upper'),('lower_calls','lower'),('native_calls','native'),('phases','phase'))),'ALL_OWNER_EXECUTED_COUNTS');durations.append(end-begin)
    native=sum(r['counts']['native']for r in axis_reports);return dict(core=core<=25000000,parent=whole<=450000000,owner=max(durations)<=10290698,native=native<=60),[v/1e6 for v in durations]


def audit(input_path,map_path,actual):
    need(hashlib.sha256(input_path.read_bytes()).hexdigest()==old.INPUT_SHA and hashlib.sha256(map_path.read_bytes()).hexdigest()==old.OWNER_SHA,'FROZEN_ORIGINAL_INPUT_AND_MAPPING');data=json.loads(input_path.read_bytes());mapping=json.loads(map_path.read_bytes());axis_reports=[];axis_records=[];truncated=[];begins=[];preparations=[]
    for index,a in enumerate(mapping['owners']):
        path=actual/'owners'/f'owner{index}.cpj';records,error=old.load(path)if path.is_file()else([], 'missing');begin=next((r for r in records if r['record']=='owner_begin'),None);begins.append(begin['begin_ns']if begin else None)
        if begin:need(begin['index']==index and begin['axis']==a['axis']and begin['owner']==a['owner']and begin['count']==a['count']and begin['ids']==a['model_ids'],'ORIGINAL_PREPARE_IDENTITY')
        ready=next((r for r in records if r['record']=='owner_ready'),None)
        if ready:need(ready['index']==index and ready['axis']==a['axis']and ready['ids']==a['model_ids']and ready['source_gate_pass']is False and ready['adoptable']is False,'READY_IS_NOT_HEALTH_OR_QUALIFICATION')
        preparations.append(dict(owner=index,constructed=bool(begin and ready and len(records)==2 and records[-1]is ready),begin_ns=begin['begin_ns']if begin else None,failures=[r for r in records if r['record']=='owner_failure']))
        if error:truncated.append(dict(owner=index,reason=error))
    for axis in range(6):
        path=actual/'owners'/f'axis{axis}.cpj';records,error=old.load(path)if path.is_file()else([], 'missing');r=axis_audit(data,mapping,axis,records);axis_records.append(records)
        if error:r['complete']=False;truncated.append(dict(axis=axis,reason=error))
        axis_reports.append(r)
    records,error=old.load(actual/'raw.cpj');runner=json.loads((actual/'runner.json').read_bytes());launcher=json.loads((actual/'launcher.json').read_bytes());need(all(r[k]is False for r in (runner,launcher)for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'NO_PARENT_QUALIFICATION');summary=next((r for r in records if r['record']=='summary'),None);comparison=next((r for r in records if r['record']=='comparison'),None);complete=all(r['complete']for r in axis_reports)and all(r['constructed']for r in preparations)and summary is not None and comparison is not None and error is None and not truncated;result=dict(complete=bool(complete),preparations=preparations,axes=axis_reports,truncated=truncated,main_truncation=error,recorded_native_calls_lower_bound=sum(r['counts']['native']for r in axis_reports),new_full_run_s=None,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False,development_pass=False)
    timing=None
    for line in (actual/'native.stderr').read_text().splitlines():
        try:value=json.loads(line)
        except ValueError:continue
        if value.get('record')=='timing':timing=value
    if not complete:
        result.update(timing=timing,runner=runner,launcher=launcher,recorded_groups=sum(r['recorded_groups']for r in axis_reports),recorded_coefficients=sum(r['coefficients']for r in axis_reports),recorded_endpoint_certificates=sum(len(r['proofs'])for part in axis_records for r in part if r['record']=='group'),executed_native_calls=None,failed_prefix_only=True)
        if summary is not None and error is None and not truncated and all(part and part[-1]['record']in ('axis_end','axis_failure')for part in axis_records):
            need(summary['native_calls']==result['recorded_native_calls_lower_bound']and summary['groups']==result['recorded_groups']and summary['coefficients']==result['recorded_coefficients'],'ALL_TERMINAL_FAILURE_BUSINESS_ACCOUNTED');result['executed_native_calls']=summary['native_calls']
        return result
    need(records[-1]==summary and summary['all_axes_complete']is True and summary['groups']==24 and summary['business_directions']==24 and summary['coefficients']==summary['required_coefficients']==1088 and summary['endpoint_certificates']==1100,'COMPLETE_FIXED193_BUSINESS')
    for axis,part in enumerate(axis_records):need([r for r in records if r.get('axis')==axis and r['record']in {v['record']for v in part}]==part,'MAIN_CONTAINS_ALL_RETAINED_AXIS_PROOFS')
    for key,field in (('native_calls','native'),('phases','phase'),('upper_calls','upper'),('lower_calls','lower')):need(summary[key]==sum(r['counts'][field]for r in axis_reports),'ALL_EXECUTED_NATIVE_AND_PHASE')
    need(all(summary[k]is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass'))and all(summary[k]is None for k in ('observation_to_publication_ms','handover_ms','command_adoption_ms')),'NO_STATIC_QUALIFICATION_OR_ZERO_CLOCKS');leaves=[l for r in axis_reports for l in r['leaves']];new,runs=check_snapshot(data,leaves,comparison['new_snapshot']);counts=dict(continuous_derivative_intervals=0,continuous_snapshots=0);old.completed.physical.cohort.continuous.check_continuous(dict(axes=data['reference_axes'],continuous=comparison['baseline'],origin=data['origin']),counts);baseline,baseline_runs=old.run(comparison['baseline']['cells']);window=new>=F('.16')and new-baseline>=F('.05');need(timing is not None,'FULL_NATIVE_TIMING_REQUIRED');gates,durations=cost_gates(timing,runner,launcher,summary,[r for r in records if r['record']=='owner_clock'],[r for r in records if r['record']=='axis_clock'],mapping,axis_reports,begins);result.update(new_full_run_s=float(new),runs_exact=runs,baseline_full_run_s=float(baseline),baseline_runs_exact=baseline_runs,improvement_s=float(new-baseline),hypothetical_after50ms_s=float(max(F(0),new-F('.05'))),window_necessary_gate=window,cost_gates=gates,owner_complete_ms=durations,core_ms=timing['core_ns']/1e6,parent_ms=launcher['launcher_total_ns']/1e6,executed_native_calls=summary['native_calls'],coefficients=1088,endpoint_certificates=1100,development_pass=window and all(gates.values()),not_reachable_or_adopted=True);return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('input','mapping','actual','output'):p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();report=audit(a.input,a.mapping,a.actual)
    from run_publication import dump
    dump(a.output,report)
