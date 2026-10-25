"""Read-only fixed193 global necessity and physical-function publication opportunity; no LP."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import os
from pathlib import Path
import sys
from physical import old,need,errors,snapshot
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_bernstein_support_offline'))
    from independent_kernel import solve
finally:
    sys.path[:]=_saved
RAW_SHA='18a8967cb0b1d208d4b667f211b55a245f4c51db8305c67727a7a56b844b546f'
REPORT_SHA='568a9e7fcb29ccb05acd0a36cf7c4957e0d29efb8885439c6b9a1a432e9488f7'
OLD_RAW_SHA='9526e49d91e5b48951f85c5c5f9d5429838a62c38efbbfdab03aabab5a0c6c3c'


def hashed(path,sha):
    value=path.read_bytes();need(hashlib.sha256(value).hexdigest()==sha,'FROZEN_IDENTITY '+str(path));return value


def global_bracket(groups,owners):
    need(len(set(owners))==len(owners)and len(groups)==len(owners) and sorted(i for i,g in groups)==sorted(owners),'ALL_ORIGINAL_OWNER_BRACKETS');first=groups[0][1]
    for _,g in groups:need(all(g[k]==first[k]for k in ('axis','tau','derivative','sign')),'SAME_GLOBAL_DIRECTION');need(g['lower'] is not None,'STRICT_CURRENT_LOWER')
    U=max(old.row.demand.number(g['upper'])for _,g in groups);L=max(old.row.demand.number(g['lower'])for _,g in groups);need(L<=U,'VALID_GLOBAL_BRACKET');tolerance=F(1e-9)*max(F(1),abs(L))
    return dict(upper=str(U),lower=str(L),gap=str(U-L),tight=U-L<=tolerance,upper_owner=next(i for i,g in groups if F(g['upper'])==U),lower_owner=next(i for i,g in groups if F(g['lower'])==L),tolerance=str(tolerance))


def vertex(model,query,proof):
    need(query['revision']==model['revision'],'CURRENT_CERTIFICATE_VERSION');old.row.demand.certificate(model,query,proof)
    rows,rhs=old.row.demand.original(model);n=model['problem']['columns'];ids=[i for i,w in zip(proof['rows'],proof['weights'])if F(w)>0];need(len(set(ids))==len(ids),'RECORDED_NONZERO_BASIS_SHAPE')
    if len(ids)!=n:return dict(eligible=False,reason='not_n_actual_rows',strict_primal=None)
    B=[rows[i]for i in ids];b=[rhs[i]for i in ids];point=solve(B,b)
    if point is None:return dict(eligible=False,reason='exact_rank_deficient',strict_primal=None)
    mp=old.geometry.mp;mp.mp.dps=80;convert=lambda x:mp.mpf(x.numerator)/x.denominator
    check=mp.lu_solve(mp.matrix([[convert(x)for x in row]for row in B]),mp.matrix([convert(x)for x in b]));need(all(abs(x-convert(y))<=mp.mpf('1e-50')*max(1,abs(convert(y)))for x,y in zip(check,point)),'INDEPENDENT80_BASIS_SOLUTION')
    violations=[sum((a*x for a,x in zip(row,point)),F(0))-b for row,b in zip(rows,rhs)];maximum=max([F(0)]+violations);feasible=maximum==0;value=F(query['constant_exact'])+sum((F(a)*x for a,x in zip(query['q'],point)),F(0));U=F(proof['upper']);gap=U-value
    if feasible:need(gap>=0,'VALID_RECORDED_CERTIFICATE_AT_FEASIBLE_POINT')
    return dict(eligible=feasible and gap<=F(1e-9)*max(F(1),abs(value)),reason='strict_point_and_original_gap'if feasible else'actual_basis_point_violates_full_P',strict_primal=feasible,point_exact=list(map(str,point)),max_violation=str(maximum),violating_rows=[i for i,x in enumerate(violations)if x>0],lower=str(value)if feasible else None,gap=str(gap)if feasible else None,not_UAV_state=True,not_physical_trajectory_lower=True)


def bind_current(data,mapping,streams):
    endpoints={};queries={};groups={};model_pool={m['id']:m for axis in data['axes']for m in axis['models']}
    for owner,(assignment,records) in enumerate(zip(mapping['owners'],streams)):
        models=[model_pool[i]for i in assignment['model_ids']];mean=data['reference_axes'][assignment['axis']]['curve']['mean_pva'];declarations={r['ordinal']:r for r in records if r['record']=='directions'}
        for group in (r for r in records if r['record']=='group'and not r['analytic_zero']):
            ordinal=group['ordinal'];q,_=old.direction(models,mean,data['origin'],declarations[ordinal],ordinal,group['id']);groups[owner,ordinal]=group;queries[owner,ordinal]=q
            if ordinal<2:
                for proof in group['proofs']:
                    leaf=proof['leaf'];model=models[leaf];old.row.demand.certificate(model,q[leaf],proof);key=model['id'],group['sign'];need(key not in endpoints,'UNIQUE_CURRENT_ENDPOINT');endpoints[key]=proof['upper']
    need(len(endpoints)==550,'ALL275_CURRENT_SIGNED_ENDPOINTS');return endpoints,queries,groups


def bind_future(data,records):
    endpoints={};globals_=[]
    for part,_ in old.completed.physical.streams(records):
        declaration=next(r for r in part if r['record']=='directions'and r['tau']==.16);group=next(r for r in part if r['record']=='group'and r['tau']==.16);axis=declaration['axis'];sign=declaration['sign'];models=data['axes'][axis]['models'];mean=data['reference_axes'][axis]['curve']['mean_pva'];ordinal=6+(sign==1)
        # 使用同一方向核对器重建原q/常数；新业务ordinal只是验证入口，不改变旧证书。
        adapted={**declaration,'ordinal':ordinal,'group':group['id'],'analytic_zero':False,'derivative':0};q,_=old.direction(models,mean,data['origin'],adapted,ordinal,group['id'])
        globals_.append(dict(axis=axis,tau=.16,derivative=0,sign=sign,upper=str(F(group['upper'])),lower=str(F(group['lower'])),gap=str(F(group['upper'])-F(group['lower'])),tight=group['tight'],provenance='old_same_P_verified_full_axis_group'))
        for proof in group['proofs']:
            leaf=proof['leaf'];m=models[leaf];old.row.demand.certificate(m,q[leaf],proof);key=m['id'],sign;need(key not in endpoints,'UNIQUE_FUTURE_ENDPOINT');endpoints[key]=proof['upper']
    need(len(endpoints)==550,'ALL275_FUTURE_SIGNED_ENDPOINTS')
    need(len(globals_)==12 and all(g['tight'] and F(g['gap'])<=F(1e-9)*max(F(1),abs(F(g['lower'])))for g in globals_),'ORIGINAL_FUTURE_POSITION_TIGHTNESS');return endpoints,globals_


def costs(raw,streams):
    clocks=[r for r in raw if r['record']=='owner_clock'];result=[]
    for i,(clock,records)in enumerate(zip(clocks,streams)):
        need(clock['id']==i and clock['finish_ns']>=clock['begin_ns'],'OWNER_NS_LEDGER');duration=F(clock['finish_ns']-clock['begin_ns'])/1000000
        phase=1000*sum((F(r['phase']['total_s'])for r in records if r['record']=='lower'and r['phase_called']),F(0));lower=1000*sum((F(r['total_s'])for r in records if r['record']=='lower'),F(0));frame=sum((F(r['math_ms'])for r in records if r['record']=='group'),F(0));need(0<=phase<=lower<=frame<=duration,'NESTED_ACTUAL_INTERVALS')
        result.append(dict(owner=i,actual_ms=float(duration),native_phase_ms=float(phase),all_lower_ms=float(lower),frame_with_callbacks_ms=float(frame),outside_completed_frame_ms=float(duration-frame),same_trace_phase_free_ms=float(duration-phase),same_trace_all_lower_free_ms=float(duration-lower)))
    need(len(result)==12,'ALL_COST_OWNERS');return dict(owners=result,removed_LP_objectives=['current/future velocity signs','current/future acceleration signs'],physical_inside_leaf_derivative_ranges=275*32*3,outside_axis_taylor_derivative_ranges=6*168*3,required_geometry_cells=200,original_conditional_models=275,required_gates=dict(core_ms=25,parent_ms=450,max_owner_ms=10.290698,native_calls=60,complete_source_ms=50),causal_initialization_reference_cap_updates_and_reacquisition_cost=None,overlapping_owners_must_not_be_added=True,free_work_is_counterfactual_not_new_runtime_or_lower_bound=True,new_full_transaction_core_ms=None,new_full_native_calls=None,required_endpoint_certificates=1100,required_coefficients=1088,global_position_request_definitions=24,request_definitions_are_not_native_calls=True)


def audit(root,binding):
    base=root/'build/contact_demand_publication_transaction_20261025';cache=Path('/var/tmp/aruco_demand_publication_transaction_20261025/retained_evidence');previous=Path('/var/tmp/aruco_completed_family_20261025/retained_evidence')
    input_path=cache/'frozen_execution/input.json';mapping_path=cache/'frozen_execution/owner_map.json';data=json.loads(hashed(input_path,old.INPUT_SHA));mapping=json.loads(hashed(mapping_path,old.OWNER_SHA));expected=json.loads(hashed(base/'development_final_independent_report.json',REPORT_SHA));need(old.audit(input_path,mapping_path,cache/'actual')==expected,'SAME_ALL3566_PROOFS_AND_FAILURES');hashed(cache/'actual/raw.cpj',RAW_SHA)
    need(hashed(previous/'frozen_execution/input.json',old.INPUT_SHA)==input_path.read_bytes(),'EXACT_SAME_FULL_P_SPEC_REFERENCE');hashed(previous/'actual/raw.cpj',OLD_RAW_SHA);legacy=old.completed.audit(root,previous/'frozen_execution/input.json',previous/'actual');need(legacy['pass_math']and legacy['complete'],'OLD_COMPLETE_SUPPORTS_VALID_ONLY')
    raw,error=old.load(cache/'actual/raw.cpj');need(error is None,'COMPLETE_RETAINED_MAIN_PREFIX');streams=[]
    for i in range(12):
        records,error=old.load(cache/'actual/owners'/f'owner{i}.cpj');need(error is None,'UNTRUNCATED_ORIGINAL_OWNER_PREFIX');streams.append(records)
    current,queries,groups=bind_current(data,mapping,streams);old_records=old.completed.records(previous/'actual/raw.cpj');future,global_positions=bind_future(data,old_records);necessity=[]
    for owner,ordinal in ((2,2),(8,1)):
        local=groups[owner,ordinal];axis=local['axis'];members=[i for i,a in enumerate(mapping['owners'])if a['axis']==axis];peers=[(i,groups[i,ordinal])for i in members];global_bound=global_bracket(peers,members);other=max(F(g['lower'])for i,g in peers if i!=owner);dominated=F(local['upper'])<=other;detail=dict(owner=owner,ordinal=ordinal,axis=axis,derivative=local['derivative'],sign=local['sign'],local_gap=str(F(local['upper'])-F(local['lower'])),other_strict_lower=str(other),dominated_by_other_owner=dominated,global_bracket=global_bound,vertex=None)
        if not global_bound['tight']:
            proof=max(local['proofs'],key=lambda p:p['upper']);m_id=mapping['owners'][owner]['model_ids'][proof['leaf']];model=next(m for m in data['axes'][axis]['models']if m['id']==m_id);detail['vertex']=vertex(model,queries[owner,ordinal][proof['leaf']],proof)
        necessity.append(detail)
    for axis in range(6):
        members=[i for i,a in enumerate(mapping['owners'])if a['axis']==axis]
        for side in (0,1):global_positions.append(dict(axis=axis,tau=0.,derivative=0,sign=side*2-1,**global_bracket([(i,groups[i,side])for i in members],members)))
    need(len(global_positions)==24,'ALL_GLOBAL_POSITION_REQUESTS')
    models=[m for axis in data['axes']for m in axis['models']];endpoints={m['id']:[[-current[m['id'],-1],current[m['id'],1]],[-future[m['id'],-1],future[m['id'],1]]]for m in models};means=[a['curve']['mean_pva']for a in data['reference_axes']];physical=snapshot(data,errors(models,endpoints,means));baseline=next(r['baseline']for r in old_records if r['record']=='comparison');counts={'continuous_derivative_intervals':0,'continuous_snapshots':0};old.completed.physical.cohort.continuous.check_continuous(dict(axes=data['reference_axes'],continuous=baseline,origin=data['origin']),counts);before,before_runs=old.run(baseline['cells']);after=F(physical['longest_exact']);window=after>=F('.16')and after-before>=F('.05')
    position_path=all(g['tight']or any(d['derivative']==0 and d['axis']==g['axis'] and d['sign']==g['sign'] and d['vertex'] and d['vertex']['eligible'] for d in necessity) for g in global_positions)
    return dict(readonly_math_complete=True,input_sha256=old.INPUT_SHA,all_original_models=275,original_rows=105486,support_certificates_rechecked=1100,all3566_previous_certificates_rechecked=True,local_failures=necessity,all24_global_position_brackets=global_positions,physical_snapshot=physical,baseline_longest_s=float(before),baseline_runs_exact=before_runs,new_longest_s=float(after),improvement_s=float(after-before),window_necessary_gate=window,position_tightness_path=bool(position_path),hypothetical_after50ms_s=float(max(F(0),after-F('.05'))),not_adopted_or_reachable=True,workload=costs(raw,streams),uav_state_binding=binding,allow_separate_candidate_contract=window and bool(position_path),new_producer_executed=False,native_solver_calls=0,old_candidate_still_STOP=True,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


def dump(path,value):
    with path.open('x')as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--binding',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();report=audit(a.root.resolve(),json.loads(a.binding.read_bytes()));dump(a.output,report);print(json.dumps({k:report[k]for k in ('window_necessary_gate','new_longest_s','position_tightness_path','allow_separate_candidate_contract')}))
