"""Finite read-only complete-current-P necessity, cap and physical-frontier audit."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
from coverage_math import prior,old,physical,need,dump
import coverage_basis as basis
import coverage_caps as caps
import coverage_polynomial as poly
import coverage_availability as availability
RAW_SHA='42fe84cfc118f70f621d2d4528d29fc00fe26627cd83378243f343cf9ff58df7'
REPORT_SHA='8ddbc0a8d78b92b4d2261f33572f2519d3aa6eaeaf5403ca042413d253339ed9'


def hashed(path,sha):
    value=path.read_bytes();need(hashlib.sha256(value).hexdigest()==sha,'FROZEN_IDENTITY '+str(path));return value


def single_family(model,proof,families):
    fid=proof['family']
    if fid>=0:need(fid<len(families),'RECORDED_LAST_POSITION_FAMILY');return families[fid]
    need(fid in (-1,-2),'REAL_LAST_POSITION_PROOF_KIND')
    if fid==-2:return next((f for f in families if f['rows']==proof['rows']and len(f['rows'])<=model['problem']['columns']),None)
    return None


def coefficients(data,parts):
    results=[];first=None;max_amp={};max_beta=None
    for axis in (2,4,5):
        models=sorted(data['axes'][axis]['models'],key=lambda m:m['id']);groups=[r for r in parts[axis]if r['record']=='group'];need([r['ordinal']for r in groups]==list(range(4)),'LAST_PUBLISHED_POSITION_REQUEST');families=[f for g in groups for f in g['families_added']];final={p['leaf']:p for p in groups[-1]['proofs']};recorded={(r['leaf'],r['coordinate'],r['sign']):r for r in parts[axis]if r['record']=='coefficient_proposal'}
        for leaf,m in enumerate(models):
            family=single_family(m,final[leaf],families);ctx=basis.prepare(m,family);proofs=[];old_upper=[];new_upper=[]
            for coordinate in (2,3):
                before=[];after=[]
                for sign in (-1,1):
                    q=[0.]*m['problem']['columns'];q[coordinate]=float(sign);query=dict(id=m['id'],revision=m['revision'],q=q,constant_exact='0');p=basis.certificate(ctx,query);U=basis.check(m,query,p);after.append(U);r=recorded[leaf,coordinate,sign];need(r['id']==m['id']and r['revision']==m['revision']and old.same(r['q'],q),'SAME_CURRENT_P_COEFFICIENT_REQUEST');before.append(r['upper']);proofs.append(dict(coordinate=coordinate,sign=sign,query=query,certificate=p))
                old_upper.append(before);new_upper.append(after)
            try:comparison=caps.comparison(m['spec'],old_upper,new_upper)
            except ValueError as error:comparison=dict(not_weaker=None,reason=str(error),all_causal_P_RHS_updates_qualified=False)
            row=dict(id=m['id'],axis=axis,revision=m['revision'],selected_family_id=None if family is None else family['id'],selected_rows=None if family is None else family['rows'],basis_reason=ctx['reason'],baseline_upper=old_upper,candidate_upper_exact=[[str(v)for v in pair]for pair in new_upper],proofs=proofs,comparison=comparison);results.append(row)
            if comparison['not_weaker']is not True:
                if first is None:first=m['id']
                if 'amplitude_increase_exact'in comparison:
                    increase=F(comparison['amplitude_increase_exact'])
                    if increase>0 and(axis not in max_amp or increase>max_amp[axis][1]):max_amp[axis]=(m['id'],increase)
                    for j,b in enumerate(comparison['beta_increase_exact']):
                        if F(b)>0 and(max_beta is None or F(b)>max_beta[2]):max_beta=(m['id'],j,F(b))
    need(len(results)==272 and sum(len(r['proofs'])for r in results)==1088,'ALL272_FIXED_SINGLE_FAMILIES_AND1088_VALID_CERTIFICATES');neutral=all(r['comparison']['not_weaker']is True for r in results)
    return dict(models=results,all272_not_weaker=neutral,first_failure_id=first,max_amplitude_increase_by_axis={str(a):dict(id=id_,increase_exact=str(v),unit='m'if a==2 else'rad')for a,(id_,v)in max_amp.items()},max_product_increase=None if max_beta is None else dict(id=max_beta[0],coordinate=max_beta[1],increase_exact=str(max_beta[2]),unit='dimensionless'),weakened_models=sum(r['comparison']['not_weaker']is False for r in results),unknown_models=sum(r['comparison']['not_weaker']is None for r in results),fixed_route_status='PASS_NECESSARY_ONLY'if neutral else'STOP',new_cap_or_RHS_executed=False,real_new_producer_encoding_cost=None)


def functional(data,parts):
    models=[m for a in data['axes']for m in a['models']];endpoints={}
    for axis,records in enumerate(parts):
        pool=sorted(data['axes'][axis]['models'],key=lambda m:m['id']);groups=[r for r in records if r['record']=='group']
        for leaf,m in enumerate(pool):endpoints[m['id']]=[[-next(p['upper']for p in groups[e*2]['proofs']if p['leaf']==leaf),next(p['upper']for p in groups[e*2+1]['proofs']if p['leaf']==leaf)]for e in range(2)]
    means=[a['curve']['mean_pva']for a in data['reference_axes']];reference=physical.errors(models,endpoints,means);candidate,frontiers,work=poly.intervals(models,endpoints,means);need(candidate==reference,'ALL200_EXACT_PHYSICAL_FUNCTION_UNIONS_EQUAL');snapshot=physical.snapshot(data,candidate);encoded=[[[[str(a),str(b)]for a,b in axis]for axis in cell]for cell in candidate]
    return dict(all_original_models_retained=275,all200_exact_intervals_equal=True,all200_exact_intervals=encoded,frontiers=frontiers,work=work,quarter_gate=all(work[a]['quarter_gate']for a in (2,4,5)),snapshot=snapshot,exact_interval_sha256=hashlib.sha256(json.dumps(encoded,separators=(',',':')).encode()).hexdigest(),new_producer_executed=False)


def audit(frozen,actual,reference_report):
    manifest=json.loads(frozen.read_bytes());input_path=Path(manifest['input']['path']);map_path=Path(manifest['mapping']['path']);data=json.loads(hashed(input_path,old.INPUT_SHA));mapping=json.loads(hashed(map_path,old.OWNER_SHA));expected=json.loads(hashed(reference_report,REPORT_SHA));hashed(actual/'raw.cpj',RAW_SHA);need(json.loads(json.dumps(prior.audit(input_path,map_path,actual),allow_nan=False))==expected,'ALL_ORIGINAL1100_1088_CERTIFICATES_24_GAPS_200CELLS_AND_CLOCKS_RECHECKED')
    parts=[]
    for axis in range(6):
        records,error=old.load(actual/'owners'/f'axis{axis}.cpj');need(error is None,'COMPLETE_RETAINED_AXIS_STREAM');parts.append(records)
    causal=[availability.audit(sorted(data['axes'][a]['models'],key=lambda m:m['id']),data['reference_axes'][a]['curve']['mean_pva'],data['origin'],parts[a])for a in range(6)];contraction=coefficients(data,parts);functions=functional(data,parts);need(F(functions['snapshot']['longest_exact'])>=F('.16')and F(functions['snapshot']['longest_exact'])-F(expected['baseline_full_run_s'])>=F('.05'),'SAME_COMPLETE_WINDOW_GATE')
    frame=sum((F(r['math_ms'])for r in parts[5]if r['record']=='group'),F(0));longest=max(F(v)for v in expected['owner_complete_ms']);need(frame>F('10.290698')and longest-frame>F('10.290698'),'BOTH_COMPLEMENTARY_WORK_REQUIREMENTS');source=data['axes'];need(sum(len(a['models'])for a in source)==275 and sum(len(m['problem']['b'])for a in source for m in a['models'])==105486,'ORIGINAL_COMPLETE_PHYSICAL_ROWS')
    return dict(kind='finite_readonly_certificate_coverage_and_cap_neutrality',original_input_sha256=old.INPUT_SHA,original_raw_sha256=RAW_SHA,original_report_sha256=REPORT_SHA,original_actual_still_STOP=True,all_original_certificates_and_full_window_rechecked=True,availability=causal,single_family=contraction,physical_functions=functions,workload_gate_85_percent=None,coverage_status='UNKNOWN',full_opportunity_pass=False,allow_new_complete_candidate=False,reason='fixed single family weakens original contraction'if not contraction['all272_not_weaker']else'actual first-cover causal schedule not established',same_trace_counterfactual=dict(axis5_recorded_frame_ms=float(frame),max_owner_ms=float(longest),all_frame_free_ms=float(longest-frame),not_new_runtime_future_lower_bound_or_WCET=True,group_ms_are_recorded_diagnostics_not_invented_integer_subclocks=True),causal_initialization_updates_reacquisition_cap_P_RHS_and_complete_source_cost=None,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,new_producer_executed=False,audit_native_solver_calls=0,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('frozen','actual','reference-report','output'):p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();report=audit(a.frozen,a.actual,a.reference_report)
    dump(a.output,report)
