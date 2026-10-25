"""Finite same-P/common-reference audit; reference-only full performance promotion is stopped."""
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import sys
from causal_reference_math import prior,old,physical,functions,need,g,H,affine,baseline,endpoints,transported,nominal
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_causal_certificate_lifecycle_preflight_offline'))
    from audit_lifecycle import checked,bind_actual
finally:
    sys.path[:]=_saved


def parts(actual):
    values=[]
    for axis in range(6):
        records,error=old.load(actual/'owners'/f'axis{axis}.cpj');need(error is None,'COMPLETE_ORIGINAL_AXIS_RECORDS');values.append(records)
    return values


def reexpress(data,records,means):
    groups=[];old_means=[a['curve']['mean_pva']for a in data['reference_axes']];certificates=0
    for axis,stream in enumerate(records):
        models=sorted(data['axes'][axis]['models'],key=lambda m:m['id']);declarations=[r for r in stream if r['record']=='directions'];original_groups=[r for r in stream if r['record']=='group'];need(len(declarations)==len(original_groups)==4,'ALL_FOUR_ORIGINAL_GROUPS')
        for ordinal,(declaration,group)in enumerate(zip(declarations,original_groups)):
            t=(F(0),F(0),H,H)[ordinal];sign=(-1,1)[ordinal%2];delta=sign*(nominal(old_means[axis],t)-nominal(means[axis],t));queries=[]
            for q in declaration['queries']:queries.append({**q,'constant_interval':[physical.outward(F(q['constant_interval'][0])+delta,False),physical.outward(F(q['constant_interval'][1])+delta)]})
            adapted={**declaration,'ordinal':(0,1,6,7)[ordinal],'queries':queries};current,_=old.direction(models,means[axis],data['origin'],adapted,adapted['ordinal'],ordinal);upper=[]
            for p in group['proofs']:
                leaf=p['leaf'];changed={**p,'upper':physical.outward(F(p['upper'])+delta)};u=old.row.demand.certificate(models[leaf],current[leaf],changed);upper.append(str(u));certificates+=1
            old_gap=max(F(p['upper'])for p in group['proofs'])-F(group['lower']);exact_gap=max(F(p['upper'])+delta for p in group['proofs'])-(F(group['lower'])+delta);need(exact_gap==old_gap,'EXACT_COMMON_CONSTANT_GAP_INVARIANT');outward_gap=max(map(F,upper))-(F(group['lower'])+delta);need(outward_gap<=F(1e-9)*max(1,abs(F(group['lower'])+delta))and outward_gap<=F(1e-9),'ORIGINAL_AND_ABSOLUTE_NEW_REFERENCE_GAP');groups.append(dict(axis=axis,group=ordinal,shift_exact=str(delta),same_q_and_rows=True,unchanged_exact_global_gap=str(old_gap),outward_new_gap=str(outward_gap),uppers=upper))
    need(certificates==1100,'ALL_REEXPRESSED1100_ENDPOINT_CERTIFICATES');return groups


def audit(root,input_path,mapping_path,actual,probe_input,probe_output):
    data=checked(input_path,old.INPUT_SHA);checked(mapping_path,old.OWNER_SHA);index=checked(root/'docs/results/CONTACT_GLOBAL_POSITION_PUBLICATION_EVIDENCE_INDEX.json','b1f6ab1a0352615ff30f93e0ab97f78836b9709c3eb16faa32f377728b8afa6a');identities=bind_actual(index,actual);expected=checked(root/'build/contact_global_position_publication_20261025/development_independent_report.json','8ddbc0a8d78b92b4d2261f33572f2519d3aa6eaeaf5403ca042413d253339ed9');need(json.loads(json.dumps(prior.audit(input_path,mapping_path,actual),allow_nan=False))==expected,'ALL_ORIGINAL_P_CERTIFICATES_WINDOW_CLOCKS_AND_STOP_RECHECKED');records=parts(actual);original,absolute=endpoints(data,records);native_input=json.loads(probe_input.read_text());native_output=json.loads(probe_output.read_text());need(old.same(native_input,absolute),'SAME_CERTIFIED_NATIVE_ENDPOINT_INPUT');means=[affine(b)for b in absolute];need(old.same(means,native_output['mean_pva'])and native_output['scalar_reference_only']is True and all(native_output[k]is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'CPP_AND_PYTHON_PUBLISHED_COEFFICIENT_BITS');old_means=[a['curve']['mean_pva']for a in data['reference_axes']];models=[m for a in data['axes']for m in a['models']];translated=transported(original,models,old_means,means);proofs=reexpress(data,records,means);new_data={**data,'reference_axes':[{**a,'curve':{**a['curve'],'mean_pva':mean}}for a,mean in zip(data['reference_axes'],means)]};base=baseline(data['reference_axes'],means);candidate,frontiers,work=functions.intervals(models,translated,means);need(candidate==physical.errors(models,translated,means),'ALL200_PHYSICAL_FRONTIER_INTERVALS_EQUAL');base_snapshot=physical.snapshot(new_data,base);candidate_snapshot=physical.snapshot(new_data,candidate);old_base=baseline(data['reference_axes'],old_means)
    for k,cell in enumerate(old_base):
        for axis in range(6):
            for d in range(3):
                previous=g.current_math.error(data['reference_axes'][axis],data['origin'],d,(F(k/200.),F((k+1)/200.)));need(previous[0]<=cell[axis][d][0]<=cell[axis][d][1]<=previous[1],'DIRECT_COMMON_TIME_BASELINE_INSIDE_ORIGINAL_TAYLOR_BOUND')
    old_base_snapshot=physical.snapshot(data,old_base);old_physical=physical.snapshot(data,physical.errors(models,original,old_means));need(abs(F(old_physical['longest_exact'])-F('.16'))<F('1e-12'),'ORIGINAL_FULL160_WINDOW_NOT_REDEFINED');math_gate=F(candidate_snapshot['longest_exact'])>=F('.16')and F(candidate_snapshot['longest_exact'])-F(base_snapshot['longest_exact'])>=F('.05');work_invariant=[]
    for axis in (2,4,5):
        endpoint=sum(r['counters']['trials']for r in records[axis]if r['record']=='group');coefficient=sum(r['counters']['trials']for r in records[axis]if r['record']=='coefficient_proposal');work_invariant.append(dict(axis=axis,original_endpoint_trials=endpoint,original_coefficient_trials=coefficient,reference_only_endpoint_and_coefficient_trials=endpoint+coefficient,reference_only_reduction_fraction=0,required_reduction_fraction=.85,opportunity_pass=False))
    return dict(kind='finite_same_P_causal_endpoint_common_reference_math_only',original_input_sha256=old.INPUT_SHA,original_actual_identities=identities,all_original_1100_1088_and_24_gaps_rechecked=True,absolute_endpoint_input=absolute,mean_pva=means,curve_is_math_representation_not_registered_source=True,cpp_scalar_probe_output_sha256=hashlib.sha256(probe_output.read_bytes()).hexdigest(),reexpressed_endpoint_groups=proofs,all_models_retained=len(models),all200_physical_intervals_equal=True,frontiers=frontiers,work=work,physical_function_quarter_gate=all(work[a]['quarter_gate']for a in (2,4,5)),old_published_baseline_run_s=expected['baseline_full_run_s'],old_reference_direct_baseline=old_base_snapshot,old_reference_physical=old_physical,common_affine_baseline=base_snapshot,common_affine_physical=candidate_snapshot,common_reference_window_necessary_pass=math_gate,hypothetical_after50ms_s=float(max(F(0),F(candidate_snapshot['longest_exact'])-F('.05'))),work_invariant=work_invariant,reference_only_complete_candidate=False,reference_only_performance_status='STOP_Q_AND_FAMILY_WORK_UNCHANGED',all_cap_product_P_RHS_initialization_and_reacquisition_cost=None,complete_causal_source_cost=None,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,actual_command_driven_state_reachability=None,audit_native_solver_calls=0,cpp_probe_is_scalar_math_only=True,allow_new_complete_candidate=False,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    import argparse
    import os
    parser=argparse.ArgumentParser()
    for name in ('root','input','mapping','actual','probe-input','probe-output','output'):parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args();result=audit(args.root,args.input,args.mapping,args.actual,args.probe_input,args.probe_output)
    with args.output.open('x')as out:json.dump(result,out,indent=2,allow_nan=False);out.write('\n');out.flush();os.fsync(out.fileno())
