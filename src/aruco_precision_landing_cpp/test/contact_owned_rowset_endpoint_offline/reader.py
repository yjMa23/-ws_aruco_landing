"""Independent original-P checks for actual binary64 owned-rowset certificates."""
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import sys
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_current_contraction_support_audit_offline'))
    from audit_contraction import current_proposals,checked,budget,old,need,context,check_certificate
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_certificate_coverage_preflight_offline'))
    from coverage_math import physical
    import coverage_basis as basis
finally:
    sys.path[:]=_saved


def inputs(root):
    contraction=checked(root/'build/contact_current_contraction_support_audit_20261025/development_report.json','f425cca8689198ae125782f277f4ad696b5eae380ca1317dd2d48307e9ead566');need(contraction['all272_complete_pre_post_P_updates_bound']and contraction['all1088_source_and_current_certificates_checked'],'ORIGINAL_COMPLETE_CONTRACTION')
    index=checked(root/'docs/results/CONTACT_GLOBAL_POSITION_PUBLICATION_EVIDENCE_INDEX.json','b1f6ab1a0352615ff30f93e0ab97f78836b9709c3eb16faa32f377728b8afa6a');frozen=Path(index['execution_manifest']['path']);data=checked(frozen.parent/'input.json',old.INPUT_SHA);actual=frozen.parents[1]/'actual';batches,targets=current_proposals(root/'build/contact_joint_proposal_capture_20261024/proposals.jsonl');parts=[];model_inputs=[];queries={};groups=[];linear=[]
    for axis in range(6):
        path=actual/'owners'/f'axis{axis}.cpj';entry=next(v for v in index['actual_files']if v['path']==str(path));need(hashlib.sha256(path.read_bytes()).hexdigest()==entry['sha256'],'ORIGINAL_ALL_AXIS_RECORDS');records,error=old.load(path);need(error is None,'COMPLETE_ORIGINAL_AXIS');parts.append(records);models=sorted(data['axes'][axis]['models'],key=lambda m:m['id']);directions=[r for r in records if r['record']=='directions'];g=[r for r in records if r['record']=='group'];need(len(g)==len(directions)==4,'ALL_ORIGINAL_FOUR_ENDPOINTS');per_model={m['id']:[]for m in models}
        for ordinal,(direction,group)in enumerate(zip(directions,g)):
            adapted={**direction,'ordinal':(0,1,6,7)[ordinal]};qs,_=old.direction(models,data['reference_axes'][axis]['curve']['mean_pva'],data['origin'],adapted,adapted['ordinal'],ordinal);groups.append(dict(axis=axis,ordinal=ordinal,old_strict_lower=group['lower'],original_upper=group['upper'],strict_lower_is_archived_comparison_only=True))
            for m,q in zip(models,qs):queries[m['id'],ordinal]=q;per_model[m['id']].append({k:q[k]for k in ('q','revision','constant_interval')})
        for m in models:
            key=tuple(m['key']);t=targets[key];need(old.same(t['problem'],m['problem'])and old.same(t['spec'],m['spec'])and t['rhs_revision']==m['revision'],'CURRENT_COMPLETE_TARGET')
            if m['spec']['harmonic']:returned=batches[key]['results'];need(len(returned)==4,'ORIGINAL_FOUR_COEFFICIENT_ROWSETS')
            else:
                returned=t['results'];need(len(returned)==6,'ALL_LINEAR_CURRENT_SUPPORTS');linear.extend(dict(id=m['id'],slot=k,budget=budget(r))for k,r in enumerate(returned))
            model_inputs.append(dict(id=m['id'],axis=axis,revision=m['revision'],problem=m['problem'],generation=1,observed=m['observed'],now=m['observed'],valid_until=m['observed']+.05,rowsets=[r['rows']for r in returned],queries=per_model[m['id']]))
    need(len(model_inputs)==275 and len(queries)==1100 and len(linear)==18,'ALL_FIXED_ORIGINAL_BUSINESS')
    return dict(kind='owned_current_rowsets_math_only',models=sorted(model_inputs,key=lambda m:m['id'])),dict(data=data,groups=groups,queries=queries,contraction=contraction,linear=linear)


def check(model,query,rowsets,proof):
    ctx=context(model);n=ctx['n'];ids=proof['rows'];weights=proof['weights'];fid=proof['family'];need(type(fid)is int and -1<=fid<len(rowsets),'OWNED_SOURCE_ROWSET_INDEX')
    if fid==-1:need(ids==weights==proof['signed_weights']==[],'ACTUAL_UNITBOX_CERTIFICATE')
    else:
        source=rowsets[fid];values=proof['signed_weights'];need(len(source)==len(values)and bool(source),'ACTUAL_SIGNED_ROWSET_COEFFICIENTS');c={**ctx,'reverse':{}};expanded={}
        for i,w in zip(source,values):
            need(type(w)in(int,float),'ACTUAL_BINARY64_COEFFICIENT');F(w)
            target=[i]if w>=0 else basis.opposites(c,i);need(w>=0 or bool(target),'EXACT_ORIGINAL_NEGATIVE_EXPANSION')
            if w==0:continue
            for row in target:expanded[row]=expanded.get(row,0.)+abs(w)
        if any(w<0 for w in values):need(ids==sorted(expanded)and old.same(weights,[expanded[i]for i in ids]),'FULL_ORIGINAL_SIGNED_EXPANSION_BITS')
        else:need(ids==source and old.same(weights,values),'POSITIVE_COEFFICIENTS_PRESERVE_ORIGINAL_ORDER')
    certified=check_certificate(ctx,query['q'],ids,weights,F(proof['upper'])-F(query['constant_exact']));res=list(map(F,certified['residual_exact']));need(len(proof['residual'])==n and all(F(a)<=x<=F(b)for (a,b),x in zip(proof['residual'],res)),'ACTUAL_OUTWARD_RESIDUAL_INTERVALS')
    return dict(family=fid,rows=ids,weights=weights,residual_exact=certified['residual_exact'],upper_exact=str(F(query['constant_exact'])+F(certified['upper_exact'])),published_upper=proof['upper'],all_original_rows_and_unitbox_checked=True)


def verify(prepared,metadata,records):
    need(len(records)==276 and records[-1]['record']=='summary','COMPLETE_ALL275_ACTUAL_MODELS');summary=records[-1];need(summary['models']==275 and summary['native_calls']==0 and all(summary[k]is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'NO_NATIVE_OR_QUALIFICATION');data=metadata['data'];models={m['id']:m for a in data['axes']for m in a['models']};all_proofs=[];endpoints={};by_axis={a:dict(factorizations=0,trials=0,certifications=0,reverse_preparations=0,rejected=0)for a in range(6)};by_id={}
    for source,result in zip(prepared['models'],records[:-1]):
        m=models[source['id']];need(result['record']=='model'and result['id']==m['id']and result['axis']==m['axis']and result['revision']==m['revision']and len(result['proofs'])==4,'ACTUAL_SAME_ID_VERSION_ALL_FOUR')
        for key in by_axis[m['axis']]:need(type(result[key])is int and result[key]>=0,'ACTUAL_NONNEGATIVE_WORK');by_axis[m['axis']][key]+=result[key]
        expected=4*len({tuple(s)for s in source['rowsets']if s});need(result['trials']==expected and 4<=result['certifications']<=8,'ALL_OWNED_ROWSET_TRIALS_AND_CERTIFICATES');verified=[check(m,metadata['queries'][m['id'],ordinal],source['rowsets'],p)for ordinal,p in enumerate(result['proofs'])];all_proofs.append(dict(id=m['id'],axis=m['axis'],proofs=verified));u=[p['upper']for p in result['proofs']];endpoints[m['id']]=[[-u[0],u[1]],[-u[2],u[3]]];by_id[m['id']]=result
    groups=[]
    for g in metadata['groups']:
        values=[(m['id'],F(by_id[m['id']]['proofs'][g['ordinal']]['upper']))for m in data['axes'][g['axis']]['models']];U=max(v for _,v in values);L=F(g['old_strict_lower']);tolerance=F(1e-9)*max(1,abs(L));bad=[dict(id=i,upper_exact=str(v),excess_exact=str(v-L-tolerance))for i,v in values if v>L+tolerance];groups.append({**g,'candidate_max_upper_exact':str(U),'gap_exact':str(U-L),'necessary_tightness':U-L<=tolerance,'leaves_requiring_new_discovery':bad})
    means=[a['curve']['mean_pva']for a in data['reference_axes']];intervals=physical.errors(list(models.values()),endpoints,means);snapshot=physical.snapshot(data,intervals);window=F(snapshot['longest_exact'])>=F('.16')and F(snapshot['longest_exact'])-F(.11)>=F('.05');work=[]
    for original in metadata['contraction']['work']:
        axis=original['axis'];w=by_axis[axis];count=w['trials']+w['certifications']+original['minimum_certificate_attempts'];denominator=original['generous_combined_old_obligations'];work.append(dict(axis=axis,**w,retained_contract_minimum_certifications=original['minimum_certificate_attempts'],optimistic_joint_obligations=count,original_joint_obligations=denominator,optimistic_reduction_exact=str(1-F(count,denominator)),necessary85_gate=count<=F(15,100)*denominator,full_causal_contract_and_source_cost_unknown=True))
    tight=all(g['necessary_tightness']for g in groups);work_gate=all(w['necessary85_gate']for w in work);status='UNKNOWN_FULL_CAUSAL_COST'if window and tight and work_gate else'STOP_DIRECT_ROWSET_PUBLICATION'
    return dict(kind='actual_owned_current_rowsets_endpoint_mathematics',original_input_sha256=old.INPUT_SHA,all275_P_and1100_actual_nonnegative_certificates_valid=True,proofs=all_proofs,groups=groups,necessary_tight_groups=sum(g['necessary_tightness']for g in groups),snapshot=snapshot,original_baseline_full_run_s=.11,original_paid_global_physical_full_run_s=.16,hypothetical_after50ms_s=max(0.,snapshot['longest_ideal_run_s']-.05),window_necessary_gate=window,work=work,optimistic_joint85_necessary_gate=work_gate,all_old_cost_STOP_preserved=True,old_causal_coefficient_native_calls=125,old_causal_coefficient_pivots=1012,linear_current_supports=metadata['linear'],source_runtime_and_all_initialization_reacquisition_output_ms=None,publication_ms=None,handover_ms=None,adoption_ms=None,new_native_calls=0,source_invocations=0,status=status,allow_complete_candidate=False,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
