"""Independently certify every mapped subproblem and final bound on the full P."""
from fractions import Fraction as F
import math
from protocol import prior,need
from coverage_caps import contract


def check_result(model,q,result):
    ctx=prior.context(model);verified=0;failure=False
    for step in result['steps']:
        ids=step['rows'];raw=step['raw'];need(len(ids)==len(set(ids))and all(type(i)is int and 0<=i<len(model['problem']['b'])for i in ids),'SUBPROBLEM_ORIGINAL_ROW_IDENTITY')
        accepted=raw['valid']and raw['status']==0 and len(raw['dual'])==len(ids)and all(type(w)in(int,float)and math.isfinite(w)and w>=0 for w in raw['dual'])
        if not accepted:failure=True;continue
        need(type(raw['iterations'])is int and 0<=raw['iterations']<=100,'ORIGINAL_ITERATION_GATE');prior.check_certificate(ctx,q,ids,raw['dual'],raw['bound']);verified+=1
        if step['full_numeric']:
            x=raw['primal'];need(len(x)==ctx['n']and all(math.isfinite(v)and abs(v)<=1.+1e-9 for v in x),'ORIGINAL_NUMERIC_BOX')
            for i,b in enumerate(model['problem']['b']):
                value=-b
                for j in range(ctx['n']):value+=model['problem']['a'][i*ctx['n']+j]*x[j]
                need(math.isfinite(value)and value<=1e-9,'ORIGINAL_FULL_P_NUMERIC')
    if not result['valid']:return dict(valid=False,raw_failure_or_negative=failure,verified_subproblem_certificates=verified,no_source_or_command_qualification=True)
    need(bool(result['steps'])and not failure and result['steps'][-1]['full_numeric'],'RAW_FAILURE_CANNOT_BORROW_A_BOUND');certificate=prior.check_certificate(ctx,q,result['rows'],result['weights'],result['upper']);res=list(map(F,certificate['residual_exact']));need(len(result['residual'])==ctx['n']and all(F(a)<=x<=F(b)for (a,b),x in zip(result['residual'],res)),'FINAL_FULL_P_OUTWARD_RESIDUAL')
    return dict(valid=True,verified_subproblem_certificates=verified,certificate=certificate,upper=result['upper'],numeric_primal_is_not_strict_point=True,no_source_or_command_qualification=True)


def prefix_cost(records):
    owners={}
    for record in records:
        if record['record']!='model':continue
        o=owners.setdefault(record['owner'],dict(recorded_queries=0,recorded_native_calls=0,support_wall_lower_bound_ns=0))
        for stage in ('coefficient','position'):
            for result in record[stage]:
                value=result['whole_s'];need(type(value)in(int,float)and math.isfinite(value)and value>=0,'FINITE_NONNEGATIVE_WHOLE_QUERY_CLOCK');o['recorded_queries']+=1;o['recorded_native_calls']+=len(result['steps']);o['support_wall_lower_bound_ns']+=max(0,math.floor(value*1000000000)-1)
    return owners


def verify(prepared,metadata,records):
    models={m['id']:m for a in metadata['data']['axes']for m in a['models']};sources={m['id']:m for m in prepared['models']};results={};failures=[];summary=None;owner_ends={};calls=0;proofs=[];native=0;pre_count=post_count=valid_count=0;certificates=0;endpoints={};cap_checks=[];contraction={r['id']:r for r in metadata['contraction']['rows']};physical=prior.physical
    for record in records:
        kind=record['record']
        if kind=='summary':need(summary is None,'ONE_FINAL_SUMMARY');summary=record;continue
        if kind=='owner_end':need(record['owner']not in owner_ends,'UNIQUE_OWNER_END');owner_ends[record['owner']]=record;continue
        if kind in ('failure','owner_failure'):failures.append(record);continue
        need(kind=='model'and record['id']in sources and record['id']not in results,'UNIQUE_CURRENT_MODEL_RESULT');id_=record['id'];m=models[id_];s=sources[id_];need(record['axis']==m['axis']and id_ in prepared['owners'][record['owner']]['model_ids'],'ORIGINAL_OWNER_AND_AXIS');results[id_]=record;stages={};all_valid=True
        for stage in ('coefficient','position'):
            item=s[stage];actual=record[stage];need(len(actual)<=4 and(item is not None or not actual),'CURRENT_STAGE_PREFIX');current=[]
            for ordinal,result in enumerate(actual):
                need(result['ordinal']==ordinal,'FIXED_OBJECTIVE_ORDER');context={**m,'problem':item['problem'],'revision':item['revision']};p=check_result(context,item['queries'][ordinal],result);calls+=1;native+=len(result['steps']);certificates+=p['verified_subproblem_certificates'];all_valid&=p['valid'];valid_count+=p['valid'];current.append(p)
            stages[stage]=current
            if stage=='coefficient':pre_count+=len(current)
            else:post_count+=len(current)
        proofs.append(dict(id=id_,axis=m['axis'],stages=stages))
        complete=(s['coefficient']is None or len(stages['coefficient'])==4)and len(stages['position'])==4 and all_valid;need(record['complete']==complete,'NO_FALSE_COMPLETE_MODEL')
        if not complete:continue
        u=[]
        for ordinal,p in enumerate(stages['position']):u.append(physical.outward(F(p['upper'])+F(metadata['queries'][id_,ordinal]['constant_interval'][1])))
        endpoints[id_]=[[-u[0],u[1]],[-u[2],u[3]]]
        if s['coefficient']is not None:
            # Contract formula is the original outward implementation; parent min is mandatory.
            source=metadata['coefficient_sources'][id_];v=[p['upper']for p in stages['coefficient']];candidate=contract(source['spec'],[v[:2],v[2:]]);old=contraction[id_];products=[min(old['original_product_parents'][2*j],candidate['beta'][j])for j in range(2)];delta=F(candidate['amplitude'])-F(old['target_amplitude']);diff=[F(products[j])-F(old['current_products'][2*j])for j in range(2)];ok=delta<=F(1e-9)*max(1,F(old['target_amplitude']))and all(x<=F(1e-9)for x in diff);cap_checks.append(dict(id=id_,amplitude_delta_exact=str(delta),product_delta_exact=list(map(str,diff)),original_numerical_scale_not_weaker=ok))
    complete=bool(summary and summary['complete']and not failures and len(results)==275 and pre_count==1088 and post_count==1100 and valid_count==2188 and len(endpoints)==275)
    if summary:
        need(summary['queries']==calls and summary['native']==native,'ALL_EXECUTED_NATIVE_AND_QUERY_COUNTS');need(all(summary[k]is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'NO_PRIMITIVE_QUALIFICATION');need(summary['complete']==complete,'NO_FALSE_GLOBAL_COMPLETE')
    prefix=prefix_cost(records);over=any(o['support_wall_lower_bound_ns']>50000000 for o in prefix.values())
    report=dict(kind='finite_working_set_complete_P_necessary_development',recorded_query_results=calls,total_queries=None if summary is None else calls,pre_cap_queries=pre_count,position_queries=post_count,recorded_native_calls=native,total_native_calls=None if summary is None else native,owner_prefix_support_cost=prefix,observed_prefix_query_work_already_over50=over,valid_final_certificates=valid_count,independent_subproblem_certificates=certificates,complete=complete,proofs=proofs,failures=failures,cap_checks=cap_checks,summary=summary,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False,all_old_static_STOP_preserved=True,initialization_updates_reacquisition_full_source_ms=None,publication_ms=None,handover_ms=None,adoption_ms=None,source_invocations=0)
    if not complete:report.update(status='STOP_INCOMPLETE_AND_OBSERVED_PREFIX_OVER50'if over else'STOP_INCOMPLETE_OR_RAW_FAILURE',snapshot=None,window_gate=None,owner_kernel50_gate=False if over else None);return report
    groups=[]
    for g in metadata['groups']:
        values=[(m['id'],F(physical.outward(F(results[m['id']]['position'][g['ordinal']]['upper'])+F(metadata['queries'][m['id'],g['ordinal']]['constant_interval'][1]))))for m in metadata['data']['axes'][g['axis']]['models']];U=max(v for _,v in values);L=F(g['old_strict_lower']);groups.append(dict(axis=g['axis'],ordinal=g['ordinal'],gap_exact=str(U-L),necessary_tight=U-L<=F(1e-9)*max(1,abs(L)),archived_strict_lower_is_comparison_only=True))
    means=[a['curve']['mean_pva']for a in metadata['data']['reference_axes']];snapshot=physical.snapshot(metadata['data'],physical.errors(list(models.values()),endpoints,means));window=F(snapshot['longest_exact'])>=F('.16')and F(snapshot['longest_exact'])-F(.11)>=F('.05');owner_gate=all(o['complete_through_owner_end_flush_ns']<=50000000 for o in summary['owners']);mathematics=window and all(g['necessary_tight']for g in groups)and all(c['original_numerical_scale_not_weaker']for c in cap_checks);report.update(groups=groups,snapshot=snapshot,window_gate=window,owner_kernel50_gate=owner_gate,complete_causal_source50_gate=None,necessary_development_gate=mathematics and owner_gate,baseline_full_run_s=.11,paid_global_physical_full_run_s=.16,hypothetical_after50ms_s=max(0.,snapshot['longest_ideal_run_s']-.05),status='PASS_NECESSARY_ONLY_FULL_SOURCE_UNQUALIFIED'if mathematics and owner_gate else'STOP_MATH_OR_BUDGET')
    return report
