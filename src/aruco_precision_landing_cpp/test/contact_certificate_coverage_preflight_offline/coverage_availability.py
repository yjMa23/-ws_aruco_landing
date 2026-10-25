"""Audit only actual causal availability; do not fabricate unrecorded refresh or oracle paths."""
from fractions import Fraction as F
from coverage_math import old,need


def lower_from_available(queries,points):
    values=[]
    for (_,leaf),point in points.items():
        q=queries[leaf];need(len(q['q'])==len(point),'CURRENT_POINT_DIMENSION');values.append(F(q['constant_interval'][0])+sum((min(F(a)*F(lo),F(a)*F(hi))for a,(lo,hi)in zip(q['q'],point)),F(0)))
    return max(values)if values else None


def audit(models,mean,origin,records):
    points={};available={};families=[f for r in records if r['record']=='group'for f in r['families_added']];need([f['id']for f in families]==list(range(len(families))),'ORIGINAL_FAMILY_ORDER');declarations={};upper_events={};ledger=[];groups=[];ordinal=0;current=None;unlogged=0;trial_total=0
    for index,r in enumerate(records):
        kind=r['record']
        if kind=='directions':
            need(current is None and r['ordinal']==r['group']==ordinal and ordinal<4,'CAUSAL_REQUEST_ORDER');adapted={**r,'ordinal':(0,1,6,7)[ordinal]};queries,_=old.direction(models,mean,origin,adapted,adapted['ordinal'],ordinal);current=queries;declarations[ordinal]=queries
            for f in families:
                if f['source_group']==-1:need(f['source_leaf']==-1 and f['rows']in ([len(models[0]['problem']['b'])-2],[len(models[0]['problem']['b'])-1]),'ANALYTIC_ROWS_NOT_FUTURE_FAMILY');available.setdefault(f['id'],dict(available_after_event=index,source='original_analytic_row'))
            ledger.append(dict(event=index,group=ordinal,available_L_exact=None if lower_from_available(queries,points)is None else str(lower_from_available(queries,points)),available_families=sorted(available),absolute_event_time_ns=None));continue
        if kind=='upper':
            need(current is not None and r['group']==ordinal,'UPPER_AFTER_CURRENT_REQUEST');leaf=r['leaf'];need((ordinal,leaf)not in upper_events,'ONE_ACTUAL_UPPER');upper_events[ordinal,leaf]=index
            for f in families:
                if (f['source_group'],f['source_leaf'])==(ordinal,leaf):
                    need(f['rows']==[i for i,w in enumerate(r['weights'])if w>0],'FAMILY_FROM_PAID_CURRENT_TRANSACTION');available[f['id']]=dict(available_after_event=index,source='after_paid_upper_callback_return')
            continue
        if kind=='lower':
            leaf=r['leaf'];need(current is not None and r['group']==ordinal and (ordinal,leaf)in upper_events,'STRICT_L_ONLY_AFTER_SAME_CURRENT_UPPER');need(r['admitted']is True,'ACTUAL_STRICT_POINT_ACCEPTED');point=old.row.demand.lower(models[leaf],current[leaf],r);need(all(F(a)<=x<=F(b)for (a,b),x in zip(r['point_interval'],point)),'ACTUAL_STRICT_POINT_OUTER');points[ordinal,leaf]=r['point_interval'];value=lower_from_available(current,points);ledger.append(dict(event=index,group=ordinal,available_L_exact=str(value),available_families=sorted(available),absolute_event_time_ns=None));continue
        if kind=='group':
            need(current is not None and r['id']==r['ordinal']==ordinal,'CAUSAL_GROUP_ORDER');source=(r['lower_group'],r['lower_leaf']);need(source in points,'NO_FUTURE_STRICT_L');bound=lower_from_available(current,points);need(bound is not None and F(r['lower'])<=bound,'CURRENT_PAID_POINT_L');need(all(f['id']in available for f in r['families_added']),'NO_FUTURE_FAMILY_ADMISSION');need(all(p['family']<0 or p['family']in available for p in r['proofs']),'RETURNED_PROOFS_USE_AVAILABLE_FAMILIES')
            unseen=max(0,r['counters']['proof_certifications']-len(r['proofs'])-len(r['visits']));unlogged+=unseen;trial_total+=r['counters']['trials'];groups.append(dict(group=ordinal,recorded_L=r['lower'],known_paid_L_outer_exact=str(bound),source=list(source),trial_count=r['counters']['trials'],unexposed_certificates_at_least=unseen,original_members=len(models)));ordinal+=1;current=None
    need(ordinal==4 and current is None,'ALL_FOUR_ORIGINAL_REQUESTS');return dict(groups=groups,point_and_family_availability=ledger,families=available,original_trial_count=trial_total,unexposed_certificates_at_least=unlogged,actual_first_cover_trace=None,new_requests_with_matching_backend_state=None,work_reduction_fraction=None,coverage_status='UNKNOWN',reason='rejected_candidate_vectors and per_leaf_refresh chronology are absent; original Backend witness/cache state cannot be assumed for a changed request schedule',future_final_L_used=False,archived_winner_is_not_producer_input=True,new_solver_calls=0)
