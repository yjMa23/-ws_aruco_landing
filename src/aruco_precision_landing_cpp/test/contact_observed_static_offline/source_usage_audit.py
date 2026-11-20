"""Independent consumer bindings; Source proofs, private witnesses and physics remain mandatory."""
import copy
from fractions import Fraction as F
import math
import re

POLICY='certified_forecast_continuity_v1'
SCHEMA='certified_forecast_source_use_v1'
_TOKEN=object()


class Rejected(ValueError):pass


def need(ok,reason):
    if not ok:raise Rejected('SOURCE_USAGE_'+reason)


def number(v):return type(v) in (int,float) and math.isfinite(v)
def same(a,b):return number(a) and number(b) and float(a).hex()==float(b).hex()


def time_covered(origin,tau,actual,horizon):
    """Fraction-reproduce the original two outward clock operations, without extending H."""
    if not all(number(v) for v in (origin,tau,actual,horizon)):return False
    o,t,a,h=map(F,(origin,tau,actual,horizon))
    if not (o>0 and 0<h<=1 and 0<=t<=h and 0<=a-o<=h):return False
    def outward(value,positive):
        rounded=float(value)
        if not math.isfinite(rounded):raise OverflowError
        result=math.nextafter(rounded,math.inf if positive else -math.inf)
        if not math.isfinite(result):raise OverflowError
        return F(result)
    try:
        lower=outward(outward(o+t,False)-o,False)
        upper=outward(outward(o+t,True)-o,True)
        return outward(a-o,False)>=lower and outward(a-o,True)<=upper
    except (OverflowError,ValueError):return False


class SourceUsageReport(dict):
    """Only an actual audit result authorizes the subsequent consumer lookup."""
    def __init__(self,token,**values):
        need(token is _TOKEN,'UNVALIDATED_REPORT');super().__init__(values)


def used_source_for_cycle(report,cycle,phase=None):
    """Return one audited original event; ambiguous WINDOW/POSTCAPTURE cycles require phase."""
    need(isinstance(report,SourceUsageReport) and report.get('identity_pass') is True,'UNVALIDATED_REPORT')
    phases={phase} if isinstance(phase,str) else set(phase) if phase is not None else None
    rows=[e for e in report['uses'] if e['current_tick']==cycle and (phases is None or e['phase'] in phases)]
    need(len(rows)==1,'MISSING_OR_AMBIGUOUS_USE');return copy.deepcopy(rows[0])


def _vector(got,want,size,reason,budget=0.):
    want=list(want)
    need(isinstance(got,list) and len(got)==len(want)==size and all(number(x) and number(y) for x,y in zip(got,want)),reason)
    need(all(same(x,y) if budget==0 else abs(x-y)<=budget for x,y in zip(got,want)),reason)


def _unique(rows,key,reason):
    out={}
    for row in rows:
        value=key(row);need(value not in out,reason);out[value]=row
    return out


def _horizon(receipt):
    nodes=receipt['forecast'];need(len(nodes)==201 and all(same(v['tau'],k/200.) for k,v in enumerate(nodes)),'ORIGINAL_201_NODES')
    coverage=receipt['coverage_interval_s']
    need(len(coverage)==2 and same(coverage[0],0.) and number(coverage[1]),'ORIGINAL_COVERAGE')
    h=min(receipt['trusted_horizon_s'],nodes[-1]['tau'],coverage[1])
    need(number(h) and 0<h<=1,'ORIGINAL_HORIZON');return h


def _point(base,source_tick,origin,index,stamp,horizon):
    need(type(index) is int and 0<=index<=200,'ORIGINAL_DENSE_INDEX')
    tau=index/200.;actual=base+.05*(source_tick+index//10)+(index%10)/200.
    need((same(stamp,origin+tau) or same(stamp,actual)) and time_covered(origin,tau,stamp,horizon),'ORIGINAL_GRID_CLOCK_ENCLOSURE')


def _request_generation(use,plan,locked_time):
    """Bind the passed query separately from the original Window's state-after reset."""
    before,after=plan['generation_at_request'],plan['generation']
    need(type(before) is type(after) is int and before==use['task_generation'] and before>0,
         'REQUEST_TASK_GENERATION')
    empty=type(plan['attempts']) is int and plan['attempts']==0 and plan['offered_times']==[] and plan['new_command'] is None
    wait=empty and use['phase']=='WINDOW' and plan['state']==0 and plan['reason']=='no contact-feasible opportunity'
    exhausted=(empty and use['phase']=='COMMIT' and plan['state']==2 and locked_time is not None and
        use['time']==locked_time and plan['reason']=='fixed contact time exhausted without touchdown qualification')
    reset=empty and (wait or exhausted)
    need(after==before+(1 if reset else 0),'UNEXPLAINED_TASK_GENERATION_RESET')


def audit_source_usage(data,summary,events,frames,publications,states=None):
    """Bind actual used receipts; states is the parent's time->(time, independently replayed state13).

    Publications must already have passed the unchanged complete Source reader. This function
    neither issues a receipt nor validates an NLP/plant. POSTCAPTURE state checks remain explicit
    pending until the parent provides its independently replayed physical states.
    """
    try:return _audit(data,summary,events,frames,publications,states)
    except (KeyError,IndexError,TypeError,OverflowError) as error:
        raise Rejected('SOURCE_USAGE_MALFORMED_REQUIRED_EVIDENCE: '+str(error)) from error


def _audit(data,summary,events,frames,publications,states):
    need(summary.get('forecast_continuity_policy',data.get('forecast_continuity_policy'))==POLICY,'REQUIRED_POLICY')
    if 'forecast_continuity_policy' in data:need(data['forecast_continuity_policy']==POLICY,'REQUIRED_POLICY')
    base=data['time_origin'];epoch=data['epoch'];need(number(base) and base>0 and type(epoch) is int and epoch>0,'CASE_CLOCK_EPOCH')
    fs=_unique(list(frames.values()) if isinstance(frames,dict) else frames,lambda f:f['tick'],'DUPLICATE_FRAME')
    pubs=_unique(list(publications.values()) if isinstance(publications,dict) else publications,lambda p:p['sequence'],'DUPLICATE_RECEIPT')
    plans=_unique([e for e in events if e['kind']=='PLAN'],lambda e:e['cycle'],'DUPLICATE_PLAN')
    endpoint=_unique([e for e in events if e['kind']=='OBSERVED_ENDPOINT_RESULTS'],lambda e:e['time'],'DUPLICATE_ENDPOINTS')
    use_events=[e for e in events if e['kind']=='SOURCE_USE']
    _unique(use_events,lambda e:(e['phase'],e['current_tick']),'DUPLICATE_USE')
    releases=_unique([e for e in events if e['kind']=='LIVE_SOURCE_RELEASE'],lambda e:e['sequence'],'RENEWED_DELIVERY')
    positions={id(e):i for i,e in enumerate(events)}
    uses=[];by_cycle={};pin=None;ack=None;pending_states=0;last_time=-math.inf;last_task_generation=None

    def fresh(cycle):
        need(cycle in fs and cycle in pubs and fs[cycle]['ready'] is True and fs[cycle]['failed'] is False,'FRESH_VERIFIED_SOURCE')
        return pubs[cycle]

    def bound(plan,target):
        need(plan['selected_time']==target and plan['time'] in endpoint,'CONFIRMATION_TARGET')
        rows=[r for r in endpoint[plan['time']]['endpoints'] if r['time']==target]
        need(len(rows)==1 and rows[0]['status']==5 and all(v is True or (type(v) is int and v==1)
             for v in (rows[0]['eligible'],rows[0]['solver'])),'REAL_BOUND_CONFIRMATION')

    for index,event in enumerate(events):
        kind=event['kind']
        if kind=='PLAN' and event['cycle'] in by_cycle:last_task_generation=event['generation']
        if kind=='PLAN' and event['state'] in (2,3):pin=None
        if kind in ('EARLY_HANDOVER_CANCEL','RECOVERY_BEGIN','RECOVERY_ACK','SOFTWARE_TIMEOUT'):
            pin=None
        if kind=='POSTCAPTURE_POSITION_ACK':
            need(last_task_generation is not None and event['generation']==last_task_generation,'POSITION_ACK_TASK_GENERATION')
            ack=event;pin=None
        if kind=='ADOPT' and event.get('producer')=='TERMINAL':
            cycle=next((c for c,p in plans.items() if p['time']==event['time']),None)
            need(cycle is not None and cycle in by_cycle,'TERMINAL_WITHOUT_SOURCE_USE')
            use=by_cycle[cycle];plan=plans[cycle];need(positions[id(plan)]<index and plan['state']==1,'TERMINAL_BEFORE_COMMIT')
            bound(plan,plan['selected_time'])
            if pin is None:
                need(use['phase']=='WINDOW' and use['role']=='FRESH_WINDOW' and use['source_tick']==cycle,'PIN_BEFORE_ACTUAL_FIRST_ADOPT')
                requests=[r for r in events[:index] if r['kind']=='EARLY_HANDOVER_REQUEST' and r['pending_T']==plan['selected_time']]
                need(requests,'MISSING_FIRST_FRESH_CONFIRMATION');first=requests[-1]
                need(first['cycle']+1==cycle and first['cycle'] in by_cycle and
                     first['task_generation']==use['task_generation'],'TWO_DISTINCT_CONFIRMATIONS')
                first_use=by_cycle[first['cycle']];a,b=fresh(first['cycle']),fresh(cycle)
                need(first_use['role']=='FRESH_WINDOW' and first_use['source_tick']==first['cycle'] and
                     b['sequence']>a['sequence'] and b['origin_s']>a['origin_s'],'TWO_DISTINCT_CONFIRMATIONS')
                bound(plans[first['cycle']],plan['selected_time'])
                indices=[j for j in range(10,201,10) if same(a['origin_s']+j/200.,plan['selected_time'])]
                need(len(indices)==1,'ORIGINAL_LOCKED_TARGET')
                pin=dict(source_tick=use['source_tick'],task_generation=use['task_generation'],Tc=plan['selected_time'],
                         target_grid=first['cycle']+indices[0]//10)
            else:need(use['role']=='PINNED_COMMIT' and use['source_tick']==pin['source_tick'] and
                      plan['selected_time']==pin['Tc'],'PINNED_TERMINAL_IDENTITY')
        if kind!='SOURCE_USE':continue
        need(event['schema']==SCHEMA and event['forecast_profile']=='CERTIFIED_HORIZON','SCHEMA_PROFILE')
        phase=event['phase'];role=event['role'];need((phase,role) in [('WINDOW','FRESH_WINDOW'),('COMMIT','PINNED_COMMIT'),('POSTCAPTURE','LATEST_POSTCAPTURE')],'PHASE_ROLE')
        current,source=event['current_tick'],event['source_tick']
        need(type(current) is type(source) is int and 0<=source<=current<=600 and current in fs and source in fs and source in pubs,'ACTUAL_RECEIPT_INDEX')
        frame=fs[current];receipt=pubs[source];h=_horizon(receipt);now=event['time'];origin=receipt['origin_s']
        need(number(now) and now>=last_time,'CONSUMER_CLOCK_ROLLBACK');last_time=now
        need(receipt.get('verified') is True and receipt.get('validated') is True and receipt.get('deterministic_source_verified') is True,'UNVERIFIED_RECEIPT')
        need(type(event['epoch']) is int and event['epoch']==receipt['epoch']==epoch and event['packet_sequence']==source+1 and
             type(event['packet_sequence']) is int and receipt['sequence']==source,'EPOCH_SEQUENCE')
        need(same(origin,base+.05*source) and same(event['origin_time'],origin) and
             same(event['observation_time'],receipt['observation_time_s']) and same(receipt['observation_time_s'],origin),'IMMUTABLE_SOURCE_TIME')
        for key,target in [('artifact_hash','artifact_sha256'),('proof_prefix_hash','proof_prefix_sha256')]:
            need(event[key]==receipt[target] and re.fullmatch('[0-9a-f]{64}',event[key]) is not None,'IMMUTABLE_'+key.upper())
        need(isinstance(event['axis_generations'],list) and len(event['axis_generations'])==6 and
             all(type(v) is int and v>=0 for v in event['axis_generations']) and
             event['axis_generations']==receipt['axis_generation']==frame['axis_generation'],'AXIS_RESET_OR_RESTAMP')
        need(type(event['task_generation']) is int and event['task_generation']>0,'TASK_GENERATION')
        for tick in range(source,current+1):
            need(tick in fs and fs[tick]['failed'] is False,'FAILED_NEW_SOURCE_REUSED')
            if fs[tick]['ready']:
                need(tick in pubs and all(pubs[tick].get(k) is True for k in
                    ('verified','validated','deterministic_source_verified')) and pubs[tick]['sequence']==tick and
                    pubs[tick]['epoch']==epoch,'FAILED_OR_INCOMPLETE_NEW_PROOF')
        if not frame['ready']:need(frame['observation']['available'] is False,'ONLY_GENUINE_H0_CAN_RETAIN')
        need(fs[source]['ready'] is True,'UNPUBLISHED_USED_SOURCE')
        delivery=releases.get(source)
        if fs[source].get('zero_compute_delay_assumption') is True:
            need(delivery is None,'DIAGNOSTIC_DELIVERY_RESTAMP');publish=receive=origin
        else:
            need(delivery is not None and positions[id(delivery)]<index,'MISSING_FIRST_DELIVERY')
            publish=delivery['runtime_delivery']['publish_time_s'];receive=delivery['runtime_delivery']['receive_time_s']
            need(same(delivery['time'],receive),'FIRST_DELIVERY_EVENT')
        need(number(publish) and number(receive) and origin<=publish<=receive<=now and
             same(event['publish_time'],publish) and same(event['receive_time'],receive),'IMMUTABLE_FIRST_DELIVERY')
        need(F(now)-F(origin)<=F(h) and F(now)-F(receipt['observation_time_s'])<=F(origin+h-receipt['observation_time_s']),'ORIGINAL_AGE_HORIZON')
        grid=dict(base_time_s=base,source_tick=source,current_tick=current)
        need(event['source_grid']==grid and all(type(event['source_grid'][k]) is int for k in ('source_tick','current_tick')),'ORIGINAL_GRID_IDENTITY')
        dense=event['initial_dense_index'];need(type(dense) is int and type(event['initial_coarse_index']) is int and event['initial_coarse_index']==dense//10,'ORIGINAL_SUFFIX_INDEX')
        if phase!='POSTCAPTURE':
            need(same(now,frame['origin']) and same(now,base+.05*current) and dense==10*(current-source) and dense<200,'CURRENT_GRID_SUFFIX')
            _vector(event['actual_state'],frame['plant_state'],10,'CURRENT_ACTUAL_STATE')
            _vector(event['actual_previous'],frame['actual_previous'],4,'CURRENT_ACTUAL_PREVIOUS')
            _vector(event['measured_omega'],frame['body_velocity_omega'],3,'CURRENT_ACTUAL_OMEGA')
            need(current in plans and positions[id(plans[current])]>index,'SOURCE_USE_WITHOUT_CURRENT_REQUEST')
            plan=plans[current]
            need(last_task_generation is None or event['task_generation']==last_task_generation,'TASK_GENERATION_CONTINUITY')
            _request_generation(event,plan,pin['Tc'] if pin is not None else None)
            required_end=max([now]+plan['offered_times'])
        else:
            need(ack is not None and positions[id(ack)]<index and event['task_generation']==ack['generation'],'POSTCAPTURE_BEFORE_POSITION_ACK')
            first=not any(u['phase']=='POSTCAPTURE' for u in uses)
            need(dense==10*(current-source)+(4 if first else 0),'POSTCAPTURE_ORIGINAL_INDEX')
            _point(base,source,origin,dense,now,h)
            feedback=[e for e in events[index+1:] if e['kind']=='POSTCAPTURE_FEEDBACK_CONTROL' and e['time']==now]
            need(len(feedback)==1,'POSTCAPTURE_ACTUAL_COMMAND_INTERVAL')
            required_end=max(now+feedback[0]['hold_s'],ack['capture_Tc']+.9)
            if states is None:pending_states+=1
            else:
                value=states.get(round(now,9));need(value is not None,'POSTCAPTURE_ACTUAL_PHYSICS_TIME')
                stamp,state=value;need(abs(stamp-now)<=1e-10 and len(state)==13,'POSTCAPTURE_ACTUAL_PHYSICS_TIME')
                state=[float(v) for v in state]  # Parent replay returns numpy.float64; logged JSON remains strictly typed.
                _vector(event['actual_state'],state[:10],10,'POSTCAPTURE_ACTUAL_STATE',2e-9)
                _vector(event['measured_omega'],state[10:13],3,'POSTCAPTURE_ACTUAL_OMEGA',2e-9)
        _point(base,source,origin,dense,now,h)
        before=[e for e in events[:index] if e['kind']=='ADOPT']
        previous=before[-1]['u'] if before else data['initial_control']
        at=before[-1]['time'] if before else data['initial_cache_time']
        _vector(event['actual_previous'],previous,4,'LAST_ACTUAL_ADOPT_CONTROL')
        need(same(event['actual_cache_time'],at),'LAST_ACTUAL_ADOPT_TIME')
        interval=event['required_interval'];need(same(interval['begin'],now) and same(interval['end'],required_end) and
            number(required_end) and F(now)>=F(origin) and F(required_end)>=F(now) and F(required_end)-F(origin)<=F(h),'FULL_REQUIRED_OLD_HORIZON')
        if phase=='WINDOW':need(pin is None and source==current and fresh(current) is receipt,'FRESH_WINDOW_REQUIRED')
        elif phase=='COMMIT':
            need(pin is not None and source==pin['source_tick'] and event['task_generation']==pin['task_generation'] and
                 (required_end==pin['Tc'] if now<pin['Tc'] else required_end==now and
                  not plan['offered_times'] and plan['attempts']==0),'PIN_NOT_CREATED_BY_FIRST_TERMINAL_ADOPT')
            target=10*(pin['target_grid']-source)
            need(time_covered(origin,target/200.,pin['Tc'],h),'LOCKED_TARGET_CLOCK_HORIZON')
        else:
            available=[k for k,p in pubs.items() if k<=current and p['origin_s']<=now]
            need(available and source==max(available),'POSTCAPTURE_NOT_LATEST_VERIFIED')
        audited=copy.deepcopy(event)
        if phase=='COMMIT':audited['locked_Tc']=pin['Tc']
        uses.append(audited);by_cycle[current]=event
    need(all(any(u['current_tick']==c and u['phase'] in ('WINDOW','COMMIT') for u in uses) for c in plans),'MISSING_ACTUAL_CONSUMER_USE')
    tail=audit_final_cache_holds(data,summary,events,fs,pubs,states)
    pending_states+=tail['state_bindings_pending']
    tail_fields={'cache_holds':tail['holds']} if data.get('postcapture_cache_tail_policy') else {}
    if 'rejection' in tail:tail_fields['cache_hold_rejection']=tail['rejection']
    return SourceUsageReport(_TOKEN,**tail_fields,status='PASS' if not pending_states else 'PASS_PRE_PHYSICS_SOURCE_USAGE_BINDING',
        identity_pass=True,uses=uses,postcapture_state_bindings_pending=pending_states,
        scope='ACTUAL_USED_IMMUTABLE_SOURCE_CONSUMER_BINDING_ONLY',full_functional_pass=False,
        original_Source_NMPC_physics_contact_dwell_strict_gates_required=True)


CACHE_TAIL_POLICY='bounded_final_preload_cache_hold_v1'


def cache_hold_for_cycle(report,cycle):
    """仅已完成Source身份核对的报告可供实际控制链取用。"""
    need(isinstance(report,SourceUsageReport) and report.get('identity_pass') is True,'UNVALIDATED_REPORT')
    rows=[e for e in report.get('cache_holds',[]) if e['cycle']==cycle]
    need(len(rows)==1,'MISSING_OR_AMBIGUOUS_CACHE_HOLD');return copy.deepcopy(rows[0])


def _audit_final_cache_rejection(summary,events,rejection):
    """Bind the rejection to the terminal diagnostic hold and contact summary."""
    now,audit=rejection['time'],rejection['audit']
    reason=audit['reason'];capture=summary['capture_Tc']
    need(audit['schema']=='observed_final_preload_cache_hold_v1' and audit['valid'] is False and
         audit['new_adoption'] is False and audit['source_future_claim'] is False and
         isinstance(reason,str) and bool(reason) and reason==summary['stop'],'FINAL_CACHE_REJECTION_SCHEMA_OR_STOP')
    need(same(now,audit['time']) and same(now,summary['end_time']) and same(capture,audit['capture']) and
         same(audit['end'],capture+1.) and capture<now<audit['end'] and same(audit['hold'],.05),'FINAL_CACHE_REJECTION_TIME')
    actuation=[e for e in events if e['kind'] in ('ADOPT','ACTUAL_HOLD_BEGIN','ACTUAL_HOLD_END',rejection['kind'])]
    need(len(actuation)>=4 and actuation[-1] is rejection,'FINAL_CACHE_REJECTION_LATER_ACTUATION')
    adopts=[e for e in actuation[:-3] if e['kind']=='ADOPT']
    need(adopts,'FINAL_CACHE_REJECTION_PRECEDING_ADOPTION')
    adopted=adopts[-1];begin,end=actuation[-3:-1]
    need(adopted['producer']=='POSTCAPTURE_NORMAL_FEEDBACK' and
         begin['kind']=='ACTUAL_HOLD_BEGIN' and end['kind']=='ACTUAL_HOLD_END' and begin['stage']==end['stage'] and
         begin['adoption']==end['adoption']==adopted['sequence'] and
         same(adopted['time'],begin['cache_time']) and same(audit['cache_time'],adopted['time']) and
         adopted['time']<=begin['time']<now and same(begin['end'],now) and same(end['time'],now),
         'FINAL_CACHE_REJECTION_PRECEDING_HOLD')
    _vector(begin['u'],adopted['u'],4,'FINAL_CACHE_REJECTION_PRECEDING_CONTROL')
    return dict(time=now,reason=reason,hold_stage=end['stage'],adoption_sequence=adopted['sequence'])


def audit_final_cache_holds(data,summary,events,frames,publications,states=None):
    """独立重算唯一末段缓存身份；states必须来自原13D重放，不颁发接触/连续证书。"""
    begins=[e for e in events if e['kind']=='FINAL_PRELOAD_CACHE_HOLD']
    finishes=[e for e in events if e['kind']=='FINAL_PRELOAD_CACHE_HOLD_FINISH']
    rejections=[e for e in events if e['kind']=='FINAL_PRELOAD_CACHE_HOLD_REJECTED']
    policy=data.get('postcapture_cache_tail_policy')
    need(policy in (None,CACHE_TAIL_POLICY),'UNKNOWN_CACHE_HOLD_POLICY')
    need(not (begins or finishes or rejections) or policy==CACHE_TAIL_POLICY,'UNDECLARED_CACHE_HOLD_POLICY')
    need(not rejections or len(rejections)==1 and not begins and not finishes,'CONFLICTING_FINAL_CACHE_HOLD')
    need(len(begins)==len(finishes)<=1,'UNIQUE_FINAL_CACHE_HOLD')
    if not begins:
        result=dict(count=0,holds=[],state_bindings_pending=0,full_functional_pass=False)
        if rejections:result['rejection']=_audit_final_cache_rejection(summary,events,rejections[0])
        return result
    import observed_normal_slew_reference as normal
    begin,finish=begins[0],finishes[0];bi=events.index(begin);fi=events.index(finish)
    need(bi<fi,'CACHE_HOLD_EVENT_ORDER')
    need(not any(e['kind'] in ('OBSERVED_NORMAL_SLEW_MPC','POSTCAPTURE_FEEDBACK_CONTROL','SOURCE_USE')
                 for e in events[bi+1:]),'CACHE_HOLD_NEW_REQUEST_OR_SOURCE_CONSUMER')
    need(begin['schema']=='observed_final_preload_cache_hold_event_v1' and begin['policy']==policy and
         begin['valid'] is True and begin['new_adoption'] is False and begin['source_future_claim'] is False,'CACHE_HOLD_SCHEMA')
    now,end,capture=begin['time'],begin['end'],summary['capture_Tc']
    need(all(number(v) for v in (now,end,capture)) and same(end,capture+1.) and same(end,summary['end_time']) and
         abs(now-(capture+.95))<=1e-10 and same(begin['hold_s'],.05) and same(begin['capture_Tc'],capture),'CACHE_HOLD_FIXED_END')
    previous_adopts=[e for e in events[:bi] if e['kind']=='ADOPT']
    need(previous_adopts and not any(e['kind']=='ADOPT' for e in events[bi:]),'CACHE_HOLD_NEW_ADOPTION')
    adopted=previous_adopts[-1]
    need(adopted['producer']==begin['producer']=='POSTCAPTURE_NORMAL_FEEDBACK' and
         same(adopted['time'],begin['cache_time']) and adopted['sequence']==begin['adoption_sequence'],'CACHE_HOLD_LAST_ADOPTION')
    _vector(begin['cache'],adopted['u'],4,'CACHE_HOLD_ADOPTED_CONTROL')
    _vector(begin['old'],begin['cache'],4,'CACHE_HOLD_PREVIOUS_AFTER_HOLD_END')
    priors=[e for e in events[:bi] if e['kind']=='OBSERVED_NORMAL_SLEW_MPC']
    need(priors and same(priors[-1]['time'],adopted['time']),'CACHE_HOLD_PRIOR_NORMAL')
    prior=priors[-1];audit=begin['audit']
    need(prior['physical']==data['physical'] and prior['source_identity']==begin['source_identity'],'CACHE_HOLD_PRIOR_IDENTITY')
    for key,target in [('time','time'),('end','end'),('hold_s','hold'),('capture_Tc','capture'),('cache_time','cache_time'),
                       ('cache','cache'),('state','state'),('omega','omega'),('source_origin','source_origin'),('source_identity','source_identity')]:
        need(begin[key]==audit[target],'CACHE_HOLD_AUDIT_BINDING_'+key.upper())
    need(normal.audit_final_cache_hold(audit,prior)['pass_'] is True,'CACHE_HOLD_INDEPENDENT_PERMISSION')
    feedback=[e for e in events[:bi] if e['kind']=='POSTCAPTURE_FEEDBACK_CONTROL' and same(e['time'],adopted['time'])]
    need(len(feedback)==1 and same(feedback[0]['hold_s'],.05),'CACHE_HOLD_PRIOR_FEEDBACK')
    _vector(feedback[0]['governed'],begin['cache'],4,'CACHE_HOLD_FEEDBACK_CONTROL')
    acks=[e for e in events[:bi] if e['kind']=='POSTCAPTURE_POSITION_ACK']
    need(len(acks)==1 and acks[0]['owner']==begin['owner']==1 and acks[0]['generation']==begin['task_generation'] and
         same(acks[0]['capture_Tc'],capture) and same(acks[0]['fixed_end'],end),'CACHE_HOLD_CONFIRMED_OWNER')
    need(not any(e['kind'] in ('RECOVERY_REQUEST','RECOVERY_BEGIN','RECOVERY_ACK','EARLY_HANDOVER_CANCEL','SOFTWARE_TIMEOUT')
                 for e in events[events.index(acks[0])+1:]),'CACHE_HOLD_RECOVERY_OR_RESET')
    fs=_unique(list(frames.values()) if isinstance(frames,dict) else frames,lambda f:f['tick'],'DUPLICATE_FRAME')
    pubs=_unique(list(publications.values()) if isinstance(publications,dict) else publications,lambda p:p['sequence'],'DUPLICATE_RECEIPT')
    need(type(begin['source_sequence']) is int,'CACHE_HOLD_SOURCE_INDEX')
    current=begin['cycle'];source=begin['source_sequence']-1;base=data['time_origin'];epoch=data['epoch']
    need(type(current) is type(source) is int and source in pubs and 0<=source<=current<=600,'CACHE_HOLD_SOURCE_INDEX')
    receipt=pubs[source];origin=receipt['origin_s'];h=_horizon(receipt)
    need(all(receipt.get(k) is True for k in ('verified','validated','deterministic_source_verified')) and
         receipt['epoch']==epoch and receipt['sequence']==source and same(origin,base+.05*source) and
         same(origin,begin['source_origin']),'CACHE_HOLD_VERIFIED_SOURCE')
    need(source==max(k for k,p in pubs.items() if k<=current and p['origin_s']<=now),'CACHE_HOLD_LATEST_SOURCE')
    generation=receipt['axis_generation']
    for tick in range(source,current+1):
        need(tick in fs and fs[tick]['failed'] is False and fs[tick]['axis_generation']==generation,'CACHE_HOLD_FAILED_OR_RESET_SOURCE')
        if fs[tick]['ready']:
            need(tick in pubs and all(pubs[tick].get(k) is True for k in ('verified','validated','deterministic_source_verified'))
                 and pubs[tick]['epoch']==epoch,'CACHE_HOLD_INCOMPLETE_NEW_SOURCE')
        else:need(fs[tick]['observation']['available'] is False,'CACHE_HOLD_ONLY_GENUINE_H0')
    need(fs[source]['ready'] is True and same(fs[current]['origin'],base+.05*current),'CACHE_HOLD_CURRENT_FRAME')
    need(not any(e['kind']=='STRICT_START' for e in events) and begin['strict_cache_hold_gate'] is None,
         'CACHE_HOLD_REQUIRES_DIAGNOSTIC')
    need(all(fs[k].get('zero_compute_delay_assumption') is True for k in range(source,current+1)),
         'CACHE_HOLD_DIAGNOSTIC_MODE_BINDING')

    point=begin['source_point'];need(point==10*(current-source),'CACHE_HOLD_DENSE_INDEX')
    _point(base,source,origin,point,now,h)
    need(0<=F(capture+.9)-F(origin)<=F(h) and F(end)-F(origin)>F(h),'CACHE_HOLD_UNEXTENDED_SOURCE_DOMAIN')
    identity=begin['source_identity'];packet=identity['packet'];motion=receipt['deck_motion']
    deliveries=[e for e in events[:bi] if e['kind']=='LIVE_SOURCE_RELEASE' and e['sequence']==source]
    need(not deliveries,'CACHE_HOLD_DIAGNOSTIC_RESTAMP')
    publish=receive=origin
    expected=dict(clock=1,frame=1,epoch=epoch,sequence=source+1,observation=receipt['observation_time_s'],origin=origin,
        publish=publish,receive=receive,observation_age=origin+h-receipt['observation_time_s'],transport_age=h,
        artifact_id=f'OFFLINE_OBSERVED_BOUNDED_CURRENT_P:{epoch}:{source}',artifact_sha256=receipt['artifact_sha256'],
        domain=1,qualification='',derived_proof='',valid=True,tail=False,
        motion=[motion[k] for k in ['speed_mps','acceleration_mps2','angular_speed_radps','angular_acceleration_radps2']],
        points=[[v['tau'],v['p'],v['v'],v['a'],v['q_wxyz'],v['omega_ned'],v['alpha_ned'],v['balls'],15] for v in receipt['forecast']],
        channels=[[4,h]]*4,frozen=[[0.,0.,0.],0.,0.,0,0,False])
    reference={k:receipt[k] for k in ('epoch','sequence','origin_s','observation_time_s','world_mean_pva','proof_prefix_sha256','artifact_sha256')}
    need(packet==expected and identity['continuous_reference']==reference and identity['world_mean_pva']==receipt['world_mean_pva'] and
         identity['proof_prefix_sha256']==receipt['proof_prefix_sha256'],'CACHE_HOLD_IMMUTABLE_COMPLETE_SOURCE')
    between=events[bi+1:fi];starts=[e for e in between if e['kind']=='ACTUAL_HOLD_BEGIN'];ends=[e for e in between if e['kind']=='ACTUAL_HOLD_END']
    need(len(starts)==len(ends)==1,'CACHE_HOLD_ACTUAL_SINGLE_HOLD')
    start,stop=starts[0],ends[0]
    need(events.index(start)<events.index(stop) and same(start['time'],now) and same(start['end'],end) and
         same(stop['time'],end) and stop['stage']==start['stage'] and start['adoption']==stop['adoption']==begin['adoption_sequence'] and
         same(start['cache_time'],begin['cache_time']),'CACHE_HOLD_ACTUAL_HOLD_IDENTITY')
    _vector(start['u'],begin['cache'],4,'CACHE_HOLD_ACTUAL_INPUT');_vector(start['previous'],begin['cache'],4,'CACHE_HOLD_ACTUAL_PREVIOUS')
    need(same(finish['time'],end) and finish['cycle']==current and finish['owner']==1 and finish['task_generation']==begin['task_generation'] and
         finish['stopped'] is False and finish['producer']==begin['producer'] and finish['adoption_sequence']==begin['adoption_sequence'] and
         same(finish['cache_time'],begin['cache_time']),'CACHE_HOLD_FINISH_IDENTITY')
    _vector(finish['cache'],begin['cache'],4,'CACHE_HOLD_FINISH_INPUT');_vector(finish['old'],begin['cache'],4,'CACHE_HOLD_FINISH_PREVIOUS')
    _vector(begin['state'],fs[current]['plant_state'],10,'CACHE_HOLD_CURRENT_STATE',2e-9)
    _vector(begin['omega'],fs[current]['body_velocity_omega'],3,'CACHE_HOLD_CURRENT_OMEGA',2e-9)
    _vector(begin['cache'],fs[current]['actual_previous'],4,'CACHE_HOLD_CURRENT_CACHE')
    for event,stamp in [(begin,now),(finish,end)]:
        _vector(event['state'],event['state'],10,'CACHE_HOLD_FINITE_STATE');_vector(event['omega'],event['omega'],3,'CACHE_HOLD_FINITE_OMEGA')
        if states is not None:
            value=states.get(round(stamp,9));need(value is not None,'CACHE_HOLD_ACTUAL_PHYSICS_TIME')
            t,state=value;need(abs(t-stamp)<=1e-10 and len(state)==13,'CACHE_HOLD_ACTUAL_PHYSICS_TIME')
            state=list(map(float,state));_vector(event['state'],state[:10],10,'CACHE_HOLD_ACTUAL_PHYSICS_STATE',2e-9)
            _vector(event['omega'],state[10:],3,'CACHE_HOLD_ACTUAL_PHYSICS_OMEGA',2e-9)
    return dict(count=1,holds=[copy.deepcopy(begin)],state_bindings_pending=1 if states is None else 0,full_functional_pass=False)
