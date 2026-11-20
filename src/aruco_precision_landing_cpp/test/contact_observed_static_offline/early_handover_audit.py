"""Additional event-causal gate; original Source, Bound, control and physics audits stay mandatory."""
import math

POLICY = 'observed_entry_information_v1'


class Rejected(ValueError):
    pass


def need(condition, reason):
    if not condition:
        raise Rejected('HANDOVER_' + reason)


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def equal(a, b, reason):
    need(isinstance(a, list) and isinstance(b, list) and len(a) == len(b) and
         all(number(x) and number(y) and x == y for x, y in zip(a, b)), reason)


def near(a, b):
    return number(a) and number(b) and abs(a-b) <= 1e-10


def unique(rows, key, reason):
    result = {}
    for row in rows:
        value = row[key]
        need(value not in result, 'DUPLICATE_' + reason)
        result[value] = row
    return result


def clock(event, epoch):
    value = event['clock']
    need(number(value['now_s']) and event['time'] == value['now_s'] and
         type(value['epoch']) is int and value['epoch'] == epoch and type(value['event_sequence']) is int and
         value['event_sequence'] > 0 and value['reset'] is False, 'CLOCK')
    return value


def raw_rates(event, epoch):
    """Reconstruct the original v4/v0 hierarchy and post-request-capable timing from literal input."""
    c = clock(event, epoch)
    status, control = event['feedback']['status'], event['feedback']['control']
    need(type(status['message_version']) is int and type(control['message_version']) is int and
         type(status['nav_state']) is int and type(status['arming_state']) is int and
         status['message_version'] == 4 and status['nav_state'] == 14 and
         status['arming_state'] == 2 and status['failsafe'] is False and
         control['message_version'] == 0, 'RAW_STATUS_OR_VERSION')
    true = {'flag_armed', 'flag_control_offboard_enabled',
            'flag_control_rates_enabled', 'flag_control_allocation_enabled'}
    flags = {'flag_armed', 'flag_control_manual_enabled', 'flag_control_auto_enabled',
             'flag_control_offboard_enabled', 'flag_control_position_enabled',
             'flag_control_velocity_enabled', 'flag_control_altitude_enabled',
             'flag_control_climb_rate_enabled', 'flag_control_acceleration_enabled',
             'flag_control_attitude_enabled', 'flag_control_rates_enabled',
             'flag_control_allocation_enabled', 'flag_control_termination_enabled'}
    need({k for k in control if k.startswith('flag_')} == flags and
         all(control[k] is (k in true) for k in flags), 'RAW_BODY_RATE_FLAGS')
    timings = [status['timing'], control['timing']]
    for t in timings:
        need(t['valid'] is True and isinstance(t['source'], str) and bool(t['source']) and
             t['epoch'] == epoch and type(t['receive_sequence']) is int and
             0 < t['receive_sequence'] <= c['event_sequence'] and
             number(t['sample_time_s']) and number(t['receive_time_s']) and
             0 < t['sample_time_s'] <= t['receive_time_s'] <= c['now_s'] and
             c['now_s']-t['sample_time_s'] <= 10., 'RAW_FEEDBACK_TIMING')
    need(abs(timings[0]['sample_time_s']-timings[1]['sample_time_s']) <= .02,
         'RAW_FEEDBACK_PAIR_SKEW')
    return timings


def audit_early_handover(data, events, frames, publications,source_usage=None):
    """Bind original early request/feedback/held cache/second Bound to real terminal ADOPT.

    Inputs are the same parsed case data/events/Source frames and already verified publications
    used by the parent reader. This function does not verify a Source proof, NLP witness, or held
    physics. Its PASS is only an additional conjunction with those unchanged parent gates.
    """
    try:
        return _audit(data, events, frames, publications,source_usage)
    except (KeyError, IndexError, TypeError) as error:
        raise Rejected('HANDOVER_MALFORMED_REQUIRED_EVIDENCE: ' + str(error)) from error


def _audit(data, events, frames, publications,source_usage):
    if data.get('forecast_continuity_policy')=='certified_forecast_continuity_v1':
        need(source_usage is not None,'REQUIRED_SOURCE_USE_REPORT')
    if source_usage is not None:
        from source_usage_audit import SourceUsageReport
        need(isinstance(source_usage,SourceUsageReport) and source_usage.get('identity_pass') is True,
             'UNAUDITED_SOURCE_USE_REPORT')
    need(data.get('entry_information_policy') == POLICY, 'REQUIRED_NEW_POLICY')
    epoch = data['epoch']
    frames = unique(list(frames.values()) if isinstance(frames, dict) else frames, 'tick', 'FRAME')
    pubs = list(publications.values()) if isinstance(publications, dict) else publications
    pubs = unique(pubs, 'sequence', 'PUBLICATION')
    kinds = lambda kind: [e for e in events if e['kind'] == kind]
    previous_clock = None
    for e in events:
        if e['kind'] not in ('EARLY_HANDOVER_REQUEST', 'BODY_REQUEST_ACCEPTED', 'BODY_RATES_FEEDBACK', 'HANDOVER_HOLD'):
            continue
        need(all(type(e[k]) is int and e[k] > 0 for k in ('request_generation', 'task_generation', 'adoption_sequence')),
             'INTEGER_IDENTITY_METADATA')
        if e['kind'] == 'HANDOVER_HOLD':
            continue
        need(all(type(e[k]) is int for k in ('owner_before', 'owner_after', 'requested_mode', 'observed_mode', 'request_result')),
             'INTEGER_API_METADATA')
        c = clock(e, epoch)
        if previous_clock is not None:
            need(c['event_sequence'] > previous_clock['event_sequence'] and c['now_s'] >= previous_clock['now_s'],
                 'API_CLOCK_SUBSET_REPLAY')
        previous_clock = c
    plans = unique(kinds('PLAN'), 'cycle', 'PLAN')
    endpoints = unique(kinds('OBSERVED_ENDPOINT_RESULTS'), 'time', 'ENDPOINT_RESULTS')
    requests = kinds('EARLY_HANDOVER_REQUEST')
    by_generation = unique(requests, 'request_generation', 'REQUEST_GENERATION')
    unique(requests, 'cycle', 'REQUEST_CYCLE')
    accepted = unique(kinds('BODY_REQUEST_ACCEPTED'), 'request_generation', 'LOCAL_ACCEPTANCE')
    holds = unique(kinds('HANDOVER_HOLD'), 'request_generation', 'HOLD')
    feedback = unique(kinds('BODY_RATES_FEEDBACK'), 'cycle', 'FEEDBACK_CYCLE')
    adopted = [(i, e) for i, e in enumerate(events) if e['kind'] == 'ADOPT']
    positions = {id(e): i for i, e in enumerate(events)}

    def frame_at(event):
        cycle = event['cycle']
        need(type(cycle) is int and cycle in frames, 'CURRENT_SOURCE_FRAME')
        f = frames[cycle]
        need(event['time'] == f['origin'] and near(f['origin'], data['time_origin']+.05*cycle),
             'CURRENT_MODEL_GRID')
        return f

    def source(cycle):
        need(cycle in frames and cycle in pubs, 'CURRENT_VERIFIED_SOURCE')
        f, p = frames[cycle], pubs[cycle]
        need(f['ready'] is True and f['failed'] is False and p['epoch'] == epoch and
             p['origin_s'] == f['origin'] == p['observation_time_s'] and
             p['sequence'] == cycle, 'CURRENT_VERIFIED_SOURCE')
        return p

    def prior(event):
        before = [e for i, e in adopted if i < positions[id(event)]]
        if before:
            a = before[-1]
            old = a['previous']
            # The original advance() sets old=cache at ACTUAL_HOLD_END, without a new ADOPT.
            # Full parent command-stage/physics audits still validate that hold's pairing and execution.
            for e in events[positions[id(a)]+1:positions[id(event)]]:
                if e['kind'] == 'ACTUAL_HOLD_END':
                    need(e['adoption'] == a['sequence'] and e['time'] >= a['time'], 'HOLD_END_ADOPTION_IDENTITY')
                    old = a['u']
            return a['u'], old, a['time'], a['sequence'], a['producer']
        return data['initial_control'], data['initial_previous'], data['initial_cache_time'], data['initial_adoption'], 'INITIAL_CACHE'

    def cache(event, with_old=False, with_state=False):
        u, old, at, seq, producer = prior(event)
        equal(event['cache'], u, 'ACTUAL_CACHE')
        need(event['cache_time'] == at and event['adoption_sequence'] == seq and
             event['producer'] == producer, 'ACTUAL_CACHE_IDENTITY')
        if with_old:
            equal(event['old'], old, 'ACTUAL_OLD_CONTROL')
        if with_state:
            f = frame_at(event)
            equal(event['state'], f['plant_state'], 'ACTUAL_STATE')
            equal(f['actual_previous'], u, 'SOURCE_FRAME_PREVIOUS')
        return u, at, seq

    def bound(plan, target,allow_pinned=False):
        need(plan['selected_time'] == target and plan['time'] in endpoints, 'CURRENT_BOUND_TARGET')
        rows = [r for r in endpoints[plan['time']]['endpoints'] if r['time'] == target]
        need(len(rows) == 1 and rows[0]['status'] == 5 and all(v is True or (type(v) is int and v==1)
             for v in (rows[0]['eligible'],rows[0]['solver'])), 'REAL_BOUND_RECORD')
        frame_at(plan)
        if allow_pinned and source_usage is not None:
            from source_usage_audit import used_source_for_cycle,Rejected as UsageRejected
            try:use=used_source_for_cycle(source_usage,plan['cycle'],'COMMIT')
            except UsageRejected as error:raise Rejected('HANDOVER_UNAUDITED_PINNED_SOURCE: '+str(error)) from error
            need(use['role']=='PINNED_COMMIT' and use['source_tick'] in pubs,'PINNED_SOURCE_USE')
            receipt=pubs[use['source_tick']]
            need(use['time']==plan['time'] and use['epoch']==epoch and use['packet_sequence']==receipt['sequence']+1 and
                 use['origin_time']==receipt['origin_s'] and use['artifact_hash']==receipt['artifact_sha256'] and
                 use['proof_prefix_hash']==receipt['proof_prefix_sha256'],'PINNED_RECEIPT_BINDING')
            equal(use['actual_state'],frames[plan['cycle']]['plant_state'],'PINNED_ACTUAL_STATE')
            equal(use['actual_previous'],frames[plan['cycle']]['actual_previous'],'PINNED_ACTUAL_PREVIOUS')
            return receipt
        return source(plan['cycle'])

    cancellations = kinds('EARLY_HANDOVER_CANCEL')
    for e in cancellations:
        need(e['reason'] == 'SAFE_ABORT_NOT_RECOVERY' and e['task_state'] == 3, 'SOFT_CANCEL_API_RESULT')
        need(not any(r['time'] >= e['time'] for r in requests), 'NEW_REQUEST_AFTER_SOFT_ABORT')
    previous_generation = 0
    for request in requests:
        r = clock(request, epoch);f = frame_at(request);generation = request['request_generation']
        need(type(generation) is int and generation > previous_generation, 'REQUEST_GENERATION_ORDER')
        previous_generation = generation
        need(request['schema'] == 'observed_body_handover_request_v1' and request['accepted'] is True and
             request['owner_before'] == 2 and request['owner_after'] == request['owner'] == 3 and
             request['requested_mode'] == 2 and request['observed_mode'] == 1 and request['request_result'] == 1 and
             request['terminal_output_eligible'] is False and request['terminal_adoption'] is False, 'REQUEST_API_RESULT')
        plan = plans.get(request['cycle'])
        need(plan is not None and type(plan['state']) is int and plan['state'] == 0 and plan['new_command'] is None and
             type(plan['owner']) is int and plan['owner'] == request['owner_after'], 'FIRST_BOUND_WAIT')
        bound(plan, request['pending_T']);cache(request)
        need(generation in accepted and generation in holds, 'REQUEST_ACCEPTANCE_AND_HOLD_REQUIRED')
        a, h = accepted[generation], holds[generation]
        ac = clock(a, epoch)
        need(a['schema'] == 'observed_body_request_accepted_v1' and a['accepted'] is True and
             a['cycle'] == request['cycle'] and near(a['time'], f['origin']+.001) and
             ac['event_sequence'] > r['event_sequence'] and ac['now_s'] > r['now_s'] and
             a['owner_before'] == a['owner_after'] == 3 and a['requested_mode'] == 2 and
             a['observed_mode'] == 1 and a['request_result'] == 2 and a['feedback_yet'] is False and
             a['terminal_output_eligible'] is False and a['task_generation'] == request['task_generation'], 'LOCAL_ACCEPTANCE_ONLY')
        cache(a)
        end = frames[request['cycle']+1]['origin'] if request['cycle']+1 in frames else data['time_origin']+.05*(request['cycle']+1)
        need(h['time'] == request['time'] and h['cycle'] == request['cycle'] and h['end'] == end and
             near(end-f['origin'], .05) and h['mode'] == 'UNQUALIFIED_HANDOVER_HOLD' and
             h['Source_or_Proposed_path_qualified'] is False and
             h['task_generation'] == request['task_generation'], 'COMPLETE_UNQUALIFIED_HOLD')
        cache(h, with_old=True, with_state=True)
        need(not any(i > positions[id(request)] and request['time'] <= e['time'] < end
                     for i, e in adopted), 'ADOPTION_INSIDE_PREVIOUS_HOLD')
        if request['cycle']+1 in plans and plans[request['cycle']+1]['state'] in (0, 1):
            need(request['cycle']+1 in feedback, 'MISSING_NEXT_PERIOD_ACTUAL_FEEDBACK')

    need(set(accepted) == set(holds) == set(by_generation), 'ORPHAN_REQUEST_AUTHORITY')
    last_timing = None
    for cycle, e in sorted(feedback.items()):
        need(e['schema'] == 'observed_body_rates_feedback_v1' and e['accepted'] is True and
             e['requested_mode'] == 2 and e['observed_mode'] == 2 and e['request_result'] == 2,
             'ACTUAL_FEEDBACK_API_RESULT')
        f = frame_at(e);c = clock(e, epoch);timing = raw_rates(e, epoch);cache(e, with_old=True, with_state=True)
        generation = e['request_generation'];need(generation in by_generation, 'FEEDBACK_WITHOUT_REQUEST')
        request = by_generation[generation];r = request['clock'];a = accepted[generation]
        need(c['now_s'] > a['time'] and c['event_sequence'] > a['clock']['event_sequence'] and
             all(t['sample_time_s'] > r['now_s'] and t['receive_sequence'] > r['event_sequence'] for t in timing),
             'FEEDBACK_NOT_STRICTLY_POST_REQUEST')
        if cycle == request['cycle']+1:
            need(e['owner_before'] == 3 and e['owner_after'] == 4 and e['terminal_output_eligible'] is False,
                 'FIRST_ACTUAL_CONFIRMATION')
        else:
            need(cycle > request['cycle']+1 and e['owner_before'] == e['owner_after'] and
                 e['owner_after'] in (4, 5) and e['terminal_output_eligible'] is (e['owner_after'] == 5),
                 'ONGOING_RATES_FEEDBACK')
        need(e['task_generation'] == request['task_generation'], 'FEEDBACK_TASK_GENERATION')
        if last_timing is not None:
            previous_clock, previous_timing = last_timing
            need(c['now_s'] > previous_clock['now_s'] and c['event_sequence'] > previous_clock['event_sequence'] and
                 all(t['sample_time_s'] >= old['sample_time_s'] and t['receive_sequence'] >= old['receive_sequence']
                     for t, old in zip(timing, previous_timing)), 'REPLAYED_FEEDBACK')
        last_timing = c, timing

    terminals = [e for _, e in adopted if e['producer'] == 'TERMINAL']
    used = set()
    for event in terminals:
        candidates = [r for r in requests if positions[id(r)] < positions[id(event)] and r['time'] < event['time']]
        need(candidates, 'TERMINAL_WITHOUT_EARLY_REQUEST')
        request = candidates[-1];generation = request['request_generation']
        need(not any(e['kind'] in ('EARLY_HANDOVER_CANCEL', 'RECOVERY_BEGIN') and
                     request['time'] <= e['time'] <= event['time'] for e in events), 'TERMINAL_AFTER_CANCEL_OR_RECOVERY')
        same_time = [p for p in plans.values() if p['time'] == event['time']]
        need(len(same_time) == 1, 'TERMINAL_WITHOUT_CURRENT_PLAN')
        plan = same_time[0];cycle = plan['cycle']
        need(type(plan['state']) is int and type(plan['owner']) is int and
             plan['state'] == 1 and plan['owner'] == 5 and cycle in feedback and
             positions[id(feedback[cycle])] < positions[id(event)] and
             feedback[cycle]['request_generation'] == generation, 'TERMINAL_BEFORE_ACTUAL_FEEDBACK')
        current = bound(plan, request['pending_T'],generation in used);initial = source(request['cycle'])
        need(current['sequence'] > initial['sequence'] and current['origin_s'] > initial['origin_s'], 'SECOND_FRESH_SOURCE')
        if generation not in used:
            need(cycle == request['cycle']+1, 'SECOND_BOUND_NOT_NEXT_DISTINCT_GRID')
        equal(plan['new_command'], event['u'], 'CURRENT_PRIVATE_COMMAND_BINDING')
        u, _, _, seq, _ = prior(event)
        equal(event['previous'], u, 'ACTUAL_ADOPTION_PREVIOUS')
        need(event['sequence'] == seq+1, 'ACTUAL_ADOPTION_SEQUENCE')
        used.add(generation)

    # Every new first real WAIT/Bound needs its request; later pending WAITs reuse their live one.
    for cycle, p in plans.items():
        rows = endpoints.get(p['time'], {}).get('endpoints', [])
        if p['state'] != 0 or not any(v['status'] == 5 and all(x is True or (type(x) is int and x==1)
                for x in (v['solver'],v['eligible'])) for v in rows):
            continue
        live = [r for r in requests if r['cycle'] <= cycle and r['pending_T'] == p['selected_time'] and
                not any(e['kind'] in ('EARLY_HANDOVER_CANCEL', 'RECOVERY_BEGIN') and
                        r['time'] <= e['time'] <= p['time'] for e in events)]
        need(live, 'FIRST_BOUND_WITHOUT_REQUEST')
    closed = sum(any(e['kind'] in ('EARLY_HANDOVER_CANCEL', 'RECOVERY_BEGIN') and e['time'] >= r['time']
                     for e in events) for r in requests if r['request_generation'] not in used)
    return dict(status='PASS_EARLY_HANDOVER_CAUSAL_COMPONENT_ONLY', requests=len(requests),
                feedback_records=len(feedback), terminal_adoptions=len(terminals),
                pending_requests=len(requests)-len(used)-closed, closed_without_command=closed, full_functional_pass=False,
                original_Source_NMPC_control_physics_and_dwell_gates_required=True)
