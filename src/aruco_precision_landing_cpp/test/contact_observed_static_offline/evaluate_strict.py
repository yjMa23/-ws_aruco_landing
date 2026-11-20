"""独立读取同一实际 StrictPlant case；完成、实时门和着陆数学分别报告。"""
import argparse
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np

import acceptance_admission as admission
import evaluate_full_static as full

NAME = full.NAME
need, close, read = full.need, full.close, full.read
ERRORS = (full.Rejected, AssertionError, OSError, KeyError, ValueError, TypeError, IndexError,
          ArithmeticError, np.linalg.LinAlgError, ET.ParseError)
PERIOD = .05


def records(path):
    for value in full.records(path):
        # JSON的1e309也会变成inf；parse_constant单独不能覆盖此输入。
        json.dumps(value, allow_nan=False)
        yield value


def vector(value, length):
    result = np.asarray(value, float)
    need(result.shape == (length,) and np.isfinite(result).all(), 'INVALID_STRICT_VECTOR')
    return result


def statistics(values):
    result = full.prefix.statistics(values)
    result['status'] = 'MEASURED' if values else 'NOT_REACHED'
    result['quantile_method'] = 'NUMPY_LINEAR'
    return result


def utc(value):
    stamp = datetime.fromisoformat(value.replace('Z', '+00:00'))
    need(stamp.tzinfo is not None, 'PROCESS_TIMESTAMP_WITHOUT_TIMEZONE')
    return stamp


def verify_process(case, command, process, runner, data):
    need(command['mode'] == 'strict' and command['zero_compute_delay_assumption'] is False and
         command['environment']['CONTACT_OBSERVED_STATIC_MODE'] == 'strict' and
         runner['zero_compute_delay_assumption'] is False and
         runner['actual_strict_scheduler_executed'] is True, 'ACTUAL_STRICT_MODE_REQUIRED')
    need(Path(command['cwd']).resolve() == case, 'STRICT_CASE_CWD_MISMATCH')
    argv = command['argv']
    need(isinstance(argv, list) and '--gtest_filter=ObservedStaticMission.Strict' in argv and
         not any('delay_replay' in str(arg).lower() for arg in argv), 'REAL_STRICT_ENTRY_REQUIRED')
    binary = Path(argv[0])
    need(binary.is_file() and full.sha(binary) == command['binary_sha256'] == process['binary_sha256'],
         'STRICT_EXECUTED_BINARY_IDENTITY')
    acceptance = Path(command['functional_acceptance_path'])
    need(acceptance.is_file() and full.sha(acceptance) == command['functional_acceptance_sha256'] and
         command['functional_binary_sha256'] == command['binary_sha256'], 'STRICT_FROZEN_FUNCTIONAL_VERSION')
    functional = read(acceptance)
    need(functional['case_identity'] == command['functional_case_identity'] and
         functional['offline_static_functional_pass'] is True, 'SAME_VERSION_FUNCTIONAL_ACCEPTANCE_REQUIRED')
    admission.verify_continuous_reference(acceptance.parent, functional)
    frozen = functional['raw_case_identity_manifest']
    need(frozen['case_identity'] == functional['case_identity'] == full.continuous.digest(frozen['members']),
         'FUNCTIONAL_RAW_IDENTITY_NOT_BOUND')
    inputs = [row for row in frozen['members'] if row['name'] == NAME+'_contact_input.json']
    need(len(inputs) == 1, 'FUNCTIONAL_ORIGINAL_INITIAL_INPUT_MISSING')
    functional_input = acceptance.parent/inputs[0]['name']
    need(functional_input.is_file() and full.sha(functional_input) == inputs[0]['sha256'] and
         functional_input.stat().st_size == inputs[0]['bytes'], 'FUNCTIONAL_INITIAL_INPUT_IDENTITY_CHANGED')
    original = read(functional_input)
    need(all(original[key] == data[key] for key in ['initial', 'initial_control', 'initial_previous',
        'initial_cache_time', 'initial_adoption', 'physical', 'contact', 'motion', 'time_origin',
        'macro_dt', 'force_bias_n', 'continuation_s']), 'STRICT_ORIGINAL_INITIAL_MODEL_OR_CACHE_CHANGED')
    need(type(process['exit_code']) is int and process['exit_code'] >= 0 and
         process['process_terminated'] is False and process['proof_worker_terminated'] is False and
         process['proof_worker_exit_code'] == 0 and process['evidence_status'] == 'COMPLETE_PREFIX' and
         process.get('stop_reason') is None and process['frozen_version_unchanged'] is True,
         'STRICT_PROCESS_NOT_NATURALLY_SEALED')
    need(process['log_sha256'] == full.sha(case/'actual.log'), 'STRICT_ORIGINAL_LOG_IDENTITY')
    started, finished, deadline = [utc(process[key]) for key in ['started_utc', 'finished_utc', 'deadline_utc']]
    need(started < finished <= deadline, 'STRICT_PROCESS_OUTSIDE_REGISTERED_DEADLINE')
    root = ET.parse(case/'actual.gtest.xml').getroot()
    tests = [node for suite in root.iter('testsuite') if suite.get('name') == 'ObservedStaticMission'
             for node in suite.findall('testcase') if node.get('name') == 'Strict']
    need(len(tests) == 1 and tests[0].get('status', 'run') == 'run' and
         tests[0].get('result', 'completed') == 'completed' and not tests[0].findall('skipped'),
         'STRICT_GTEST_NOT_EXECUTED_OR_SEALED')
    return dict(status='PASS', exit_code=process['exit_code'],
        gtest_failures=len(list(root.iter('failure')))+len(list(root.iter('error'))),
        same_elf_functional_case_identity=command['functional_case_identity'],
        functional_acceptance_sha256=command['functional_acceptance_sha256'],
        functional_trajectory_proof_reference=dict(functional['stages']['continuous']['trajectory_proof_reference']))


def verify_initial(command, data):
    need(data['time_origin'] == 1000. and data['macro_dt'] == .001 and data['force_bias_n'] == .1 and
         data['continuation_s'] == 1. and data['motion']['mode'] == 0 and data['epoch'] > 0,
         'ORIGINAL_STRICT_PHYSICAL_CONTRACT_CHANGED')
    need(command['initial_com_ned_m'] == [.04, -.025, -5.] and command['model_time_budget_s'] == 30. and
         command['observation_seed'] == 1100000001 and command['sample_period_s'] == PERIOD,
         'ORIGINAL_STRICT_TASK_CONTRACT_CHANGED')
    close(vector(data['initial'], 13)[:6], [.04, -.025, -5., 0., 0., 0.], 0.)
    original_q = full.ref.multiply(np.array([math.cos(.005/2), math.sin(.005/2), 0., 0.]),
                                  np.array([math.cos(-.007/2), 0., math.sin(-.007/2), 0.]))
    close(data['initial'][6:10], original_q, 2e-16); close(data['initial'][10:], [0., 0., 0.], 0.)
    close(vector(data['initial_control'], 4), [14.715, 0., 0., 0.], 0.)
    close(vector(data['initial_previous'], 4), data['initial_control'], 0.)
    need(type(data['initial_adoption']) is int and data['initial_adoption'] == 1 and data['initial_cache_time'] == 999.996,
         'ORIGINAL_INITIAL_CACHE_IDENTITY_CHANGED')


def clock(snapshot):
    stamp, wall, lag = [snapshot[key] for key in ['time', 'wall_time', 'physics_lag_s']]
    need(all(isinstance(v, (int, float)) and math.isfinite(v) for v in [stamp, wall, lag]) and
         stamp >= 1000. and wall >= stamp and lag >= 0., 'INVALID_STRICT_PHYSICS_WALL_CLOCK')
    close(lag, wall-stamp, 1e-10)
    need(type(snapshot['stopped']) is bool and isinstance(snapshot['failure'], str) and
         type(snapshot['adopted']) is int and snapshot['adopted'] > 0, 'INVALID_STRICT_SNAPSHOT_IDENTITY')
    return lag


def state_at(states, stamp):
    return full.at_state(states, stamp)


def cache_at(data, adoptions, stamp, through=None):
    cache = vector(data['initial_control'], 4); old = vector(data['initial_previous'], 4)
    adopted, cache_time, producer = data['initial_adoption'], data['initial_cache_time'], 'INITIAL_CACHE'
    for event in adoptions:
        if event['time'] > stamp or (through is not None and event['sequence'] > through): break
        old, cache = cache, vector(event['u'], 4)
        adopted, cache_time, producer = event['sequence'], event['time'], event['producer']
    index = max(0, round((stamp-1000.)/PERIOD))
    while 1000.+index*PERIOD > stamp: index -= 1
    grid = 1000.+index*PERIOD
    if grid > 1000. and grid > cache_time:
        old = cache.copy()
    return dict(cache=cache, old=old, adopted=adopted, cache_time=cache_time, producer=producer)


def identity(snapshot, expected):
    close(snapshot['cache'], expected['cache'], 0.); close(snapshot['old'], expected['old'], 0.)
    need(all(snapshot[key] == expected[key] for key in ['adopted', 'cache_time', 'producer']),
         'STRICT_ACTUAL_PREVIOUS_CACHE_IDENTITY')


def snapshot_state(snapshot, states, failed_trial=None):
    clock(snapshot)
    actual = state_at(states, snapshot['time'])
    if (failed_trial is not None and snapshot['time'] == failed_trial['time'] and
            snapshot['stopped'] and snapshot['failure'] == failed_trial['reason']):
        # 失败trial已做ideal-rate采用但未推进时间；先前commit/历史sample仍属采用前阶段。
        actual = actual.copy(); actual[10:] = failed_trial['actual_omega_after_failed_trial']
    close(vector(snapshot['state'], 10), actual[:10]); close(vector(snapshot['omega'], 3), actual[10:])


def replay(case, data, summary, events):
    """逐原13D积分及完整失败trial；不以finish的历史窗口布尔值代替数学。"""
    rows = records(case/(NAME+'_contact_steps.jsonl'))
    adoptions = [event for event in events if event['kind'] == 'ADOPT']
    previous_time, sequence = 1000., data['initial_adoption']
    for event in adoptions:
        need(event['time'] >= previous_time and event['sequence'] == sequence+1, 'STRICT_ADOPTION_ORDER')
        before = cache_at(data, adoptions, event['time'], sequence)
        close(event['previous'], before['cache'], 0.)
        candidate = vector(event['u'], 4)
        need(0 <= candidate[0] <= 30 and np.all(np.abs(candidate[1:]) <= 1.5), 'STRICT_ADOPTION_CONTROL_BOX')
        previous_time, sequence = event['time'], event['sequence']
    p, c = vector(data['physical'], 33), vector(data['contact'], 5)
    x = vector(data['initial'], 13).copy(); initial = x.copy()
    cumulative = np.zeros(13); jump = np.zeros(3); work = 0.; stamp = 1000.
    contacted = rebound = False; first = settled = -1.; dwell_s = 0.; count = trials = 0; failed = None
    states = {round(stamp, 9):(stamp, x.copy())}; controls = {}; points = [(0., False)]
    maxima = dict(state=0., integral=0., algebra=0., energy=0., linear=0., angular=0., local_ratio=0.)
    initial_energy = full.ref.evaluate(x, vector(data['initial_control'], 4), vector(data['initial_previous'], 4),
        p, c, data['motion'], 0., False, False)['energy']
    def checkpoint(t, state):
        points.append((t, full.ref.quiet_sample(full.ref.evaluate(state, u, old, p, c, data['motion'], t, True), True, p)))
    for row in rows:
        need(failed is None, 'STRICT_FAILED_TRIAL_NOT_FINAL'); trials += 1
        close(row['a'], stamp, 1e-10); dt = row['b']-row['a']
        need(0 < dt <= .001+1e-12, 'STRICT_ORIGINAL_MACRO_STEP_CHANGED')
        expected = cache_at(data, adoptions, stamp)
        identity(dict(cache=row['u'], old=row['old'], adopted=row['adoption'],
                      cache_time=row['cache_time'], producer=row['producer']), expected)
        need(row['hold_stage'] == row['adoption']-data['initial_adoption'], 'STRICT_HOLD_STAGE_IDENTITY')
        u, old = vector(row['u'], 4), vector(row['old'], 4)
        maxima['state'] = max(maxima['state'], close(row['before_rate_adoption'], x))
        need(bool(row['pre_contacted']) == contacted, 'STRICT_CONTACT_HISTORY_RESET')
        impulse = np.zeros(3); added_work = 0.
        if not contacted:
            impulse = full.ref.rotation(x[6:10])@full.ref.inertia(p)@(u[1:]-x[10:])
            added_work = .5*(u[1:]@full.ref.inertia(p)@u[1:]-x[10:]@full.ref.inertia(p)@x[10:])
            x[10:] = u[1:]
        close(row['ideal_jump_impulse'], impulse, 1e-10); close(row['ideal_jump_work'], added_work, 1e-10)
        close(row['x'], x)
        if not row['ok']:
            need(bool(row['failure']), 'STRICT_FAILED_TRIAL_WITHOUT_REASON')
            failed = dict(reason=row['failure'], time=stamp, trial_end=row['b'],
                          trial_sha256=full.continuous.digest(row),
                          original_failure_retained=True, failure_cause_independently_reproduced=False,
                          actual_omega_after_failed_trial=x[10:].tolist())
            continue
        need(not row['failure'], 'STRICT_SUCCESSFUL_STEP_HAS_FAILURE')
        jump += impulse; work += added_work; start_points = len(points); t = stamp-1000.
        if row['first']:
            need(not contacted, 'STRICT_MULTIPLE_FIRST_CONTACTS')
            tau, event = full.ref.first_event(x, u, old, p, c, data['motion'], t, dt)
            need(tau is not None, 'STRICT_FIRST_EVENT_NOT_REPRODUCED')
            close(t+tau, row['event_time'], 1e-10); close(event, row['event_x']); close(tau, row['pre_dt'], 1e-10)
            event_eval = full.ref.evaluate(event, u, old, p, c, data['motion'], t+tau, True)
            foot = int(np.argmin(event_eval['rho'][:, 2]))
            need(foot == row['event_foot'] and abs(event_eval['rho'][foot, 2]) < 1e-10 and
                 event_eval['vrel'][foot, 2] < 0, 'STRICT_FIRST_CONTACT_GEOMETRY')
            before = full.ref.pre_integral(x, event, u, old, p, c, data['motion'], t, tau)
            y, integral, elapsed = full.ref.recorded_post(event, u, old, p, c, data['motion'],
                t+tau, row['post_dt'], maxima, checkpoint)
            close(elapsed, dt-tau, 1e-10); integral += before; first = 1000.+t+tau; contacted = True
        elif contacted:
            y, integral, elapsed = full.ref.recorded_post(x, u, old, p, c, data['motion'], t,
                row['post_dt'], maxima, checkpoint)
            close(elapsed, dt, 1e-12)
        else:
            need(not row['post_dt'], 'STRICT_POSTCONTACT_SUBSTEP_BEFORE_CONTACT')
            y = full.ref.free_step(x, u, p, dt)
            integral = full.ref.pre_integral(x, y, u, old, p, c, data['motion'], t, dt)
            close(row['pre_dt'], dt, 1e-12)
            for fraction in [.25, .5, .75, 1.]:
                sample = full.ref.free_step(x, u, p, dt*fraction)
                need(full.ref.evaluate(sample, u, old, p, c, data['motion'], t+dt*fraction,
                                      False, False)['rho'][:, 2].min() > 0, 'STRICT_PREFIX_MISSED_CONTACT')
        need(bool(row['next_contacted']) == contacted, 'STRICT_NEXT_CONTACT_HISTORY_CHANGED')
        maxima['state'] = max(maxima['state'], close(y, row['next']))
        maxima['integral'] = max(maxima['integral'], close(integral, row['integral'], 2e-8)); cumulative += integral
        evaluation = full.ref.evaluate(y, u, old, p, c, data['motion'], row['b']-1000., contacted)
        for key, value in evaluation.items():
            maxima['algebra'] = max(maxima['algebra'], close(value, row['eval'][key], 2e-6))
        need(evaluation['fn'].min() >= 0 and evaluation['power'][12] >= -1e-10, 'STRICT_CONTACT_FORCE_SIGN')
        for foot in range(4):
            normal = full.ref.deck(data['motion'], row['b']-1000.)[2][:, 2]
            tangent = evaluation['forces'][foot]-normal*evaluation['fn'][foot]
            need(np.linalg.norm(tangent) <= c[2]*evaluation['fn'][foot]+1e-12, 'STRICT_COULOMB_CONE')
        maxima['energy'] = max(maxima['energy'], abs(evaluation['energy']-initial_energy-cumulative[10]-cumulative[11]+cumulative[12]-work))
        maxima['linear'] = max(maxima['linear'], float(np.max(np.abs(p[0]*(y[3:6]-initial[3:6])-cumulative[4:7]))))
        maxima['angular'] = max(maxima['angular'], float(np.max(np.abs(full.ref.rotation(y[6:10])@full.ref.inertia(p)@y[10:]-
            full.ref.rotation(initial[6:10])@full.ref.inertia(p)@initial[10:]-cumulative[7:10]-jump))))
        quiet = full.ref.quiet_sample(evaluation, contacted, p)
        need(quiet is not None, 'STRICT_INVALID_QUIET_METRIC')
        if len(points) == start_points: points.append((row['b']-1000., quiet))
        need(0 <= row['pre_dt'] <= dt and (row['first'] or row['pre_dt'] == (0. if contacted else dt)), 'STRICT_EVENT_DURATION')
        dwell_s = dwell_s+dt-row['pre_dt'] if quiet else 0.
        if settled < 0 and dwell_s >= .1-1e-12: settled = row['b']
        rebound |= contacted and evaluation['fn'].sum() == 0 and evaluation['rho'][:, 2].min() > 1e-7 and evaluation['vrel'][:, 2].max() > 0
        controls[round(row['a'], 9)] = u.copy(); x = y; stamp = row['b']; count += 1
        states[round(stamp, 9)] = (stamp, x.copy())
    need((count > 0 or failed is not None) and count == summary['actual_steps'], 'STRICT_COMPLETE_ACTUAL_STEP_COUNT')
    close(stamp, summary['end_time'], 1e-10); close(x, summary['final'])
    close(cumulative, summary['integral'], 2e-8); close(jump, summary['ideal_jump_impulse'], 1e-10)
    close(work, summary['ideal_jump_work'], 1e-10)
    need(abs(first-summary['first_contact']) <= 1e-10 and bool(summary['rebound']) == bool(rebound) and
         bool(summary['settled']) == (settled >= 0) and abs(settled-summary['settled_at']) <= 1e-10,
         'STRICT_ORIGINAL_PHYSICAL_SUMMARY')
    need(maxima['energy'] <= .001 and maxima['linear'] <= 2e-9 and maxima['angular'] <= 2e-5 and
         maxima['local_ratio'] <= 1., 'STRICT_ORIGINAL_NUMERICAL_BUDGET')
    exclusion = full.ref.verify_dwell_points(case/(NAME+'_dwell_points.csv'), points, 0., stamp-1000., summary)
    return dict(status='FAIL' if failed else 'PASS', actual_steps=count, recorded_trials=trials,
        failed_trial=failed, maxima=maxima, first_contact=first, settled_at=settled,
        sampled_settled=settled >= 0, continuous_dwell_exclusion=exclusion,
        historical_first_equals_capture=first == summary['capture_Tc']), states, controls, adoptions


def verify_commits(events, data, states, adoptions, model_end=1030., failed_trial=None):
    commits = [event for event in events if event['kind'] == 'STRICT_COMMIT']
    accepted = [event for event in commits if event['accepted'] is True]
    need(len(accepted) == len(adoptions), 'STRICT_ADOPT_WITHOUT_ONE_REAL_COMMIT')
    proposed_sequences = set()
    for proposed in events:
        if proposed['kind'] != 'PROPOSED_APPROACH' or proposed.get('committed') is not True: continue
        adoption, stamp = proposed['adoption'], proposed['now']
        sequence = adoption['sequence']
        need(type(sequence) is int and sequence > 0 and adoption['accepted'] is True and
             type(stamp) in (int, float) and math.isfinite(stamp), 'STRICT_PROPOSED_ADOPTION_IDENTITY')
        matched = [event for event in accepted if event.get('adoption') == sequence]
        need(sequence not in proposed_sequences and len(matched) == 1, 'STRICT_PROPOSED_ADOPTION_COMMIT')
        proposed_sequences.add(sequence); event = matched[0]
        need(event['producer'] == 'NATIVE_POSITION' and event['actual']['adopted'] == sequence,
             'STRICT_PROPOSED_ADOPTION_IDENTITY')
        ball = event.get('terminal_ball')
        anchor = ball.get('exact_anchor_time') if isinstance(ball, dict) else None
        need(type(anchor) in (int, float) and math.isfinite(anchor) and anchor == stamp,
             'STRICT_PROPOSED_EXACT_ANCHOR')
    applied = iter(adoptions); lag = []; terminal = []
    for event in commits:
        need(type(event['accepted']) is bool, 'INVALID_STRICT_COMMIT_ACCEPTANCE_FIELD')
        requested, actual = event['requested'], event['actual']
        snapshot_state(requested, states, failed_trial); snapshot_state(actual, states, failed_trial); lag.append(clock(actual))
        close(event['time'], actual['time'], 1e-10); close(event['wall_time'], actual['wall_time'], 1e-10)
        close(event['physics_lag_s'], actual['physics_lag_s'], 1e-10)
        candidate = vector(event['candidate'], 4); gate = event['gate_wall_time']
        need(math.isfinite(gate) and requested['time'] <= actual['time'] <= gate and
             event['complete_commit_wallclock_s'] >= 0, 'INVALID_STRICT_COMMIT_CLOCK')
        identity(requested, cache_at(data, adoptions, requested['time'], requested['adopted']))
        identity(actual, cache_at(data, adoptions, actual['time'], actual['adopted']))
        ball = event.get('terminal_ball')
        anchor = ball.get('exact_anchor_time') if isinstance(ball, dict) else None
        finite_anchor = type(anchor) in (int, float) and math.isfinite(anchor)
        exact_anchor = finite_anchor and requested['time'] == actual['time'] == gate == anchor
        if not event['accepted']:
            need(event['reason'] and actual['adopted'] == requested['adopted'] and
                 actual['cache_time'] == requested['cache_time'] and actual['producer'] == requested['producer'],
                 'REJECTED_STRICT_COMMIT_CHANGED_CACHE')
            close(actual['cache'], requested['cache'], 0.)
            if event['reason'] == 'STRICT_COMMIT_PLAN_ANCHOR_STALE':
                need(type(anchor) in (int, float) and not exact_anchor,
                     'STRICT_PLAN_ANCHOR_REJECTION_NOT_REPRODUCED')
                need(not actual['stopped'] and actual['failure'] == '',
                     'STRICT_PLAN_ANCHOR_REJECTION_IS_PLANT_FAILURE')
                close(actual['old'], requested['old'], 0.)
            if event['reason'] == 'STRICT_ADOPTION_STATE_UNPROVEN_AT_WALL':
                need(actual['time'] < gate, 'STRICT_UNPROVEN_WALL_REJECTION_WITHOUT_LAG')
                need(not actual['stopped'] and actual['failure'] == '',
                     'STRICT_UNPROVEN_WALL_REJECTION_IS_PLANT_FAILURE')
                close(actual['old'], requested['old'], 0.)
            continue
        if anchor is not None:
            need(exact_anchor, 'STRICT_EXACT_PLAN_ANCHOR')
        adoption = next(applied)
        need(gate <= actual['wall_time'], 'STRICT_ACCEPTED_GATE_AFTER_ACTUAL_SAMPLE')
        need(event['reason'] == 'STRICT_COMMIT_ACCEPTED' and actual['failure'] == '' and not actual['stopped'],
             'STRICT_ADOPTED_STOPPED_OR_FAILED_PLANT')
        need(event['adoption'] == actual['adopted'] == adoption['sequence'] == requested['adopted']+1 and
             event['producer'] == adoption['producer'] == actual['producer'], 'STRICT_ADOPTION_TRANSACTION_IDENTITY')
        close(adoption['time'], actual['time'], 0.); close(adoption['u'], candidate, 0.)
        close(adoption['previous'], requested['cache'], 0.); close(actual['old'], requested['cache'], 0.)
        close(actual['cache_time'], actual['time'], 0.)
        before = cache_at(data, adoptions, actual['time'], requested['adopted'])
        identity(requested, before)
        end, deadline = event['end'], event['deadline']; hold = end-gate
        need(all(math.isfinite(v) for v in [end, deadline]) and requested['time'] <= deadline <= model_end and
             end <= model_end and gate <= deadline and 0 < hold <= PERIOD,
             'STRICT_LATE_OR_INVALID_ADOPTION')
        need(0 <= candidate[0] <= 30 and np.all(np.abs(candidate[1:]) <= 1.5) and
             np.all(np.abs(candidate-before['cache']) <= np.array([3., .15, .15, .15])*(hold/PERIOD)),
             'STRICT_ACTUAL_REMAINING_HOLD_CONTROL_LIMIT')
        need(adoption['time'] == actual['time'] == gate, 'STRICT_ADOPTION_PRECEDES_WALL_GATE')
        if event['producer'] == 'TERMINAL': need(ball is not None, 'STRICT_TERMINAL_EXECUTION_BALL_MISSING')
        if ball is not None:
            center = vector(ball['state'], 10); omega = vector(ball['omega'], 3); radius = vector(ball['radius'], 4)
            need(np.all(radius >= 0), 'INVALID_STRICT_EXECUTION_RADIUS')
            if event['producer'] == 'TERMINAL' or anchor is not None:
                close(center, requested['state'], 0.); close(omega, requested['omega'], 0.)
                need(np.array_equal(radius, [.0001]*4), 'STRICT_ORIGINAL_EXECUTION_RADII_CHANGED')
            state = vector(actual['state'], 10)
            q, qc = state[6:10], center[6:10]
            need(np.linalg.norm(q) > 0 and np.linalg.norm(qc) > 0, 'INVALID_STRICT_EXECUTION_QUATERNION')
            angle = 2*math.atan2(np.linalg.norm(full.ref.multiply(q/np.linalg.norm(q),
                np.r_[qc[0], -qc[1:]]/np.linalg.norm(qc))[1:]),
                abs(float((q/np.linalg.norm(q))@(qc/np.linalg.norm(qc)))))
            need(np.linalg.norm(state[:3]-center[:3]) <= radius[0] and
                 np.linalg.norm(state[3:6]-center[3:6]) <= radius[1] and angle <= radius[2] and
                 np.linalg.norm(vector(actual['omega'], 3)-omega) <= radius[3], 'STRICT_CURRENT_EXECUTION_BALL')
        if event['producer'] == 'TERMINAL':
            cycle = round((end-1000.)/PERIOD)-1
            plans = [e for e in events if e['kind'] == 'PLAN' and e.get('new_command') is not None and
                     e['cycle'] == cycle and e['time'] == requested['time'] and
                     np.array_equal(e['new_command'], candidate)]
            need(len(plans) == 1, 'STRICT_TERMINAL_CURRENT_WINDOW_EVIDENCE_MISSING')
            plan = plans[0]
            remaining = plan['selected_time']-gate
            first = not terminal
            if first:
                need(remaining >= .1, 'STRICT_ORIGINAL_100MS_WINDOW_MISSED')
            else:
                need(plan['selected_time'] == terminal[0]['selected_time'], 'STRICT_LOCKED_TERMINAL_TARGET_CHANGED')
            need(end <= plan['selected_time'] and remaining > 0, 'STRICT_TERMINAL_HOLD_PAST_LOCKED_TARGET')
            terminal.append(dict(time=actual['time'], gate_wall_time=gate, remaining_window_s=remaining,
                                 selected_time=plan['selected_time'], first_actual_terminal_adoption=first,
                                 current_execution_ball_checked=True))
    return dict(status='PASS', actual_commits=len(commits), actual_adoptions=len(accepted),
                rejected_commits=len(commits)-len(accepted), terminal_gates=terminal), lag


def verify_frames(case, frames, timing, data, states, adoptions, events, failed_trial=None):
    need(len(frames) == len(timing) > 0, 'STRICT_COMPLETE_SOURCE_TIMING_COUNT')
    lag = []; critical = []
    p = vector(data['physical'], 33)
    outputs = [event for event in events if event['kind'] == 'LIVE_SOURCE_RESULT']
    need(len(outputs) == len(frames), 'STRICT_COMPLETE_SOURCE_OUTPUT_COUNT')
    for tick, (frame, cost, output) in enumerate(zip(frames, timing, outputs)):
        stamp = 1000.+PERIOD*tick
        need(frame['tick'] == cost['tick'] == tick and frame['origin'] == frame['request_model_time'] == stamp and
             cost['model_time'] == cost['request_model_time'] == stamp and
             frame['zero_compute_delay_assumption'] is False and frame['qualified_adoption'] is False,
             'STRICT_ALL_ORIGINAL_SOURCE_REQUESTS_REQUIRED')
        state = state_at(states, stamp)
        close(frame['plant_state'], state[:10]); close(frame['body_velocity_omega'], state[10:])
        close(frame['actual_previous'], cache_at(data, adoptions, stamp)['cache'], 0.)
        rotation = full.ref.rotation(state[6:10]); arm = -p[8:11]
        close(frame['body_position'], state[:3]+rotation@arm)
        close(frame['body_velocity'], state[3:6]+rotation@np.cross(state[10:], arm))
        request_wall, producer_return = frame['request_wall_time'], frame['return_model_time']
        physical_return, sample_wall = frame['physics_return_time'], frame['physics_sample_wall_time']
        complete_return = cost['complete_source_return_model_time']
        output_return = output['complete_source_output_model_time']
        values = [request_wall, producer_return, physical_return, sample_wall, complete_return,
                  frame['compute_wallclock_s'], cost['complete_source_wallclock_s'], cost['source_construction_wallclock_s'],
                  output_return, output['complete_source_through_output_s']]
        need(all(isinstance(v, (int, float)) and math.isfinite(v) for v in values) and
             stamp <= request_wall < producer_return <= sample_wall <= complete_return <= output_return and
             stamp <= physical_return <= sample_wall and
             frame['compute_wallclock_s'] >= 0 and cost['complete_source_wallclock_s'] >= frame['compute_wallclock_s'] and
             cost['source_construction_wallclock_s'] >= 0 and output['cycle'] == tick and
             output['ready'] == frame['ready'] and output['failed'] == frame['failed'] and
             output['complete_source_through_output_s'] >= cost['complete_source_wallclock_s'],
             'STRICT_SOURCE_WALL_PHYSICS_PROGRESS')
        need(physical_return > stamp or (failed_trial is not None and physical_return == failed_trial['time'] == stamp),
             'STRICT_SOURCE_COMPUTE_WITHOUT_REAL_PHYSICS_PROGRESS')
        close(cost['request_wall_time'], request_wall, 1e-10)
        close(cost['step_wallclock_s'], frame['compute_wallclock_s'], 1e-10)
        need(producer_return-request_wall+1e-9 >= frame['compute_wallclock_s'] and
             complete_return-request_wall+cost['source_construction_wallclock_s']+1e-9 >= cost['complete_source_wallclock_s'] and
             output_return-request_wall+cost['source_construction_wallclock_s']+1e-9 >= output['complete_source_through_output_s'],
             'STRICT_SOURCE_COST_NOT_IN_REAL_WALL_INTERVAL')
        close(frame['physics_lag_s'], sample_wall-physical_return, 1e-10)
        state_at(states, physical_return); lag.append(frame['physics_lag_s'])
        critical.append(dict(tick=tick, sample_model_time=stamp, request_wall_time=request_wall,
            producer_return_model_time=producer_return, physics_return_time=physical_return,
            physics_sample_wall_time=sample_wall, complete_source_return_model_time=complete_return,
            complete_source_output_model_time=output_return,
            total_sample_age_at_complete_return_s=output_return-stamp))
    for event in events:
        if event['kind'] != 'STRICT_COMMIT' or not event['accepted']: continue
        tick = round((event['end']-1000.)/PERIOD)-1
        need(0 <= tick < len(frames) and event['gate_wall_time'] >= outputs[tick]['complete_source_output_model_time'] and
             event['requested']['time'] >= frames[tick]['physics_return_time'],
             'STRICT_ADOPTION_PRECEDES_SOURCE_RETURN_OR_USES_OLD_STATE')
        critical[tick]['actual_adoption_time'] = event['actual']['time']
        critical[tick]['actual_gate_wall_time'] = event['gate_wall_time']
        critical[tick]['observation_to_actual_gate_s'] = event['gate_wall_time']-frames[tick]['request_model_time']
    return dict(status='PASS', sensor_queries=len(frames), actual_13D_body_inputs_recomputed=True,
                critical_path=critical), lag


def timings(case, events, source_rows, runner):
    with (case/(NAME+'_contact_cycle_timing.csv')).open() as stream:
        cycles = list(csv.DictReader(stream))
    need(len(cycles) == len(source_rows), 'STRICT_WHOLE_PERIOD_COUNT')
    outputs = [event for event in events if event['kind'] == 'LIVE_SOURCE_RESULT']
    for index, row in enumerate(cycles):
        need(int(row['cycle']) == index and float(row['now']) == 1000.+PERIOD*index, 'STRICT_WHOLE_PERIOD_ORDER')
        whole, recorded = float(row['whole_s']), float(row['through_cost_record_s'])
        need(math.isfinite(whole) and math.isfinite(recorded) and
             0 <= source_rows[index]['complete_source_wallclock_s'] <= outputs[index]['complete_source_through_output_s'] <= whole <= recorded,
             'STRICT_WHOLE_COST_EXCLUDES_SOURCE')
    pairs, outer = full.request_result_pairs(case); solver = []; backend = []; solver_calls = 0
    exported = {}
    for request_path, result_path in pairs:
        request, result = read(request_path)['request'], read(result_path)
        need(request['known_synthetic'] is False, 'STRICT_NMPC_KNOWN_SYNTHETIC_INPUT')
        if '_accepted_request.json' in request_path.name: continue
        elapsed, internal = result['elapsed_s'], result['backend_elapsed_s']
        need(math.isfinite(elapsed) and math.isfinite(internal) and 0 <= internal <= elapsed, 'STRICT_NMPC_REQUEST_TIMING')
        solver.append(elapsed)
        if result['solver_called']: backend.append(internal); solver_calls += 1
        exported[request_path.name] = (request, result)
    related = any(e['kind'] in ['PLAN', 'DISPATCH', 'RECEIPT'] or
                  (e['kind'] == 'ADOPT' and e['producer'] == 'TERMINAL') for e in events)
    need(pairs or not (related or outer or runner.get('plan_count', 0) or runner.get('terminal_commands', 0)),
         'STRICT_NMPC_REACHED_WITHOUT_COMPLETE_EXPORTS')
    if pairs or related or outer: full.audit_solver_exports(case, events, exported)
    source = statistics([row['complete_source_through_output_s'] for row in outputs])
    nmpc, whole = statistics(solver), statistics([float(row['whole_s']) for row in cycles])
    nmpc.update(request_file_count=len(pairs)+len(outer), result_file_count=len(pairs),
                frozen_T_ctrl_s=PERIOD, actual_solver_calls=solver_calls,
                finite_solutions_independently_checked=False)
    api = statistics([e['elapsed'] for e in events if e['kind'] == 'CONTROL_PERIOD'])
    solve_pass = (bool(solver) and nmpc['p95_ms'] <= 25. and nmpc['p99_ms'] <= 40. and
                  nmpc['max_ms'] <= 50. and nmpc['miss_50ms'] == 0)
    recorded = statistics([float(row['through_cost_record_s']) for row in cycles])
    known_fail = (source['miss_50ms'] > 0 or whole['miss_50ms'] > 0 or recorded['miss_50ms'] > 0 or
                  api['miss_50ms'] > 0 or (bool(solver) and not solve_pass))
    gate = dict(status='FAIL' if known_fail else 'UNRESOLVED', passed=False if known_fail else None,
        frozen_solve_gate=dict(p95_fraction=.5, p99_fraction=.8, max_fraction=1., formal_miss=0),
        T_ctrl_s=PERIOD, solve_timing_pass=solve_pass if solver else None,
        reason='ORIGINAL_SAME_CASE_TIMING_GATE_MISSED' if known_fail else
               'NMPC_AND_SAFE_FALLBACK_QUALIFICATION_NOT_ESTABLISHED')
    return dict(source=source, source_producer=statistics([row['step_wallclock_s'] for row in source_rows]),
        nmpc=nmpc, nmpc_backend=statistics(backend), controller_api=api, whole=whole,
        whole_through_cost_record=recorded), gate


def reached_mathematics(case, identity_value, data, summary, events, publications, states, controls):
    """调用原完整数学纯分支，保持严格case只读；缺连续包含不能用采样驻留补齐。"""
    stages = {}; tc = summary['capture_Tc']; first = summary['first_contact']
    try: stages['nmpc'] = full.verify_nmpc(case, data, summary, events, publications, states)
    except ERRORS as error: stages['nmpc'] = dict(status='UNRESOLVED', reason=str(error))
    if tc < 0:
        stages['capture'] = dict(status='NOT_REACHED', capture_pass=False)
    else:
        try:
            need(stages['nmpc']['status'] == 'PASS', 'STRICT_CAPTURE_NMPC_MATHEMATICS_UNRESOLVED')
            actual = state_at(states, tc); control = controls.get(round(tc, 9))
            need(control is not None, 'STRICT_CAPTURE_CONTROL_NOT_IN_ACTUAL_CHAIN')
            metrics = full.ref.evaluate(actual, control, control, vector(data['physical'], 33),
                vector(data['contact'], 5), data['motion'], tc-1000., False)
            passed = bool(metrics['path'].min() >= -1e-8 and metrics['terminal'].min() >= -1e-8 and
                          metrics['rho'][:, 2].min() >= 0 and metrics['rho'][:, 2].max() <= .01)
            stages['capture'] = dict(status='PASS' if passed else 'FAIL', capture_pass=passed,
                time=tc, actual_four_foot_gaps=metrics['rho'][:, 2].tolist(), original_capture_gap_ball_cap_m=.005)
        except ERRORS as error: stages['capture'] = dict(status='UNRESOLVED', capture_pass=False, reason=str(error))
    if first < 0:
        stages['first_contact'] = dict(status='NOT_REACHED', first_contact_window_pass=False)
        stages['continuous'] = dict(status='NOT_REACHED', continuous_dwell_pass=False)
        return stages
    stages['first_contact'] = dict(status='UNRESOLVED', first_contact_window_pass=False,
        recorded_numerical_first=first, original_window=[tc+.020, tc+.900] if tc >= 0 else None)
    try:
        need(tc >= 0, 'STRICT_FIRST_CONTACT_WITHOUT_CAPTURE')
        packet = full.continuous.packet_from_case(case, identity_value)
        proof = full.continuous.trajectory(packet)
        tail = full.dwell.tail_from_case(case, identity_value)
        composition = full.dwell.verify(packet, proof, tail)
        stages['continuous'] = dict(composition, status='PASS' if composition['continuous_dwell_pass'] else 'FAIL')
        if proof.get('full_model_trajectory_enclosure_proven') and len(proof.get('events', [])) == 1:
            interval = full.continuous.I.read(proof['events'][0]['time']); radius = full.F(tail['time_radius'])
            passed = interval.lo-radius >= full.F(tc+.020) and interval.hi+radius <= full.F(tc+.900)
            stages['first_contact'].update(status='PASS' if passed else 'FAIL', first_contact_window_pass=bool(passed))
    except ERRORS as error:
        stages['continuous'] = dict(status='UNRESOLVED', continuous_dwell_pass=False, reason=str(error))
    return stages


def evaluate(case):
    """只读同一case，完成必须由原始证据导出；正bool永不替代实际轨迹/时钟检查。"""
    case = Path(case).resolve(); started = time.monotonic(); stages = {}; timing = {}; manifest = None
    result = dict(schema='observed_static_strict_acceptance_v1', strict_timing_run_complete=False,
        static_realtime_gate_pass=None, static_realtime_gate_status='UNRESOLVED',
        offline_static_functional_pass=False, capture_pass=False, first_contact_window_pass=False,
        continuous_dwell_pass=False, capture_status='UNRESOLVED', first_contact_status='UNRESOLVED',
        continuous_dwell_status='UNRESOLVED', full_offline_goal_pass=False, source_gate_pass=False,
        qualified_adoption=False, qualified_command_adopted_count=0, strict_command_applied_count=0,
        diagnostic_command_applied_count=0, first_blocker=None, landing_success=None)
    try:
        manifest = full.case_identity(case); result['case_identity'] = manifest['case_identity']
        command, process, runner = [read(case/name) for name in ['command.json', 'process_result.json', 'runner_result.json']]
        data, summary = [read(case/(NAME+suffix)) for suffix in ['_contact_input.json', '_contact_summary.json']]
        result['first_blocker'] = runner.get('first_blocker'); result['original_stop'] = summary['stop']
        frames, costs, events = [list(records(case/name)) for name in
            ['source_frames.jsonl', 'source_timing.jsonl', NAME+'_events.jsonl']]
        stages['process'] = verify_process(case, command, process, runner, data); verify_initial(command, data)
        # 同一raw的原成本先保留；后续物理拒绝不得抹掉已经发生的慢帧。
        timing, gate = timings(case, events, costs, runner)
        result.update(static_realtime_gate_pass=gate['passed'], static_realtime_gate_status=gate['status'], realtime_gate=gate)
        starts = [e for e in events if e['kind'] == 'STRICT_START']; finishes = [e for e in events if e['kind'] == 'STRICT_FINISH']
        need(len(starts) == len(finishes) == 1 and events.index(starts[0]) < events.index(finishes[0]), 'STRICT_REAL_START_AND_FINISH_REQUIRED')
        initial, final = starts[0]['snapshot'], finishes[0]['snapshot']
        need(1000. <= starts[0]['start_wall_time'] <= final['wall_time'] <= finishes[0]['finish_wall_time'] and
             finishes[0]['finish_wall_time']-1000. <= (utc(process['finished_utc'])-utc(process['started_utc'])).total_seconds(),
             'STRICT_START_FINISH_REAL_WALL_INTERVAL')
        need(initial['time'] == 1000. and not initial['stopped'] and not initial['failure'], 'STRICT_START_STATE')
        close(initial['state'], data['initial'][:10], 0.); close(initial['omega'], data['initial'][10:], 0.)
        identity(initial, cache_at(data, [], 1000.)); clock(initial)
        model_end = min(1030., summary['capture_Tc']+1.) if summary['capture_Tc'] >= 0 else 1030.
        need(1000. < model_end <= 1030. and 1000. <= summary['end_time'] <= model_end,
             'STRICT_ORIGINAL_FIXED_MODEL_END_CHANGED')
        stages['physical'], states, controls, adoptions = replay(case, data, summary, events)
        stages['commits'], commit_lag = verify_commits(events, data, states, adoptions, model_end,
                                                     stages['physical']['failed_trial'])
        stages['sensor_binding'], frame_lag = verify_frames(case, frames, costs, data, states, adoptions, events,
                                                           stages['physical']['failed_trial'])
        snapshot_state(final, states, stages['physical']['failed_trial']); identity(final, cache_at(data, adoptions, final['time']))
        need(final['stopped'] is True and final['time'] == runner['model_time'] == summary['end_time'] and
             finishes[0]['reason'] == summary['stop'] == runner['stop'] and
             runner['first_blocker'] == runner['stop'] and
             runner['source_request_count'] == len(frames) and runner['strict_command_applied_count'] == len(adoptions) and
             runner['qualified_command_adopted_count'] == 0 and runner['diagnostic_command_applied_count'] == 0,
             'STRICT_FINAL_SEAL_OR_ACTUAL_COUNTS')
        failed = stages['physical']['failed_trial']
        if failed: need(final['failure'] == failed['reason'] == summary['stop'], 'STRICT_PHYSICAL_FAILURE_NOT_PRESERVED')
        stages['physical'].update(successful_prefix_mathematical_replay_pass=True, plant_failure=final['failure'])
        if final['failure']: stages['physical']['status'] = 'FAIL'
        need(final['time'] >= frames[-1]['physics_return_time'] and final['wall_time'] >= costs[-1]['complete_source_return_model_time'],
             'STRICT_FINISH_PRECEDES_ACTUAL_SOURCE_RETURN')
        lag = [clock(initial), clock(final)]+commit_lag+frame_lag
        timing['physics_lag_s'] = dict(count=len(lag), max=max(lag), mean=float(np.mean(lag)),
                                      threshold_s=None, scope='RECORDED_CURSOR_TO_OWN_WALL_SAMPLE')
        publications = {}
        if any(frame.get('ready') for frame in frames):
            try: publications, stages['source_math'] = full.verify_sources(case, data, frames)
            except ERRORS as error: stages['source_math'] = dict(status='UNRESOLVED', reason=str(error))
        else: stages['source_math'] = dict(status='NOT_REACHED', publications=0)
        tc, first = summary['capture_Tc'], summary['first_contact']
        result.update(capture_status='NOT_REACHED' if tc < 0 else 'UNRESOLVED',
            first_contact_status='NOT_REACHED' if first < 0 else 'UNRESOLVED',
            continuous_dwell_status='NOT_REACHED' if first < 0 else 'UNRESOLVED')
        if tc >= 0 or first >= 0:
            mathematics = reached_mathematics(case, manifest['case_identity'], data, summary,
                events, publications, states, controls)
            stages['reached_mathematics'] = mathematics
            result.update(capture_pass=mathematics['capture']['capture_pass'],
                first_contact_window_pass=mathematics['first_contact']['first_contact_window_pass'],
                continuous_dwell_pass=mathematics['continuous']['continuous_dwell_pass'],
                capture_status=mathematics['capture']['status'], first_contact_status=mathematics['first_contact']['status'],
                continuous_dwell_status=mathematics['continuous']['status'])
        need(full.case_identity(case) == manifest, 'STRICT_RAW_CASE_CHANGED_DURING_EVALUATION')
        need(full.sha(Path(command['argv'][0])) == command['binary_sha256'] and
             full.sha(Path(command['functional_acceptance_path'])) == command['functional_acceptance_sha256'],
             'STRICT_FROZEN_INPUT_CHANGED_DURING_EVALUATION')
        reference = stages['process']['functional_trajectory_proof_reference']
        admission.check_member({key:reference[key] for key in ['path', 'bytes', 'sha256']},
                               Path(command['functional_acceptance_path']).parent.resolve())
        result.update(strict_timing_run_complete=True, strict_command_applied_count=len(adoptions),
            static_realtime_gate_pass=gate['passed'], static_realtime_gate_status=gate['status'],
            strict_timing_status='COMPLETE_NATURALLY_SEALED_ACTUAL_TRACE', realtime_gate=gate)
    except ERRORS as error:
        stages['evidence'] = dict(status='FAIL', reason=str(error))
        result['strict_timing_status'] = 'INCOMPLETE_OR_UNVERIFIABLE'
        result['evaluation_blocker'] = str(error)
    result.update(stages=stages, timing=timing, raw_case_identity_manifest=manifest,
        reader_sha256=full.sha(Path(__file__)), independent_plant_sha256=full.sha(Path(full.ref.__file__)),
        independent_evaluation_wallclock_s=time.monotonic()-started)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--case', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    need(not args.output.exists(), 'NEW_EXCLUSIVE_STRICT_OUTPUT_REQUIRED')
    result = evaluate(args.case)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False); stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
    print(json.dumps({key:result[key] for key in ['strict_timing_run_complete',
        'static_realtime_gate_pass', 'first_blocker', 'full_offline_goal_pass']}))


if __name__ == '__main__':
    main()
