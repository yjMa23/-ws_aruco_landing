"""Replay shared synthetic inputs, adopted caches and actual steps without tested binaries."""
import argparse
import collections
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml

from importlib.util import module_from_spec, spec_from_file_location


def module(name, path):
    spec = spec_from_file_location(name, path)
    result = module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def close(a, b, budget=1e-10):
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    assert a.shape == b.shape and np.isfinite(a).all() and np.isfinite(b).all()
    error = float(np.max(np.abs(a-b)))
    assert error <= budget, (error, budget)
    return error


def read(path):
    return json.loads(path.read_text())


def records(path):
    with path.open() as f:
        for line in f:
            yield json.loads(line)


def statistics(values):
    if not values:
        return {'count': 0, 'mean': None, 'p95': None, 'p99': None, 'max': None, 'miss_50ms': 0}
    a = np.asarray(values)
    return {'count': len(a), 'mean': float(a.mean()), 'p95': float(np.quantile(a, .95)),
            'p99': float(np.quantile(a, .99)), 'max': float(a.max()), 'miss_50ms': int(np.sum(a > .05))}


def source_reference(cfg, times):
    """Vectorized analytic motion; times are relative to the original epoch, not packet age."""
    t = np.asarray(times); mode = cfg['motion']
    ah, wh, ph, ar, wr, pr, ap, wp, pp = cfg['heave_roll_pitch_amplitude_frequency_phase']
    velocity = np.array(cfg['translation_velocity_ned_mps']) if mode in (1, 4) else np.zeros(3)
    pos = np.array(cfg['origin_ned_m'])+t[:, None]*velocity
    vel = np.broadcast_to(velocity, pos.shape).copy()
    if mode in (2, 4):
        pos[:, 2] += ah*np.sin(wh*t+ph); vel[:, 2] += ah*wh*np.cos(wh*t+ph)
    r = ar*np.sin(wr*t+pr) if mode in (3, 4) else np.zeros_like(t)
    p = ap*np.sin(wp*t+pp) if mode in (3, 4) else np.zeros_like(t)
    dr = ar*wr*np.cos(wr*t+pr) if mode in (3, 4) else np.zeros_like(t)
    dp = ap*wp*np.cos(wp*t+pp) if mode in (3, 4) else np.zeros_like(t)
    cx, sx, cy, sy = np.cos(r/2), np.sin(r/2), np.cos(p/2), np.sin(p/2)
    q = np.column_stack((-sx*cy, cx*cy, -sx*sy, cx*sy))
    w, x, y, z = q.T
    omega = np.column_stack((dr*np.cos(p), dp, dr*np.sin(p)))
    rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                         [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                         [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])
    return np.column_stack((pos, vel, q, np.einsum('ijn,nj->ni', rotation, omega)))


def metric_reference(point, x, u, old, cfg, t, physical, saved):
    deck = point.synthetic_deck(cfg, t)
    path, terminal, data = point.nominal(np.r_[x, u, old, deck, physical])
    rho, inertial_relative, velocity, _, angle, _, ep, _, mass, _ = data
    rd, rb = point.rotate(deck[6:10]), point.rotate(x[6:10])
    error_rotation = rd.T@rb@np.diag([1., -1., -1.])
    vee = np.array([error_rotation[2, 1]-error_rotation[1, 2],
                    error_rotation[0, 2]-error_rotation[2, 0],
                    error_rotation[1, 0]-error_rotation[0, 1]])/2
    eR = vee*(angle/np.linalg.norm(vee)) if np.linalg.norm(vee) > 1e-14 else vee
    vn = velocity[-1, 2]; root = math.hypot(vn, physical[32])
    approach, separating = (root-vn)/2, (root+vn)/2
    # Tracking error uses the desired contact arm; impact speed uses the projected actual contact arm.
    expected = {'path': path, 'terminal': terminal, 'gap': rho[:4, 2],
                'normal': velocity[:4, 2], 'tangent': np.linalg.norm(velocity[:4, :2], axis=1),
                'ep': ep, 'ev': inertial_relative[-1]-np.cross(deck[10:13], physical[14:17]), 'eR': eR, 'ew': rd.T@rb@u[1:]-deck[10:13],
                'smooth': [(1+physical[31])*mass*approach, .5*mass*approach**2,
                           separating+physical[31]*approach]}
    return max(close(v, saved[k]) for k, v in expected.items())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--command-boundary', action='store_true')
    parser.add_argument('--slew-recovery', action='store_true')
    parser.add_argument('--general-opportunities', action='store_true')
    parser.add_argument('--prior-cases', type=Path)
    parser.add_argument('--frozen-confirmation', action='store_true')
    args = parser.parse_args(); assert not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    vertical = module('common_vertical_reference', tests/'contact_baseline_vertical_offline/test_vertical_task_reference.py')
    bridge = module('common_bridge_reference', tests/'contact_baseline_offline/test_baseline_bridge_reference.py')
    point = module('common_contact_reference', tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py')
    native = module('common_native_reference', tests/'contact_native_offline/test_native_float_reference.py')
    cases = args.build/('frozen_confirmation_cases' if args.frozen_confirmation else 'cases')
    parameters = read(args.build/'baseline/baseline/native/native_headers/native_default_parameters.json')['parameters']
    yaml_parameters = next(iter(yaml.safe_load((tests.parent/'config/px4_aruco_landing.yaml').read_text()).values()))['ros__parameters']
    for name in ('baseline/vertical_headers/frozen_vertical_profiles.json',
                 'baseline/baseline/baseline_headers/frozen_source_profiles.json'):
        assert all(yaml_parameters[k] == v for k, v in read(args.build/name)['source_parameters'].items())
    assert not yaml_parameters['descent.enabled'] and not yaml_parameters['final_descent.enabled']
    errors = dict(source=0., body_point=0., native_float=0., plant=0., metrics=0., command_reference=0.)
    sources = {}; physical = None; source_count = 0
    configurations = [vertical.configuration(i) for i in range(5)]
    infeasible = vertical.configuration(1); infeasible['translation_velocity_ned_mps'] = [25., 0., 0.]
    configurations.append(infeasible)
    # Fail closed on source clock/frame/data corruption; this check also tests the assertion itself.
    try:
        close([1000.], [1000.05])
    except AssertionError:
        pass
    else:
        raise AssertionError('clock corruption was accepted')
    for scene, cfg in enumerate(configurations):
        if args.frozen_confirmation and scene != 4: continue
        for tick in range(600):
            path = cases/f'common_scene_{scene}_tick_{tick}.json'; source = read(path)
            if args.prior_cases:
                assert path.read_bytes() == (args.prior_cases/path.name).read_bytes(), path.name
            assert source['scene'] == scene and source['cycle'] == tick and source['sequence'] == tick+1
            close(source['origin'], 1000.+.05*tick)
            rows = np.asarray(source['points']); assert rows.shape == (201, 19)
            close(rows[:, 0]-source['origin'], rows[:, 1]); close(rows[:, 1], np.arange(201)*.005)
            # Coarse nodes were generated on the original relative grid; subtracting their
            # encoded absolute clock loses precision at 25m/s. Dense nodes use absolute interpolation.
            times = rows[:, 0]-1000.
            times[::10] = .05*tick+np.arange(21)*.05
            errors['source'] = max(errors['source'], close(rows[:, 2:15], source_reference(cfg, times), 1e-12))
            close(rows[:, 15:], np.full((201, 4), .0001), 0.)
            if physical is None: physical = np.asarray(source['physical'])
            close(source['physical'], physical, 0.)
            sources[path.name] = hashlib.sha256(path.read_bytes()).hexdigest(); source_count += len(rows)
        print('SOURCE_VERIFIED', scene, 600, flush=True)
    assert physical[0] == 1.5 and physical[1] == 9.81 and len(physical) == 33
    methods = ['RULE', 'RELATIVE_MPC', 'PIRMPC', 'PROPOSED', 'A_UNCERTAINTY', 'A_CONTACT', 'A_PREDICTION', 'A_ATTITUDE']
    protocol = module('common_protocol_reference', tests/'contact_window_offline/test_window_protocol_reference.py')
    counts = collections.Counter(); episodes = []; all_periods = []; all_planning = []; all_solver = []; all_backend = []
    initial = np.r_[.04, -.025, -5., np.zeros(3), bridge.qm(
        np.array([math.cos(.005/2), math.sin(.005/2), 0, 0]),
        np.array([math.cos(-.007/2), 0, math.sin(-.007/2), 0]))]
    for scene, cfg in enumerate(configurations):
        if args.frozen_confirmation and scene != 4: continue
        for method, label in enumerate(methods):
            if args.frozen_confirmation and method != 6: continue
            name = f'method_{method}_scene_{scene}'; summary = read(cases/(name+'_summary.json'))
            assert summary['scene'] == scene and summary['method'] == method
            close(summary['initial'], initial, 1e-12)
            assert summary['actual_touchdown'] is False and summary['landing_success'] is None and summary['real_H_s'] == 0
            events = list(records(cases/(name+'_events.jsonl')))
            adopted = [e for e in events if e['kind'] == 'ADOPT']
            adoptions = {e['sequence']: e for e in adopted}; assert len(adoptions) == len(adopted)
            plans = [e for e in events if e['kind'] == 'PLAN']
            if args.general_opportunities:
                for plan in plans:
                    packet = read(cases/f"common_scene_{scene}_tick_{plan['cycle']}.json")
                    offered = np.asarray(packet['points'])[::10, 0][1:].tolist()
                    assert plan['offered_times'] == offered
            periods = [e for e in events if e['kind'] == 'CONTROL_PERIOD']
            assert len(plans) == summary['plans']
            previous = np.array([14.715, 0., 0., 0.]); last_time = 999.996
            for index, event in enumerate(adopted):
                assert event['sequence'] == index+2 and event['time'] >= last_time
                allowed = ('NATIVE_POSITION', 'TERMINAL', 'RECOVERY_GOVERNOR') if args.slew_recovery else ('NATIVE_POSITION', 'TERMINAL')
                assert event['producer'] in allowed if args.command_boundary else event['producer'] == 'NATIVE_POSITION'
                close(event['previous'], previous, 0.); previous = np.asarray(event['u']); last_time = event['time']
            native_adopted = [e for e in adopted if e['producer'] == 'NATIVE_POSITION']
            terminal_adopted = [e for e in adopted if e['producer'] == 'TERMINAL']
            recovery_adopted = [e for e in adopted if e['producer'] == 'RECOVERY_GOVERNOR']
            position_outputs = native_adopted+recovery_adopted
            if args.slew_recovery:
                assert summary['slew_recovery_enabled'] and len(recovery_adopted) == summary['recovery_commands']
            else:
                assert not recovery_adopted
            assert len(native_adopted) == summary['native_commands'] and len(terminal_adopted) == summary['terminal_commands']
            assert all(e['direct_plant_advances'] == 0 for e in plans)
            if not args.command_boundary:
                assert not terminal_adopted and all(e['new_command'] is None for e in plans)
                assert all(e['kind'] not in ('RECOVERY_REQUEST', 'POSITION_FEEDBACK', 'BODY_REQUEST_ACCEPTED') for e in events)
            else:
                assert summary['deferred_trace_export'] and summary['export_plant_advances'] == 0
                for e in terminal_adopted:
                    plan = next(p for p in plans if abs(p['time']-e['time']) < 1e-10)
                    assert plan['state'] == 1 and plan['owner'] == 5
                    close(plan['new_command'], e['u'], 0.)
                    accepted = next(p for p in events if p['kind'] == 'BODY_REQUEST_ACCEPTED')
                    assert not accepted['feedback_yet'] and accepted['time'] < e['time']
                recovery = [e for e in events if e['kind'] == 'RECOVERY_REQUEST']
                if recovery:
                    assert len(recovery) == 1
                    feedback = next(e for e in events if e['kind'] == 'POSITION_FEEDBACK')
                    assert feedback['confirmed'] and feedback['time'] > recovery[0]['time']
                    failure_time = recovery[0]['time']-.002
                    first_native = next((e for e in sorted(position_outputs, key=lambda e: e['time']) if e['time'] > recovery[0]['time']), None)
                    if first_native is not None: close(first_native['time'], failure_time+.020)
                    else:
                        assert summary['stop'] == 'COMPLETE_API_DEADLINE_REJECTED'
                        close(summary['end_time'], failure_time+.020)
                    assert not next(p for p in plans if abs(p['time']-failure_time) < 1e-10)['new_command']
                for anchor in (e for e in events if e['kind'] == 'ACTUAL_FRESH_POSITION_ANCHOR'):
                    actual = adoptions[anchor['adoption']]
                    assert actual['producer'] == 'NATIVE_POSITION'
                    close(actual['time'], anchor['cache_time'], 0.); close(anchor['time'], actual['time'], 0.)
            x = initial.copy(); time = 1000.; used = collections.Counter(); states = {round(time, 7): x.copy()}
            barriers = {1000.+.05*k for k in range(601)}
            barriers.update(e['time'] for e in events if e['kind'] in ('RECOVERY_REQUEST', 'POSITION_FEEDBACK'))
            segment_old = None; last_adoption = None; gap_steps = 0
            path_min = terminal_min = gap_min = math.inf; path_bad = terminal_bad = samples = 0
            recovery_path_bad = recovery_steps = 0; recovery_path_min = recovery_interval_min = math.inf
            extrema = {k: [-math.inf]*n for k, n in [('abs_normal', 4), ('tangent', 4), ('abs_ep', 3),
                ('abs_ev', 3), ('abs_eR', 3), ('abs_ew', 3), ('smooth', 3)]}
            for row in records(cases/(name+'_steps.jsonl')):
                close(row['a'], time); close(row['x'], x)
                event = adoptions[row['adoption']]
                close(row['cache_time'], event['time'], 0.); close(row['u'], event['u'], 0.)
                assert row['producer'] == event['producer'] and row['a'] >= event['time']
                assert row['kind'] in ('NORMAL_ZOH', 'AUTHORIZED_20MS_RECOVERY_GAP', 'INDEPENDENT_POSITION_RECOVERY')
                assert 0 < row['b']-row['a'] <= .005+1e-10
                # Slew constraints use the previous adopted cache only during its first execution segment.
                expected_old = event['previous'] if used[event['sequence']] == 0 else event['u']
                # The C++ advance() keeps old throughout the entire 50ms ZOH segment.
                if row['b'] <= event['time']+.05+1e-10:
                    expected_old = event['previous']
                if args.command_boundary:
                    if last_adoption != event['sequence']: segment_old = event['previous']
                    elif row['a'] in barriers: segment_old = event['u']
                    expected_old = segment_old; last_adoption = event['sequence']
                close(row['old'], expected_old, 0.)
                gap_steps += row['kind'] == 'AUTHORIZED_20MS_RECOVERY_GAP'
                y = bridge.step(x, np.asarray(row['u']), row['b']-row['a'])
                errors['plant'] = max(errors['plant'], close(y, row['next']))
                errors['metrics'] = max(errors['metrics'], metric_reference(point, np.asarray(row['next']),
                    np.asarray(row['u']), np.asarray(row['old']), cfg, row['b']-1000., physical, row['metrics']))
                m = row['metrics']; assert min(m['gap']) > 0
                if row['producer'] == 'RECOVERY_GOVERNOR':
                    recovery_steps += 1; recovery_path_bad += min(m['path']) < -1e-8
                    recovery_path_min = min(recovery_path_min, min(m['path']))
                    interval = protocol.interval(np.asarray(row['x']), np.asarray(row['next']), np.asarray(row['u']),
                        physical, cfg, row['a']-1000., row['b']-row['a'])
                    if 'geometry_interval' in row:
                        close(interval, row['geometry_interval']); assert min(interval) > 0.
                    recovery_interval_min = min(recovery_interval_min, float(min(interval)))
                path_min = min(path_min, min(m['path'])); terminal_min = min(terminal_min, min(m['terminal']))
                gap_min = min(gap_min, min(m['gap'])); path_bad += min(m['path']) < -1e-8; terminal_bad += min(m['terminal']) < -1e-8
                for key in extrema:
                    values = np.asarray(m[key[4:] if key.startswith('abs_') else key])
                    extrema[key] = np.maximum(extrema[key], np.abs(values) if key.startswith('abs_') else values).tolist()
                x = y; time = row['b']; used[event['sequence']] += 1; samples += 1
                states[round(time, 7)] = np.asarray(row['next'])
            close(x, summary['actual']); close(time, summary['end_time']); assert samples == summary['samples']
            close(previous, summary['last_control'], 0.)
            boundary = cases/(name+'_boundary_trial.json')
            if summary['stop'] == 'PRECONTACT_MODEL_LIMIT':
                trial = read(boundary); close(trial['a'], time); close(trial['x'], x)
                y = bridge.step(x, np.asarray(trial['u']), trial['b']-time)
                errors['plant'] = max(errors['plant'], close(y, trial['trial']))
                errors['metrics'] = max(errors['metrics'], metric_reference(point, np.asarray(trial['trial']),
                    np.asarray(trial['u']), np.asarray(trial['old']), cfg, trial['b']-1000., physical, trial['metrics']))
                assert min(trial['metrics']['gap']) <= 0; counts['uncommitted_boundary_trials'] += 1
            else: assert not boundary.exists()
            if summary['stop'] == 'BUDGET_EXPIRED': close(time, 1030.)
            if summary['stop'] == 'COMPLETE_API_DEADLINE_REJECTED':
                assert periods[-1]['elapsed'] > .05 or args.command_boundary and (
                    any(e['elapsed'] > .05 for e in plans) or any(e['kind'] == 'ADOPTION_DEADLINE_REJECTED' and e['elapsed'] > .05 for e in events))
            errors['metrics'] = max(errors['metrics'], metric_reference(point, np.asarray(summary['actual']),
                previous, previous, cfg, time-1000., physical, summary['metrics']))
            integral = np.zeros(3, dtype=np.float32); native_rows = list(csv.DictReader((cases/(name+'_native.csv')).open()))
            for row in native_rows:
                t = float(row['time']); state = states[round(t, 7)]
                event = next((e for e in position_outputs if abs(e['time']-t) < 1e-10), None)
                old = np.asarray(event['previous'] if event else adopted[-1]['u'])
                R = bridge.rotation(state[6:]); r = -physical[8:11]; w = old[1:]
                expected_body = [state[:3]+R@r, state[3:6]+R@np.cross(w, r),
                    [0., 0., physical[1]]-old[0]/physical[0]*R[:, 2]+R@np.cross(w, np.cross(w, r))]
                for expected, fields in zip(expected_body, ['px py pz', 'vx vy vz', 'ax ay az']):
                    errors['body_point'] = max(errors['body_point'], close(expected, bridge.vec(row, fields), 1e-12))
                close(state[6:], bridge.vec(row, 'qw qx qy qz'), 1e-12); assert float(row['scale']) == 29.43
                if int(row['reset']): integral[:] = 0
                expected = native.controller(row, integral, parameters)
                saved = [native.vec(row, fields) for fields in ['ovx ovy ovz', 'oax oay oaz', 'tx ty tz',
                    'dqw dqx dqy dqz', 'wx wy wz']]+[float(row['T']), np.float32(row['body_tz'])]
                if np.dot(expected[3], saved[3]) < 0: saved[3] = -saved[3]
                for a, b in zip(expected, saved):
                    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
                    assert np.array_equal(np.isnan(a), np.isnan(b)); mask = np.isfinite(a)
                    if mask.any(): errors['native_float'] = max(errors['native_float'], close(a[mask], b[mask], 5e-5))
                raw_control = np.r_[float(row['T']), bridge.vec(row, 'wx wy wz')]
                if event and event['producer'] == 'RECOVERY_GOVERNOR':
                    governor = next(e for e in events if e['kind'] == 'RECOVERY_CONTROL' and e['time'] == t)
                    assert governor['feedback_confirmed'] and 0 < governor['hold_s'] <= .05
                    close(governor['native_requested'], raw_control, 0.); close(governor['previous'], event['previous'], 0.)
                    delta = np.array([3., .15, .15, .15])*governor['hold_s']/.05
                    expected_control = np.minimum(np.maximum(raw_control, np.maximum([0., -1.5, -1.5, -1.5], old-delta)),
                        np.minimum([30., 1.5, 1.5, 1.5], old+delta))
                    close(expected_control, event['u'], 1e-12); close(governor['governed'], event['u'], 0.)
                    assert np.all(np.abs(np.asarray(event['u'])-old) <= delta+1e-12)
                elif event: close(raw_control, event['u'], 0.)
            assert len(native_rows)-len(position_outputs) in (0, 1)
            reference = initial[6:].copy(); reference_time = 1000.; reference_control = np.array([14.715, 0., 0., 0.])
            reference_producer = 'INITIAL_CACHE'; anchor_time = 999.996; anchor_reference = reference.copy()
            for event in events:
                if event['kind'] not in ('PLAN', 'ADOPT'): continue
                t = event['time']; assert t >= reference_time
                if reference_producer in ('TERMINAL', 'RECOVERY_GOVERNOR'):
                    reference = point.multiply(reference, point.axis_quaternion(reference_control[1:]*(t-reference_time)))
                    reference /= np.linalg.norm(reference)
                reference_time = t
                if event['kind'] == 'PLAN':
                    errors['command_reference'] = max(errors['command_reference'], close(reference, event['reference']))
                    close(event['ref_origin'], anchor_time, 0.)
                    continue
                if event['producer'] == 'NATIVE_POSITION':
                    native_row = next(r for r in native_rows if abs(float(r['time'])-t) < 1e-10)
                    reference = bridge.vec(native_row, 'dqw dqx dqy dqz'); reference /= np.linalg.norm(reference)
                else:
                    assert t-anchor_time <= .10 and np.all(np.abs(np.asarray(event['u'])[1:]) <= 3.)
                    assert 0 <= event['u'][0]/29.43 <= 1.
                    assert abs(event['u'][0]-event['previous'][0])/29.43 <= .2
                    assert np.all(np.abs(np.asarray(event['u'])[1:]-np.asarray(event['previous'])[1:]) <= .5)
                    angle = 2*math.acos(np.clip(abs(reference@anchor_reference), -1., 1.))
                    assert angle <= .25
                reference_producer = event['producer']; reference_control = np.asarray(event['u'])
                anchor_time = t; anchor_reference = reference.copy()
            solver_times = []; backend_times = []; raw_status = collections.Counter(); semantics = collections.Counter()
            witnesses = []
            for path in sorted(cases.glob(name+'_tick_*_request.json')):
                if '_accepted_' in path.name: continue
                req = read(path)['request']; result = read(path.with_name(path.name.replace('_request', '_result')))
                tick = int(path.name.split('_tick_')[1].split('_')[0]); source = read(cases/f'common_scene_{scene}_tick_{tick}.json')
                close(req['x0'], states[round(req['request_time_s'], 7)])
                close(req['physical33'], physical, 0.)
                if args.general_opportunities:
                    plan = next(p for p in plans if p['cycle'] == tick)
                    assert req['fixed_terminal_time_s'] in plan['offered_times']
                else: close(req['fixed_terminal_time_s'], 1014.65, 0.)
                assert req['known_synthetic'] and req['evidence'] == 'SYNTHETIC_DEVELOPMENT'
                assert req['epoch'] == req['expected_epoch'] == 20260923 and req['epoch_origin_s'] == 1000.
                close(req['source_time_s'], source['origin'], 0.); close(req['evaluation_time_s'], source['origin'], 0.)
                close(req['request_time_s'], source['origin'], 0.)
                times = np.asarray(req['input_node_times_s']); close(times+1000., np.asarray(source['points'])[::10, 0])
                expected = np.array([point.synthetic_deck(cfg, t) for t in times])
                errors['source'] = max(errors['source'], close(req['input_deck_nodes'], expected, 1e-12))
                assert req['variant'] == {5: 1, 6: 2, 7: 3}.get(method, 0)
                assert result['candidate'] is None  # Sanitized diagnostics are not an adopted candidate witness.
                solver_times.append(result['elapsed_s']); backend_times.append(result['backend_elapsed_s'])
                raw_status[str(result['raw'])] += 1; semantics[result['semantic']] += 1
                witnesses.append({'request': path.name, 'result': path.name.replace('_request', '_result'),
                    'raw': result['raw'], 'semantic': result['semantic'], 'adopted': False})
            qualified_states = 0
            for path in sorted(cases.glob(name+'_tick_*_accepted_request.json')):
                req = read(path)['request']; result = read(path.with_name(path.name.replace('_request', '_result')))
                n = req['active_steps']; candidate = result['candidate']; assert candidate is not None
                assert result['raw'] == 0 and result['semantic'] == 'VALIDATED_CANDIDATE' and result['kkt_max'] <= 1e-7
                assert len(candidate['u']) == n and len(candidate['z']) == n+1
                if not args.general_opportunities: close(req['fixed_terminal_time_s'], 1014.65, 0.)
                close(req['epoch_origin_s']+req['node_times_s'][-1], req['fixed_terminal_time_s'])
                plan = next(p for p in plans if abs(p['time']-req['request_time_s']) < 1e-10)
                if args.general_opportunities: close(plan['selected_time'], req['fixed_terminal_time_s'], 0.)
                close(candidate['u'][0], plan['new_command'], 0.)
                y = np.asarray(req['x0']); close(y, candidate['z'][0][:10])
                for node, control in enumerate(candidate['u']):
                    y = protocol.basis.exact(y, np.asarray(control), physical, req['node_times_s'][node+1]-req['node_times_s'][node])
                    close(y, candidate['z'][node+1][:10], 1e-8); qualified_states += 1
            # 迟到terminal采用会直接退出；同周期只计一次，不能漏掉独立拒绝计时。
            timed_periods = {e['time']: e['elapsed'] for e in periods}
            for event in events:
                if event['kind'] == 'ADOPTION_DEADLINE_REJECTED':
                    assert event['elapsed'] > .05
                    t = event['period_time']
                    timed_periods[t] = max(timed_periods.get(t, 0.), event['elapsed'])
            period_times = list(timed_periods.values()); planning_times = [e['elapsed'] for e in plans]
            all_periods += period_times; all_planning += planning_times; all_solver += solver_times; all_backend += backend_times
            counts.update(actual_steps=samples, generated_native_commands=len(native_rows), adopted_native_commands=len(native_adopted),
                physically_consumed_adoptions=len(used), adopted_but_unexecuted=len(adopted)-len(used),
                generated_but_unadopted=len(native_rows)-len(position_outputs), terminal_adoptions=len(terminal_adopted), planning_calls=len(plans),
                recovery_adoptions=len(recovery_adopted), recovery_steps=recovery_steps, recovery_path_violating_samples=recovery_path_bad,
                recovery_gap_steps=gap_steps, qualified_candidate_state_checks=qualified_states,
                solver_request_records=len(witnesses), path_violating_samples=path_bad, terminal_rejecting_samples=terminal_bad)
            episodes.append({'scene': scene, 'method': label, 'duration_s': time-1000., 'end_time': time, 'stop': summary['stop'],
                'actual_steps': samples, 'generated_native_commands': len(native_rows), 'adopted_native_commands': len(native_adopted),
                'recovery_adoptions': len(recovery_adopted), 'recovery_steps': recovery_steps,
                'recovery_path_violating_samples': recovery_path_bad, 'recovery_min_path': recovery_path_min if recovery_steps else None,
                'recovery_geometry_interval_min': recovery_interval_min if recovery_steps else None,
                'physically_consumed_adoptions': len(used), 'terminal_adoptions': len(terminal_adopted), 'planning_calls': len(plans),
                'actual_touchdown': False, 'landing_success': None, 'false_safe_rate': None,
                'original_mpc_call_failures': None, 'original_mpc_status_logging_available': False,
                'precontact_path_violating_samples': path_bad, 'terminal_rejecting_samples': terminal_bad,
                'min_path': path_min, 'min_terminal': terminal_min, 'min_actual_foot_gap_m': gap_min,
                'max_actual_metrics': extrema, 'actual_final_precontact': summary['metrics'],
                'legacy_wait_periods': sum(e['legacy_before'] == 1 for e in periods),
                'legacy_recover_periods': sum(e['legacy_before'] == 6 for e in periods),
                'new_task_wait_plans': sum(e['state'] == 0 for e in plans), 'recovery_gap_steps': gap_steps,
                'supplied_opportunity': None if args.general_opportunities else [1014.60, 1014.65],
                'opportunity_source': 'all_trusted_coarse_endpoints' if args.general_opportunities else 'fixed_band',
                'opportunity_committed': any(e['state'] == 1 for e in plans),
                'post_task_export_s': summary.get('post_task_export_s'),
                'state_transitions': [e for e in periods if e['legacy_before'] != e['legacy_after']],
                'raw_status': dict(raw_status), 'solver_semantics': dict(semantics), 'request_witnesses': witnesses,
                'complete_period_s': statistics(period_times), 'window_api_s': statistics(planning_times),
                'solver_api_s': statistics(solver_times), 'backend_s': statistics(backend_times)})
            print(name, summary['stop'], samples, 'INDEPENDENT_REPLAY_PASS', flush=True)
    expected_episodes, expected_sources = (1, 600) if args.frozen_confirmation else (48, 3600)
    assert len(episodes) == expected_episodes and len(sources) == expected_sources and source_count == 201*expected_sources
    result = {'pass': True, 'meaning': 'INDEPENDENT_TRACE_INTEGRITY_ONLY; controller outcome failures retained',
        'scope': 'SHARED_SYNTHETIC_VISUAL_POST_HANDOVER_PRECONTACT; not end-to-end final qualification',
        'episodes': episodes, 'counts': dict(counts), 'outcomes': dict(collections.Counter(e['stop'] for e in episodes)),
        'max_reference_errors': errors, 'source_files': len(sources), 'source_points': source_count,
        'source_sha256': sources, 'complete_period_s': statistics(all_periods), 'window_api_s': statistics(all_planning),
        'solver_api_s': statistics(all_solver), 'backend_s': statistics(all_backend),
        'complete_period_includes_snapshot_serialization_and_file_io': not args.command_boundary, 'wcet_qualified': False,
        'actual_touchdown': False, 'landing_success_rate': None, 'false_safe_rate': None,
        'rebound_or_settling_measured': False, 'recovery_executed_in_these_48': counts['recovery_gap_steps'] > 0,
        'command_boundary': args.command_boundary, 'prior_shared_source_byte_identity': args.prior_cases is not None,
        'slew_recovery': args.slew_recovery,
        'general_opportunities': args.general_opportunities,
        'impact_only_ablation_completed': False, 'runtime': False, 'formal': False, 'real_H_s': 0,
        'joint_qualification': 'EMPTY', 'goal_achieved': False}
    with args.output.open('x') as f:
        json.dump(result, f, indent=2); f.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k not in ('episodes', 'source_sha256')}, indent=2))


if __name__ == '__main__':
    main()
