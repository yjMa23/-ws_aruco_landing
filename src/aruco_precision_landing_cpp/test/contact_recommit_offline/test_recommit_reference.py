"""Independent actual recovery/recommit replay; imports only independent mathematical references."""
import argparse
import collections
import csv
import hashlib
import json
import math
from pathlib import Path
import traceback
from decimal import Decimal, localcontext

import numpy as np
from importlib.util import module_from_spec, spec_from_file_location


def module(name, path):
    spec = spec_from_file_location(name, path)
    value = module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


def replay(args):
    case_pairs = [(1, scene) for scene in range(5)]+[(mode, 0) for mode in range(2, 6)]
    selected = getattr(args, 'only_case', None)
    if selected is not None:
        assert tuple(selected) in case_pairs, 'only-case must select one of the original nine recovery cases'
        case_pairs = [tuple(selected)]
    bounded_from_start = getattr(args, 'bounded_search_from_start', False)
    if bounded_from_start:
        assert 'CONTACT_COMMON_BOUNDED_SEARCH:BOOL=ON' in (args.build/'CMakeCache.txt').read_text(), 'bounded search requires the actual ON build cache'
    tests = Path(__file__).resolve().parents[1]
    common = module('recommit_common_math', tests/'contact_common_mission_offline/test_common_mission_reference.py')
    vertical = module('recommit_vertical', tests/'contact_baseline_vertical_offline/test_vertical_task_reference.py')
    bridge = module('recommit_bridge', tests/'contact_baseline_offline/test_baseline_bridge_reference.py')
    point = module('recommit_point', tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py')
    native = module('recommit_native', tests/'contact_native_offline/test_native_float_reference.py')
    protocol = module('recommit_protocol', tests/'contact_window_offline/test_window_protocol_reference.py')
    approach = module('recommit_approach', tests/'contact_approach_offline/test_contact_approach_reference.py')
    close, read = common.close, common.read
    forensic_records = []
    def records(path):
        for number, line in enumerate(path.open(), 1):
            if '"trusted_horizon":.025,' in line and args.forensic_old_fault_json:
                forensic_records.append({'file':path.name, 'line':number, 'original_sha256':hashlib.sha256(line.encode()).hexdigest(), 'parse_only_repair':'JSON number .025 -> 0.025; original file unchanged'})
                line = line.replace('"trusted_horizon":.025,', '"trusted_horizon":0.025,')
            yield json.loads(line)
    cases = args.build/'recommit_cases'
    parameters = read(args.build/'baseline/baseline/native/native_headers/native_default_parameters.json')['parameters']
    configurations = [vertical.configuration(i) for i in range(5)]
    errors = dict(source=0., plant=0., metrics=0., body=0., native=0., reference=0., candidate=0., prefix=0., prefix_bounds=0.)
    sources = {}
    for scene, cfg in enumerate(configurations):
        if scene not in {pair[1] for pair in case_pairs}:
            continue
        for tick in range(600):
            path = cases/f'common_scene_{scene}_tick_{tick}.json'
            assert path.read_bytes() == (args.prior_cases/path.name).read_bytes()
            source = read(path); rows = np.asarray(source['points'])
            assert rows.shape == (201, 19) and source['sequence'] == tick+1
            close(source['origin'], 1000.+.05*tick, 0.)
            times = rows[:, 0]-1000.; times[::10] = .05*tick+np.arange(21)*.05
            errors['source'] = max(errors['source'], close(rows[:, 2:15], common.source_reference(cfg, times), 1e-12))
            close(rows[:, 15:], np.full((201, 4), .0001), 0.)
            sources[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
        print('SOURCE_VERIFIED', scene, 600, flush=True)
    initial = np.r_[.04, -.025, -5., np.zeros(3), bridge.qm(
        np.array([math.cos(.005/2), math.sin(.005/2), 0, 0]),
        np.array([math.cos(-.007/2), 0, math.sin(-.007/2), 0]))]
    counts = collections.Counter(); episodes = []; violations = []; all_periods = []; all_solver = []; all_backend = []; all_plan = []
    for mode, scene in case_pairs:
        name = f'recommit_{mode}_method_3_scene_{scene}'
        s = read(cases/(name+'_summary.json')); events = list(records(cases/(name+'_events.jsonl')))
        cfg = configurations[scene]; physical = np.asarray(read(cases/f'common_scene_{scene}_tick_0.json')['physical'])
        assert len(physical) == 33 and s['actual_touchdown'] is False and s['landing_success'] is None and s['real_H_s'] == 0
        close(s['initial'], initial, 1e-12)
        adopted = [e for e in events if e['kind'] == 'ADOPT']; adoptions = {e['sequence']: e for e in adopted}
        assert len(adopted) == len(adoptions)
        previous = np.array([14.715, 0., 0., 0.]); last_time = 999.996
        for k, e in enumerate(adopted):
            assert e['sequence'] == k+2 and e['time'] >= last_time
            close(e['previous'], previous, 0.); previous = np.asarray(e['u']); last_time = e['time']
        plans = [e for e in events if e['kind'] == 'PLAN']
        locks = [e for e in events if e['kind'] == 'COMMIT_LOCK']
        starts = [e for e in events if e['kind'] == 'RECOVERY_BEGIN']
        acks = [e for e in events if e['kind'] == 'RECOVERY_ACK']
        position = [e for e in adopted if e['producer'] != 'TERMINAL']
        terminal = [e for e in adopted if e['producer'] == 'TERMINAL']
        receipts = [e for e in events if e['kind'] == 'RECEIPT']
        dispatches = [e for e in events if e['kind'] == 'DISPATCH']
        assert len(plans) == s['plans'] and len(terminal) == s['terminal_commands']
        assert len(acks) == s['recovery_acks'] and len(starts) == s['recovery_episodes']
        assert [e['Tc'] for e in locks] == s['committed_times']
        for p in plans:
            assert p['direct_plant_advances'] == 0
            packet = read(cases/f"common_scene_{scene}_tick_{p['cycle']}.json")
            endpoints = np.asarray(packet['points'])[::10, 0][1:].tolist()
            if mode == 2 and p['recovery_acks']:
                assert p['offered_times'] == []
                fault = next(e for e in events if e['kind'] == 'NO_OPPORTUNITY_FAULT' and e['time'] == p['time'])
                assert fault['trusted_horizon'] == .025 and len(fault['endpoints']) == 20
                close([e['time'] for e in fault['endpoints']], endpoints, 0.)
                assert all(e['reason'] == 'outside explicit .025s trusted horizon' and e['time']-p['time'] > .025 for e in fault['endpoints'])
            else: assert p['offered_times'] == endpoints
            if p['state'] == 1:
                lock = next(e for e in locks if e['generation'] == p['generation'])
                close(p['selected_time'], lock['Tc'], 0.)
        accounting = [e for e in events if e['kind'] == 'SEARCH_ACCOUNTING']
        if accounting:
            assert len(accounting) == len(plans)
            previous_offered = []; offset = 0
            for plan, record in zip(plans, accounting):
                assert record['time'] == plan['time'] and len(record['endpoints']) == 20
                bounded = bounded_from_start or plan['recovery_acks']
                assert record['budget'] == (2 if bounded else 0) and record['offset'] == (offset if bounded else 0)
                assert record['expired_previous'] == [t for t in previous_offered if t <= plan['time']]
                tried = set(record['attempted_times']);assert len(tried) == plan['attempts']
                for path in cases.glob(name+f'_tick_{plan["cycle"]}_attempt_*_request.json'):
                    assert read(path)['request']['fixed_terminal_time_s'] in tried
                assert len(tried) <= 2 if record['budget'] else True
                for item in record['endpoints']:
                    expected = 'NO_TRUSTED_HORIZON' if item['time'] not in plan['offered_times'] else 'TRIED' if item['time'] in tried else 'UNTRIED'
                    assert item['classification'] == expected
                # API attempts may include necessary reachability exclusions without backend records.
                if plan['attempts'] and bounded:
                    last = record['attempted_times'][-1]
                    offset = (list(reversed([e['time'] for e in record['endpoints']])).index(last)+1)%20
                previous_offered = plan['offered_times']
        for e in terminal:
            p = next(p for p in plans if p['time'] == e['time'])
            receipt = next((r for r in receipts if r['time'] == e['time']), None)
            if receipt:
                assert receipt['state'] == 1 and receipt['owner'] == 5 and receipt['direct_plant_advances'] == 0
                close(receipt['new_command'], e['u'], 0.)
            else:
                assert p['state'] == 1 and p['owner'] == 5
                close(p['new_command'], e['u'], 0.)
            lock = next(l for l in locks if l['generation'] == p['generation'])
            assert lock['time'] < e['time'] < lock['Tc']
            requests = [r for r in events if r['kind'] == 'BODY_REQUEST_ACCEPTED' and lock['time'] <= r['time'] < e['time']]
            assert requests and not requests[0]['feedback_yet']
        for k, start in enumerate(starts):
            assert start['episode'] == k+1
            gap = next(e for e in events if e['kind'] == 'RECOVERY_REQUEST' and abs(e['time']-start['time']-.002) < 1e-10)
            feedback = next(e for e in events if e['kind'] == 'POSITION_FEEDBACK' and abs(e['time']-start['time']-.010) < 1e-10)
            assert feedback['confirmed'] == (mode != 3)
            outputs = [e for e in position if start['time'] < e['time'] <= start['time']+.020+1e-10]
            if mode == 3: assert not outputs
            else: assert outputs and abs(outputs[0]['time']-start['time']-.020) < 1e-10
            if k < len(locks): assert start['generation'] > locks[k]['generation']
        x = initial.copy(); time = 1000.; states = {round(time, 7): x.copy()}; used = collections.Counter()
        barriers = {1000.+.05*k for k in range(601)} | {e['time'] for e in events if e['kind'] in ('RECOVERY_REQUEST', 'POSITION_FEEDBACK')}
        segment_old = None; last_adoption = None; min_path = min_recovery = min_interval = math.inf
        path_bad = recovery_bad = terminal_bad = samples = 0
        for row in records(cases/(name+'_steps.jsonl')):
            close(row['a'], time); close(row['x'], x)
            e = adoptions[row['adoption']]
            close(row['u'], e['u'], 0.); close(row['cache_time'], e['time'], 0.)
            assert row['producer'] == e['producer'] and row['a'] >= e['time'] and 0 < row['b']-row['a'] <= .005+1e-10
            if last_adoption != e['sequence']: segment_old = e['previous']
            elif row['a'] in barriers: segment_old = e['u']
            close(row['old'], segment_old, 0.); last_adoption = e['sequence']
            x = bridge.step(x, np.asarray(row['u']), row['b']-row['a'])
            errors['plant'] = max(errors['plant'], close(x, row['next']))
            errors['metrics'] = max(errors['metrics'], common.metric_reference(point, x, np.asarray(row['u']), np.asarray(row['old']), cfg, row['b']-1000., physical, row['metrics']))
            m = row['metrics']; assert min(m['gap']) > 0
            min_path = min(min_path, min(m['path'])); path_bad += min(m['path']) < -1e-8
            if row['producer'] in ('TERMINAL', 'RECOVERY_GOVERNOR'):
                assert min(m['path']) >= -1e-8
            if row.get('pending_dispatch'):
                assert min(m['path']) >= -1e-8
            if row['producer'] == 'RECOVERY_GOVERNOR':
                interval = protocol.interval(np.asarray(row['x']), x, np.asarray(row['u']), physical, cfg, row['a']-1000., row['b']-row['a'])
                close(interval, row['geometry_interval']); assert min(interval) > 0
                min_interval = min(min_interval, min(interval)); min_recovery = min(min_recovery, min(m['path']))
                recovery_bad += min(m['path']) < -1e-8
            if any(abs(row['b']-t) < 1e-10 for t in s['capture_end_times']):
                terminal_bad += min(m['terminal']) < -1e-8
                assert min(m['terminal']) >= -1e-8
            time = row['b']; states[round(time, 7)] = np.asarray(row['next']); used[e['sequence']] += 1; samples += 1
        close(x, s['actual']); close(time, s['end_time']); close(previous, s['last_control'], 0.); assert samples == s['samples']
        errors['metrics'] = max(errors['metrics'], common.metric_reference(point, x, previous, previous, cfg, time-1000., physical, s['metrics']))
        for dispatch in dispatches:
            tc, ta = dispatch['time'], dispatch['Ta']; assert abs(ta-tc-.05) < 1e-10
            assert dispatch['source_sequence'] == int(round((tc-1000)/.05))+1
            assert len(dispatch['cells']) == 10 and min(dispatch['prefix_path']) > 0
            active_cache = [a for a in adopted if a['time'] <= tc][-1]
            assert active_cache['sequence'] == dispatch['adoption'] and active_cache['time'] == dispatch['cache_time']
            assert not any(tc < a['time'] < ta for a in adopted)
            y = states[round(tc, 7)].copy(); held = np.asarray(active_cache['u']); ball = np.full(4, .0001); lower = []
            def envelope(state, radius, t):
                deck = point.synthetic_deck(cfg, t-1000.)
                deck_ball = np.array([.0001, .0001, .0001, .0001+2*math.sin(.0001/2)*np.linalg.norm(deck[10:13])])
                return np.r_[state, held, held, deck, physical, radius, deck_ball, .001, .001, .0001, 0., 5., 20., 3., 4., 5., 2., 3., 1.]
            now = tc
            for cell in dispatch['cells']:
                close(cell['a'], now); dt = cell['b']-cell['a']; left = envelope(y, ball, now)
                y = approach.rk4(y, held, physical, dt)
                errors['prefix'] = max(errors['prefix'], close(y, cell['x']))
                actual_ball = np.asarray(cell['ball'])
                with localcontext() as ctx:
                    ctx.prec = 90; d = lambda a:Decimal.from_float(float(a)); h = d(dt)
                    theta = min(d(math.pi), d(ball[2])+d(.0001)*h+d(1e-10))
                    acc = d(.001)/d(physical[0])+(abs(d(held[0]))+d(.001))/d(physical[0])*min(Decimal(2), d(actual_ball[2]))
                    required = [d(ball[0])+d(ball[1])*h+acc*h*h/2+d(1e-10), d(ball[1])+acc*h+d(1e-10), theta, d(.0001)]
                    assert all(d(actual_ball[j]) >= required[j] for j in range(4))
                    assert max(float(d(actual_ball[j])-required[j]) for j in range(4)) < 1e-12
                right = envelope(y, actual_ball, cell['b'])
                lp, rp = point.reference(left), point.reference(right)
                h, curvature = approach.decimal_curvature(left, right, {'left':{'use':[0,0,cell['a']]}, 'right':{'use':[0,0,cell['b']]}})
                h = float(h); curvature = np.asarray([float(c) for c in curvature]); margin = np.minimum(lp[1:40], rp[1:40])
                margin[:20] -= np.repeat(curvature*h*h/8, 5)/np.tile([.2, physical[29], physical[29], physical[30], physical[30]], 4)
                angle = min(math.pi, max(lp[92], rp[92])+(left[84]+left[88])*h/2)
                margin[36] = min(margin[36], 1-(angle/(2*math.pi/3))**2);margin[37] = min(margin[37], .75);margin[38] = min(margin[38], 1.25)
                margin -= approach.numeric_budget(margin);lower.append(margin)
                ball = actual_ball; now = cell['b']
            close(now, ta);close(y, dispatch['predicted']);close(ball, dispatch['future_ball'], 0.)
            errors['prefix_bounds'] = max(errors['prefix_bounds'], close(np.min(lower, axis=0), dispatch['prefix_path']))
            terminal_bounds = point.reference(envelope(y, ball, ta))[40:82];terminal_bounds -= approach.numeric_budget(terminal_bounds)
            errors['prefix_bounds'] = max(errors['prefix_bounds'], close(terminal_bounds, dispatch['prefix_terminal']))
            receipt = next(r for r in receipts if r['creation_time'] == tc)
            close(receipt['time'], ta, 0.);close(receipt['x'], states[round(ta, 7)])
            assert receipt['source_sequence'] == dispatch['source_sequence'] and receipt['generation'] == dispatch['generation']
            actual = np.asarray(receipt['x']); turn = point.multiply(y[6:]*[1,-1,-1,-1], actual[6:])
            assert np.linalg.norm(actual[:3]-y[:3])+.0001 <= ball[0] and np.linalg.norm(actual[3:6]-y[3:6])+.0001 <= ball[1]
            assert 2*math.atan2(np.linalg.norm(turn[1:]), abs(turn[0]))+.0001 <= ball[2]
            close(receipt['cache'], held, 0.)
        integral = np.zeros(3, dtype=np.float32); native_rows = list(csv.DictReader((cases/(name+'_native.csv')).open()))
        for row in native_rows:
            t = float(row['time']); state = states[round(t, 7)]
            e = next((e for e in position if abs(e['time']-t) < 1e-10), None)
            old = np.asarray(e['previous'] if e else adopted[-1]['u'])
            R = bridge.rotation(state[6:]); arm = -physical[8:11]
            body = [state[:3]+R@arm, state[3:6]+R@np.cross(old[1:], arm),
                    [0., 0., physical[1]]-old[0]/physical[0]*R[:, 2]+R@np.cross(old[1:], np.cross(old[1:], arm))]
            for expected, fields in zip(body, ['px py pz', 'vx vy vz', 'ax ay az']):
                errors['body'] = max(errors['body'], close(expected, bridge.vec(row, fields), 1e-12))
            close(state[6:], bridge.vec(row, 'qw qx qy qz'), 1e-12)
            if int(row['reset']):
                assert any(abs(t-start['time']-.020) < 1e-10 for start in starts)
                integral[:] = 0
            expected = native.controller(row, integral, parameters)
            saved = [native.vec(row, fields) for fields in ['ovx ovy ovz', 'oax oay oaz', 'tx ty tz', 'dqw dqx dqy dqz', 'wx wy wz']]+[float(row['T']), np.float32(row['body_tz'])]
            if np.dot(expected[3], saved[3]) < 0: saved[3] = -saved[3]
            for a, b in zip(expected, saved):
                a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
                assert np.array_equal(np.isnan(a), np.isnan(b)); mask = np.isfinite(a)
                if mask.any(): errors['native'] = max(errors['native'], close(a[mask], b[mask], 5e-5))
            raw = np.r_[float(row['T']), bridge.vec(row, 'wx wy wz')]
            if e and e['producer'] == 'RECOVERY_GOVERNOR':
                g = next(g for g in events if g['kind'] == 'RECOVERY_CONTROL' and g['time'] == t)
                assert g['feedback_confirmed'] and 0 < g['hold_s'] <= .05
                close(g['native_requested'], raw, 0.); delta = np.array([3., .15, .15, .15])*g['hold_s']/.05
                governed = np.clip(raw, np.maximum([0., -1.5, -1.5, -1.5], old-delta), np.minimum([30., 1.5, 1.5, 1.5], old+delta))
                close(governed, e['u'], 1e-12); close(g['governed'], e['u'], 0.)
            elif e: close(raw, e['u'], 0.)
        assert len(native_rows)-len(position) in (0, 1)
        reference = initial[6:].copy(); reference_time = 1000.; reference_control = np.array([14.715, 0., 0., 0.]); producer = 'INITIAL_CACHE'; ref_origin = 999.996
        pending_reference = False
        for e in events:
            if e['kind'] not in ('PLAN', 'ADOPT', 'RECOVERY_ACK', 'DISPATCH', 'RECEIPT'): continue
            t = e['time']; assert t >= reference_time
            if producer in ('TERMINAL', 'RECOVERY_GOVERNOR') or pending_reference:
                reference = point.multiply(reference, point.axis_quaternion(reference_control[1:]*(t-reference_time))); reference /= np.linalg.norm(reference)
            reference_time = t
            if e['kind'] == 'DISPATCH': pending_reference = True;continue
            if e['kind'] == 'RECEIPT':
                errors['reference'] = max(errors['reference'], close(reference, e['reference']));pending_reference=False;continue
            if e['kind'] in ('PLAN', 'RECOVERY_ACK'):
                errors['reference'] = max(errors['reference'], close(reference, e['reference']))
                if e['kind'] == 'PLAN': close(e['ref_origin'], ref_origin, 0.)
                else:
                    state = states[round(t, 7)]; close(e['x'], state)
                    assert e['state'] == 0 and e['owner'] == 1 and e['recovery_z']-state[2] >= .05 and state[5] < 0
                    active = [a for a in adopted if a['time'] <= t][-1]; close(e['cache'], active['u'], 0.); assert e['adoption'] == active['sequence']
                    start = starts[e['episode']-1]; assert 0 < t-start['time'] < .8 and e['generation'] == start['generation']
                continue
            if e['producer'] == 'NATIVE_POSITION':
                row = next(r for r in native_rows if abs(float(r['time'])-t) < 1e-10)
                reference = bridge.vec(row, 'dqw dqx dqy dqz'); reference /= np.linalg.norm(reference)
            producer = e['producer']; reference_control = np.asarray(e['u']); ref_origin = t
        solver = []; backend = []; statuses = collections.Counter(); candidate_states = 0
        for path in sorted(cases.glob(name+'_tick_*_request.json')):
            req = read(path)['request']
            if '_outer_' in path.name:
                close(req['x0'], states[round(req['request_time_s'], 7)]);continue
            result = read(path.with_name(path.name.replace('_request', '_result')))
            tick = int(path.name.split('_tick_')[1].split('_')[0]); packet = read(cases/f'common_scene_{scene}_tick_{tick}.json')
            offset = req.get('initial_node_index', 0)
            close(req['physical33'], physical, 0.);close(req['source_time_s'], packet['origin'], 0.)
            if offset:
                assert offset == 1;close(req['request_time_s'], packet['origin']+.05)
                predicted = states[round(packet['origin'], 7)].copy()
                source_times = np.asarray(packet['points'])[:11, 0]
                for left, right in zip(source_times, source_times[1:]): predicted = approach.rk4(predicted, np.asarray(req['previous_control']), physical, right-left)
                errors['prefix'] = max(errors['prefix'], close(predicted, req['x0']))
                outer = read(cases/(name+f'_tick_{tick}_outer_request.json'))['request']
                close(outer['x0'], states[round(packet['origin'], 7)]);close(outer['previous_control'], req['previous_control'], 0.)
                assert outer.get('input_deck_nodes', outer['deck_nodes']) == req['input_deck_nodes']
                assert outer.get('input_node_times_s', outer['node_times_s']) == req['input_node_times_s']
            else:
                close(req['x0'], states[round(req['request_time_s'], 7)]);close(req['request_time_s'], packet['origin'], 0.)
            assert req['known_synthetic'] and req['epoch'] == req['expected_epoch'] == 20260923 and req['variant'] == 0
            if '_accepted_' not in path.name and '_pending_' not in path.name:
                close(result['attempts'][0]['initial']['z'][0][:10], req['x0']);close(result['attempts'][0]['initial']['z'][0][10:14], req['previous_control'], 0.)
                assert result['candidate'] is None; solver.append(result['elapsed_s']); backend.append(result['backend_elapsed_s']); statuses[str(result['raw'])] += 1; continue
            assert result['raw'] == 0 and result['semantic'] == 'VALIDATED_CANDIDATE' and result['kkt_max'] <= 1e-7
            cand = result['candidate']; n = req['active_steps']; assert len(cand['u']) == n and len(cand['z']) == n+1
            plan = next(p for p in plans if p['time'] == packet['origin']); close(req['fixed_terminal_time_s'], plan['selected_time'], 0.)
            if '_accepted_' in path.name:
                accepted = next(r for r in receipts if r['creation_cycle'] == tick) if offset else plan
                close(cand['u'][0], accepted['new_command'], 0.)
            y = np.asarray(req['x0']); close(y, cand['z'][0][:10])
            for j, control in enumerate(cand['u']):
                z = np.asarray(cand['z'][j]); u = np.asarray(control); d = np.asarray(req['deck_nodes'][j])
                path_margin, _, _ = point.nominal(np.r_[z[:10], u, z[10:14], d, physical]); assert min(path_margin) >= -1e-8
                y = protocol.basis.exact(y, u, physical, req['node_times_s'][j+1]-req['node_times_s'][j])
                errors['candidate'] = max(errors['candidate'], close(y, cand['z'][j+1][:10], 1e-8)); candidate_states += 1
            z = np.asarray(cand['z'][-1]); _, term, _ = point.nominal(np.r_[z[:10], z[10:14], z[10:14], req['deck_nodes'][-1], physical]); assert min(term) >= -1e-8
        timed = {e['time']: e['elapsed'] for e in events if e['kind'] == 'CONTROL_PERIOD'}
        for e in events:
            if e['kind'] == 'ADOPTION_DEADLINE_REJECTED': timed[e['period_time']] = max(timed.get(e['period_time'], 0.), e['elapsed'])
        periods = list(timed.values()); all_periods += periods; all_solver += solver; all_backend += backend; all_plan += [p['elapsed'] for p in plans]
        expected_stop = {1:'TWO_CAPTURES_RECOVERED_NO_TOUCHDOWN', 2:'NO_SECOND_OPPORTUNITY_RECOVERED', 3:'MISSING_FEEDBACK_ABORT', 4:'RECOVERY_TIMEOUT_ABORT', 5:'MANUAL_AFTER_ACK_ABORT'}[mode]
        if s['stop'] != expected_stop: violations.append(f'{name}: {s["stop"]} != {expected_stop}')
        if mode == 1:
            if len(locks) != 2 or len(acks) != 2 or s['capture_end_times'] != s['committed_times']: violations.append(name+': second capture/recovery incomplete')
            if len(locks) == 2:
                assert locks[1]['Tc'] > locks[0]['Tc'] and locks[1]['generation'] > locks[0]['generation'] and locks[1]['time'] > acks[0]['time']
        if mode == 2 and len(acks) == 2:
            empty = [p for p in plans if p['recovery_acks']]; assert not any(p['new_command'] for p in empty)
            assert starts[-1]['time']-acks[0]['time'] >= .5 and len(locks) == 1
        if mode == 3:
            timeout = next(e for e in events if e['kind'] == 'SOFTWARE_TIMEOUT'); close(time, starts[0]['time']+.020)
            assert timeout['physical_time'] == time and timeout['time']-starts[0]['time'] >= .8 and timeout['direct_plant_advances'] == 0
        if mode == 4: assert time-starts[0]['time'] >= .8 and not acks
        if mode == 5: assert len(acks) == 1 and time == acks[0]['time']
        counts.update(actual_steps=samples, terminal_adoptions=len(terminal), recovery_adoptions=sum(e['producer']=='RECOVERY_GOVERNOR' for e in adopted), recovery_acks=len(acks), candidate_states=candidate_states, actual_dispatches=len(dispatches), actual_receipts=len(receipts), normal_path_violations=path_bad, recovery_path_violations=recovery_bad, terminal_at_T_violations=terminal_bad)
        episodes.append(dict(name=name, mode=mode, scene=scene, stop=s['stop'], expected_stop=expected_stop, end_time=time, actual_steps=samples, Tc=s['committed_times'], capture_end_times=s['capture_end_times'], recovery_acks=len(acks), normal_path_violations=path_bad, recovery_min_path=min_recovery if math.isfinite(min_recovery) else None, recovery_interval_min=min_interval if math.isfinite(min_interval) else None, raw_status=dict(statuses), complete_period_s=common.statistics(periods), solver_s=common.statistics(solver), backend_s=common.statistics(backend)))
        print(name, s['stop'], samples, 'MATH_REPLAY_PASS', flush=True)
    return dict(pass_=not violations, selected_cases=case_pairs, complete_nine_case_suite=len(case_pairs) == 9, bounded_search_from_start=bounded_from_start, protocol_violations=violations, forensic_json_repaired_records=forensic_records, episodes=episodes, counts=dict(counts), max_errors=errors, source_sha256=sources, complete_period_s=common.statistics(all_periods), solver_s=common.statistics(all_solver), backend_s=common.statistics(all_backend), window_s=common.statistics(all_plan), actual_touchdown=False, landing_success=None, real_H_s=0, wcet_qualified=False, goal_achieved=False)


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--build', type=Path, required=True); parser.add_argument('--prior-cases', type=Path, required=True); parser.add_argument('--output', type=Path, required=True); parser.add_argument('--forensic-old-fault-json', action='store_true')
    parser.add_argument('--bounded-search-from-start', action='store_true')
    parser.add_argument('--only-case', nargs=2, type=int, metavar=('MODE', 'SCENE'))
    args = parser.parse_args(); assert not args.output.exists()
    try: result = replay(args); result['pass'] = result.pop('pass_')
    except Exception:
        result = {'pass':False, 'exception':traceback.format_exc(), 'goal_achieved':False}
    with args.output.open('x') as f: json.dump(result, f, indent=2); f.write('\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('episodes','source_sha256')}, indent=2), flush=True)
    raise SystemExit(0 if result['pass'] else 1)


if __name__ == '__main__':
    main()
