"""Independent multi-opportunity clock/cache/plant/native/source checks; no tested binary calls."""
import argparse
import csv
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import numpy as np


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def read(path):
    return json.loads(path.read_text())


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def emit_fixture():
    parser = argparse.ArgumentParser();parser.add_argument('--emit-fixture', action='store_true')
    parser.add_argument('--frozen', type=Path, required=True);parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args();data = []
    for scene in range(5):
        values = [scene]
        for cycle in (21, 22):
            stem = args.frozen/f'scene_{scene}_mode_0_tick_{cycle}'
            original = read(Path(str(stem)+'_attempt_0_request.json'))['request']
            result = read(Path(str(stem)+'_future_0_result.json'))
            assert original['fixed_terminal_time_s'] == 1001.9 and original['request_time_s'] == 1000+.05*cycle
            assert result['raw'] == (0 if cycle == 21 else 4)
            values += [original['request_sequence'], *original['x0'], *original['previous_control']]
        data.append(values)
    args.output.write_text('#include <array>\nstatic constexpr std::array<std::array<double,31>,5> frozen_opportunities{{\n'+
                           ',\n'.join('{{'+','.join(repr(float(v)) for v in row)+'}}' for row in data)+'\n}};\n')
    req = read(args.frozen/'scene_2_mode_0_tick_29_attempt_0_request.json')['request']
    failed = read(args.frozen/'scene_2_mode_0_tick_29_future_0_result.json')
    assert failed['raw'] == 2 and req['request_time_s'] == 1001.45 and req['fixed_terminal_time_s'] == 1001.9
    values = [2, req['request_sequence'], *req['x0'], *req['previous_control']]
    with args.output.open('a') as f:f.write('static constexpr std::array<double,16> frozen_heave_refinement{{'+','.join(repr(float(v)) for v in values)+'}};\n')


def audit(cases, scene, mode, protocol, native, parameters, configuration):
    name = f'scene_{scene}_mode_{mode}'
    summary = read(cases/f'{name}_summary.json')
    events = rows(cases/f'{name}_events.jsonl')
    trace = rows(cases/f'{name}_steps.jsonl')
    close, point, basis = protocol.close, protocol.point, protocol.basis
    cfg, physical = configuration(scene), np.array(summary['physical'])
    assert summary['scene'] == scene and summary['mode'] == mode
    assert not summary['runtime_qualified'] and summary['real_H_s'] == 0
    assert not summary['actual_touchdown'] and summary['landing_success'] is None and summary['failed_direct_advances'] == 0
    adopted = [e for e in events if e['kind'] == 'ADOPT']
    plans = [e for e in events if e['kind'] == 'PLAN']
    receipts = [e for e in events if e['kind'] == 'RECEIPT']
    failure = next(e for e in receipts if e['fault'])
    assert failure['time'] == 1000.2 and failure['Tc'] == 1000.15 and failure['state'] == 2
    assert failure['source_sequence'] == failure['expected_source_sequence']+1
    assert failure['new_command'] is None and failure['generation'] > failure['generation_before']
    assert all(e['direct_plant_advances'] == 0 for e in receipts)
    find = lambda kind: next(e for e in events if e['kind'] == kind)
    assert find('POSITION_REQUEST')['time'] == 1000.202 and not find('POSITION_REQUEST')['confirmed']
    assert find('GAP_END_BEFORE_NATIVE_ADOPTION')['time'] == 1000.22
    if mode != 3:
        assert find('POSITION_FEEDBACK')['time'] == 1000.21 and find('POSITION_FEEDBACK')['confirmed']
        assert find('ACTUAL_RECOVERY_ACK')['state'] == 0
        assert 1000.2 < summary['recovery_end'] <= summary['ack_time'] < 1001
        recovered = next(r['next'] for r in trace if abs(r['b']-summary['recovery_end']) < 1e-12)
        assert summary['failure_state'][2]-recovered[2] >= .05 and recovered[5] < 0
    else:
        assert not any(e['kind'] in ('POSITION_FEEDBACK', 'ACTUAL_RECOVERY_ACK', 'NATIVE_COMPUTE') for e in events)
        assert summary['end_time'] == 1000.22 and summary['state'] == 3 and summary['native_commands'] == 0
        assert find('SOFTWARE_TIMEOUT')['physical_time'] == 1000.22
    x = np.array(summary['initial']); now = 1000.; error = pm = gm = 0.
    pm = gm = math.inf; gap = 0.; contact = 0
    for row in trace:
        error = max(error, close(row['a'], now), close(row['x'], x))
        u, old = np.array(row['u']), np.array(row['old']);dt = row['b']-row['a']
        assert 0 < dt <= .005+1e-12
        active = [e for e in adopted if e['time'] <= row['a']]
        if active:
            used = active[-1]
            assert row['cache_sequence'] == used['sequence'] and row['cache_time'] == used['time'] and row['producer'] == used['producer']
            close(u, used['u'], 0)
        else:
            assert row['cache_sequence'] == 1 and row['cache_time'] == 999.996 and row['producer'] == 'APPROACH'
        y = basis.rk4(x, u, physical, dt)
        error = max(error, close(y, row['next']), close(basis.exact(x, u, physical, dt), row['next']))
        path, terminal, data = point.nominal(np.r_[x, u, old, point.synthetic_deck(cfg, now-1000), physical])
        interval = protocol.interval(x, y, u, physical, cfg, now-1000, dt)
        error = max(error, close(path, row['path']), close(terminal, row['terminal']), close(interval, row['geometry']), close(data[0][:4, 2], row['gap']))
        assert path.min() >= -1e-8 and interval.min() > 0
        pm, gm = min(pm, float(path.min())), min(gm, float(interval.min()))
        contact += int(min(row['gap']) <= 0)
        if row['kind'] == 'AUTHORIZED_RECOVERY_GAP':
            assert 1000.2 <= now < 1000.22 and row['cache_time'] == 1000.15 and row['producer'] == 'TERMINAL'
            gap += dt
        if row['kind'] in ('POSITIVE_PENDING_OLD_CACHE', 'QUALIFIED_TAIL'):
            plan = next(e for e in plans if e['retained_until'] is not None and e['time'] <= now < e['retained_until'])
            assert plan['state'] == 1 and plan['retained_until'] >= row['b']-1e-10
            assert plan['dispatch'] == (row['kind'] == 'POSITIVE_PENDING_OLD_CACHE')
        x, now = y, row['b']
    close(gap, .02, 1e-12);close(now, summary['end_time']);close(x, summary['actual_state'])
    close(pm, summary['path_min']);close(gm, summary['geometry_min']);assert len(trace) == summary['samples'] and contact == 0
    assert [e['sequence'] for e in adopted] == list(range(2, 2+len(adopted)))
    nrows = list(csv.DictReader((cases/f'{name}_native.csv').open()))
    native_adopts = [e for e in adopted if e['producer'] == 'NATIVE_POSITION']
    assert len(nrows) == len(native_adopts) == summary['native_commands']
    integral = np.zeros(3, dtype=np.float32);native_error = point_error = 0.
    for d, used in zip(nrows, native_adopts):
        row = next(r for r in trace if r['a'] == used['time'])
        state, old = np.array(row['x']), np.array(used['previous'])
        rotation, arm, rate = point.rotate(state[6:]), -physical[8:11], old[1:]
        wanted = [state[:3]+rotation@arm, state[3:6]+rotation@np.cross(rate, arm),
                  np.array([0, 0, physical[1]])-old[0]/physical[0]*rotation[:, 2]+rotation@np.cross(rate, np.cross(rate, arm))]
        actual = [np.array([float(d[k]) for k in keys.split()]) for keys in ['px py pz', 'vx vy vz', 'ax ay az']]
        point_error = max(point_error, *(close(a, b, 1e-12) for a, b in zip(wanted, actual)))
        close(state[6:], [float(d[k]) for k in ['qw', 'qx', 'qy', 'qz']])
        assert float(d['scale']) == 29.43 and [float(d[k]) for k in ['spx', 'spy', 'spz']] == [0, 0, float(np.float32(-.38))]
        expected = native.controller(d, integral, parameters)
        actual = [native.vec(d, keys) for keys in ['ovx ovy ovz', 'oax oay oaz', 'tx ty tz', 'dqw dqx dqy dqz', 'wx wy wz']]+[float(d['T']), np.float32(d['body_tz'])]
        if np.dot(expected[3], actual[3]) < 0:actual[3] = -actual[3]
        for a, b in zip(expected, actual):
            a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
            assert np.array_equal(np.isnan(a), np.isnan(b));mask = np.isfinite(a)
            if np.any(mask):native_error = max(native_error, close(a[mask], b[mask], 5e-5))
        close(used['u'], [float(d['T']), *[float(d[k]) for k in ['wx', 'wy', 'wz']]], 0)
    sequence = 0;prepared_by_time = {};requests = 0;planning_times = []
    for plan in plans:
        k, tc = plan['cycle'], plan['time'];assert tc == 1000+.05*k;planning_times.append(plan['wall_s'])
        assert all(t > tc for t in plan['offered'])
        stem = cases/f'{name}_tick_{k}';packet = read(Path(str(stem)+'_source.json'));points = np.array(packet['points'])
        assert packet['origin'] == tc and packet['sequence'] == k+1 and points.shape == (201, 19) and not packet['tail_ood']
        assert np.array_equal(points[:, 15:], np.full((201, 4), .0001))
        for v in points:
            d = point.synthetic_deck(cfg, v[0]-1000)
            error = max(error, close(v[2:12], d[:10]), close(v[12:15], point.rotate(d[6:10])@d[10:13]))
        if mode == 1 and tc >= summary['ack_time']:assert not plan['offered']
        for j, attempt in enumerate(plan['attempts']):
            assert attempt['sequence'] > sequence;sequence = attempt['sequence']
            original = read(Path(str(stem)+f'_attempt_{j}_request.json'))['request']
            assert original['source_time_s'] == original['request_time_s'] == tc and original['known_synthetic']
            close(original['x0'], plan['x'], 0);close(original['previous_control'], plan['cache'], 0)
            reqfile = Path(str(stem)+f'_future_{j}_request.json')
            if not reqfile.exists():continue
            requests += 1;req = read(reqfile)['request'];result = read(Path(str(stem)+f'_future_{j}_result.json'))
            assert req['source_time_s'] == req['evaluation_time_s'] == tc
            assert req['request_time_s'] == req['epoch_origin_s']+req['input_node_times_s'][1] == 1000+.05*(k+1)
            assert req['initial_node_index'] == 1 and req['request_sequence'] == attempt['sequence'] and req['fixed_terminal_time_s'] == attempt['T']
            assert len(req['input_deck_nodes']) == len(req['input_node_times_s']) == 21
            close(req['physical33'], physical, 0);close(req['previous_control'], plan['cache'], 0)
            predicted = np.array(plan['x']);u = np.array(plan['cache'])
            for cell in range(10):predicted = basis.rk4(predicted, u, physical, .005)
            error = max(error, close(predicted, req['x0']))
            for rel, node in zip(req['input_node_times_s'], req['input_deck_nodes']):
                error = max(error, close(node, point.synthetic_deck(cfg, rel)))
            if result['candidate'] is not None:
                assert result['raw'] == 0 and result['kkt_max'] <= 1e-7 and result['semantic'] == 'VALIDATED_CANDIDATE'
                candidate = result['candidate']
                for n, u in enumerate(candidate['u']):
                    z, u = np.array(candidate['z'][n]), np.array(u)
                    path, _, _ = point.nominal(np.r_[z[:10], u, z[10:], req['deck_nodes'][n], physical]);assert path.min() >= -1e-8
                    dt = req['node_times_s'][n+1]-req['node_times_s'][n]
                    close(basis.rk4(z[:10], u, physical, dt), candidate['z'][n+1][:10], 1e-8)
                z = np.array(candidate['z'][-1]);terminal = point.nominal(np.r_[z[:10], z[10:], z[10:], req['deck_nodes'][-1], physical])[1]
                assert terminal.min() >= -1e-8
            for attempt_data in result['attempts']:
                if attempt_data['initialization_mode'] == 'FIXED_STEP_SAME_REQUEST_VALIDATED_PRIMAL_COLD_DUAL':
                    assert all(stat[-1] == 1 for stat in attempt_data['statistics'][1:])
        if plan['dispatch']:
            req = read(Path(str(stem)+'_pending_request.json'))['request'];result = read(Path(str(stem)+'_pending_result.json'))
            prepared = read(Path(str(stem)+'_prepared.json'))
            assert min(prepared['prefix_path']) > 0 and min(prepared['path']) > 0 and min(prepared['terminal']) > 0
            prepared_by_time[tc] = (req, result, prepared)
    terminal_receipts = [e for e in receipts if e['new_command'] is not None]
    assert len(terminal_receipts) == summary['adoptions']
    for receipt in receipts:
        req, result, prepared = prepared_by_time[receipt['Tc']]
        assert receipt['time'] == req['request_time_s'] and receipt['T'] == req['fixed_terminal_time_s']
        if receipt['fault'] or receipt['manual']:
            assert receipt['new_command'] is None and receipt['state'] in (2, 3)
            assert not any(e['producer'] == 'TERMINAL' and e['time'] == receipt['time'] for e in adopted)
            continue
        assert receipt['source_sequence'] == receipt['expected_source_sequence']
        assert receipt['new_command'] == result['candidate']['u'][0]
        actual, predicted = np.array(receipt['x']), np.array(req['x0'])
        relative = point.multiply(actual[6:], np.r_[predicted[6], -predicted[7:]])
        discrepancy = np.array([np.linalg.norm(actual[:3]-predicted[:3]), np.linalg.norm(actual[3:6]-predicted[3:6]),
                                2*math.atan2(np.linalg.norm(relative[1:]), abs(relative[0])), 0])
        assert np.all(discrepancy+receipt['observed_ball'] <= np.array(prepared['ball'])+1e-10)
    post = [e for e in plans if summary['ack_time'] is not None and e['time'] > summary['ack_time']]
    if mode == 0:
        assert summary['T'] in (1001.9, 1001.95) and summary['end_time'] == summary['T'] and summary['tail'] == 1 and summary['state'] == 2
        assert summary['recommitted'] > 0 and all(e['T'] == summary['T'] for e in post if e['state'] == 1)
        assert post[0]['time'] >= 1000.95
        assert all(not e['dispatch'] for e in post if e['T'] is not None and e['T'] <= e['time']+.05)
    elif mode == 1:
        assert summary['T'] is None and summary['recommitted'] == 0 and summary['state'] == 2
        assert .5 <= summary['end_time']-summary['ack_time'] <= .55
    elif mode == 2:
        assert summary['end_time'] == 1001.2 and summary['state'] == 3 and receipts[-1]['manual']
    u = np.array(trace[-1]['u']);path, terminal, data = point.nominal(np.r_[x, u, u, point.synthetic_deck(cfg, now-1000), physical])
    error = max(error, close(path, summary['final_path']), close(terminal, summary['final_terminal']))
    if mode == 0:assert terminal.min() >= -1e-8
    rho, _, velocity, _, angle, angular, ep, _, mass, _ = data
    vn = velocity[-1, 2];approach = (math.hypot(vn, physical[32])-vn)/2;separate = (math.hypot(vn, physical[32])+vn)/2
    return {'scene': scene, 'mode': mode, 'duration_s': summary['duration_s'], 'samples': len(trace), 'adoptions': len(terminal_receipts),
            'recommitted': summary['recommitted'], 'native_commands': len(nrows), 'recovery_end': summary['recovery_end'], 'ack_time': summary['ack_time'], 'T': summary['T'],
            'path_min': pm, 'geometry_min_m': gm, 'terminal_min': float(terminal.min()), 'max_independent_error': error,
            'max_point_error': point_error, 'max_native_float_error': native_error, 'requests': requests,
            'actual_precontact': {'ep_m': ep.tolist(), 'ev_mps': velocity[-1].tolist(), 'eR_rad': float(angle), 'ew_radps': float(angular),
                'foot_gaps_m': rho[:4, 2].tolist(), 'normal_speed_mps': velocity[:4, 2].tolist(), 'tangential_speed_mps': np.linalg.norm(velocity[:4, :2], axis=1).tolist(),
                'smooth_impulse_ns': float((1+physical[31])*mass*approach), 'smooth_energy_j': float(.5*mass*approach**2), 'smooth_separation_mps': float(separate+physical[31]*approach)},
            'planning_wall_s': planning_times, 'receipt_wall_s': [e['wall_s'] for e in receipts], 'path_violations': 0, 'actual_touchdown': False, 'landing_success': None}


def main():
    parser = argparse.ArgumentParser();parser.add_argument('--build', type=Path, required=True);parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--frozen', type=Path, required=True)
    args = parser.parse_args();tests = Path(__file__).resolve().parents[1]
    protocol = module('opportunity_protocol', tests/'contact_window_offline/test_window_protocol_reference.py')
    native = module('opportunity_native', tests/'contact_native_offline/test_native_float_reference.py')
    scenes = module('opportunity_scenes', tests/'contact_recovery_scenes_offline/test_recovery_scenes_reference.py')
    parameters = read(args.build/'recovery/native/native_headers/native_default_parameters.json')['parameters']
    rejected = read(args.build/'cases/current_endpoint_rejected.json')
    assert rejected == {'state': 2, 'commands': 0, 'direct_plant_advances': 0}
    heave = read(args.build/'cases/frozen_heave_refinement_request.json')['request']
    assert heave == read(args.frozen/'scene_2_mode_0_tick_29_future_0_request.json')['request']
    heave_result = read(args.build/'cases/frozen_heave_refinement_result.json')
    assert heave_result['raw'] == 0 and heave_result['candidate'] is not None and heave_result['kkt_max'] <= 1e-7
    for scene in range(5):
        cases = args.build/'cases';req = read(cases/f'frozen_adjacent_{scene}_request.json')['request']
        frozen = read(args.frozen/f'scene_{scene}_mode_0_tick_22_future_0_request.json')['request'];assert req == frozen
        result = read(cases/f'frozen_adjacent_{scene}_result.json');donor = read(cases/f'frozen_donor_{scene}_result.json')
        initial = result['attempts'][0]['initial'];assert result['raw'] == 0 and result['attempts'][0]['initialization_mode'] == 'RESIZED_SHIFTED_PRIMAL'
        assert initial['u'][:req['active_steps']] == donor['candidate']['u'][1:]
        assert all(v == 0 for row in initial['pi']+initial['lam'] for v in row)
        x = np.array(req['x0']);previous = np.array(req['previous_control'])
        for k in range(req['active_steps']):
            protocol.close(initial['z'][k], np.r_[x, previous])
            previous = np.array(initial['u'][k]);x = protocol.basis.rk4(x, previous, np.array(req['physical33']), .05)
        protocol.close(initial['z'][req['active_steps']], np.r_[x, previous])
        reset_req = read(cases/f'frozen_reset_{scene}_request.json')['request'];assert reset_req == frozen
        reset = read(cases/f'frozen_reset_{scene}_result.json');assert reset['raw'] == 4 and reset['candidate'] is None and not reset['warm_start_accepted']
    episodes, errors = [], []
    for scene, mode in [(i, 0) for i in range(5)]+[(0, m) for m in (1, 2, 3)]:
        try:episodes.append(audit(args.build/'cases', scene, mode, protocol, native, parameters, scenes.configuration))
        except (AssertionError, OSError, KeyError, StopIteration) as error:errors.append({'scene': scene, 'mode': mode, 'error': repr(error)})
    times = [t for e in episodes for t in e['planning_wall_s']]
    positive = [e for e in episodes if e['mode'] == 0]
    output = {'pass': not errors and len(episodes) == 8, 'scope': 'KNOWN_SYNTHETIC_DELAYED_MULTI_OPPORTUNITY_PRECONTACT', 'errors': errors, 'episodes': episodes,
              'positive_samples': sum(e['samples'] for e in positive), 'positive_adoptions': sum(e['adoptions'] for e in positive),
              'planning_wall': {'count': len(times), 'max_s': max(times, default=0), 'p95_s': float(np.percentile(times, 95)) if times else None, '50ms_misses': sum(t > .05 for t in times)},
              'actual_touchdown': False, 'landing_success': None, 'real_H_s': 0, 'runtime_qualified': False, 'wcet_qualified': False, 'goal_achieved': False,
              'source_files': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((args.build/'cases').glob('*')) if p.is_file()}}
    with args.output.open('x') as f:json.dump(output, f, indent=2);f.write('\n')
    print(json.dumps({k: v for k, v in output.items() if k not in ('episodes', 'source_files')}));assert output['pass'], errors


if __name__ == '__main__':
    import sys
    if '--emit-fixture' in sys.argv:emit_fixture()
    else:main()
