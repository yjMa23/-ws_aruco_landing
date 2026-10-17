"""Independent five-scene actual execution and recovery lineage; no native library calls."""
import argparse
import csv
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


def close(a, b, budget=1e-10):
    error = float(np.max(np.abs(np.asarray(a)-np.asarray(b))))
    assert error <= budget, (error, budget)
    return error


def configuration(scene):
    degree = math.pi/180
    velocity = [[0, 0, 0], [.15, -.05, 0], [0, 0, 0], [0, 0, 0], [.1, -.03, 0]][scene]
    channels = [[0]*9, [0]*9, [.015, .6, .2, 0, 0, 0, 0, 0, 0],
                [0, 0, 0, 2*degree, .5, .1, 1.5*math.pi/180, .4, -.2],
                [.01, .5, .15, 1.5*math.pi/180, .45, .1, degree, .35, -.15]][scene]
    return {'motion': scene, 'origin_ned_m': [0, 0, 0],
            'translation_velocity_ned_mps': velocity, 'heave_roll_pitch_amplitude_frequency_phase': channels}


def audit(path, scene, parameters, protocol, native):
    s = read(path/'summary.json')
    cfg = configuration(scene)
    assert s['scene'] == scene and s['deck_config'] == [scene, [0, 0, 0], cfg['translation_velocity_ned_mps'], cfg['heave_roll_pitch_amplitude_frequency_phase']]
    assert s['gap_modeled'] and not s['runtime'] and s['real_H_s'] == 0 and not s['actual_touchdown'] and s['landing_success'] is None
    p = np.asarray(s['physical']);point, basis = protocol.point, protocol.basis
    events, task, trace = rows(path/'events.jsonl'), rows(path/'task.jsonl'), rows(path/'trajectory.jsonl')
    adoption = [v for v in events if v['kind'] == 'ADOPT']
    failure = next(v for v in task if v['cycle'] == 4)
    assert failure['state'] == 2 and failure['command'] is None and not failure['evidence']
    assert failure['generation'] > failure['generation_before']
    event = lambda kind: next(v for v in events if v['kind'] == kind)
    assert event('SOURCE_FAILURE_NO_DIRECT_ADVANCE')['time'] == 1000.2
    assert event('POSITION_REQUEST')['time'] == 1000.202 and not event('POSITION_REQUEST')['confirmed']
    assert event('POSITION_FEEDBACK')['time'] == 1000.21 and event('POSITION_FEEDBACK')['confirmed']
    first_native = next(v for v in adoption if v['producer'] == 'NATIVE_POSITION')
    assert first_native['time'] == 1000.22
    x = np.array(s['initial']);now = 1000.;pm = im = math.inf;error = point_error = native_error = 0.;violations = contact = 0;gap = 0
    for row in trace:
        error = max(error, close(row['time'], now), close(row['x'], x))
        u, previous, dt = np.array(row['u']), np.array(row['previous']), row['dt']
        assert 0 < dt <= .005+1e-14
        active = [v for v in adoption if v['time'] <= row['time']]
        if active:
            used = active[-1]
            assert row['producer'] == used['producer'] and row['adoption_time'] == used['time']
            close(u, used['u'])
        else:
            assert row['producer'] == 'APPROACH' and row['adoption_time'] == 1000
        deck = point.synthetic_deck(cfg, row['time']-1000)
        path_margin, terminal, data = point.nominal(np.r_[x, u, previous, deck, p])
        y = basis.rk4(x, u, p, dt)
        bounds = protocol.interval(x, y, u, p, cfg, row['time']-1000, dt)
        error = max(error, close(path_margin, row['path']), close(terminal, row['terminal']),
                    close(data[0][:4, 2], row['gap']), close(bounds, row['interval']),
                    close(y, row['next']), close(y, basis.exact(x, u, p, dt)))
        pm = min(pm, float(path_margin.min()));im = min(im, float(bounds.min()))
        violations += int(path_margin.min() < -1e-8);contact += int(np.min(row['gap']) <= 0)
        if row['kind'] == 'GAP_HELD_ADOPTED_TERMINAL':
            assert 1000.2 <= row['time'] < 1000.22 and row['adoption_time'] == 1000.15 and row['producer'] == 'TERMINAL'
            close(u, s['failure_control']);gap += dt
        x = y;now = row['time']+dt
    close(gap, .02, 1e-12);close(x, s['final']);close(now, s['end_time'])
    close(pm, s['path_min']);close(im, s['interval_min'])
    assert len(trace) == s['steps'] and s['failed_direct_advances'] == 0
    native_rows = list(csv.DictReader((path/'native.csv').open()))
    native_adoptions = [v for v in adoption if v['producer'] == 'NATIVE_POSITION']
    assert len(native_rows) == len(native_adoptions) == s['native_commands']
    integral = np.zeros(3, dtype=np.float32)
    for d, used in zip(native_rows, native_adoptions):
        row = next(v for v in trace if v['time'] == used['time'])
        state, old = np.array(row['x']), np.array(used['previous'])
        rotation, arm, rate = point.rotate(state[6:]), -p[8:11], old[1:]
        expected_point = [state[:3]+rotation@arm, state[3:6]+rotation@np.cross(rate, arm),
                          np.array([0, 0, p[1]])-old[0]/p[0]*rotation[:, 2]+rotation@np.cross(rate, np.cross(rate, arm))]
        actual_point = [np.array([float(d[k]) for k in keys.split()]) for keys in ['px py pz', 'vx vy vz', 'ax ay az']]
        point_error = max(point_error, *(close(a, b, 1e-12) for a, b in zip(expected_point, actual_point)))
        close(state[6:], [float(d[k]) for k in ['qw', 'qx', 'qy', 'qz']])
        assert float(d['scale']) == 29.43 and [float(d[k]) for k in ['spx', 'spy', 'spz']] == [0, 0, float(np.float32(-.38))]
        expected = native.controller(d, integral, parameters)
        actual = [native.vec(d, keys) for keys in ['ovx ovy ovz', 'oax oay oaz', 'tx ty tz', 'dqw dqx dqy dqz', 'wx wy wz']]+[float(d['T']), np.float32(d['body_tz'])]
        if np.dot(expected[3], actual[3]) < 0:actual[3] = -actual[3]
        for a, b in zip(expected, actual):
            a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
            assert np.array_equal(np.isnan(a), np.isnan(b))
            mask = np.isfinite(a)
            if np.any(mask):native_error = max(native_error, close(a[mask], b[mask], 5e-5))
        close(used['u'], [float(d['T']), *[float(d[k]) for k in ['wx', 'wy', 'wz']]])
    sequence = commands = 0;times = []
    for call in task:
        assert call['time'] == call['input_time'] == 1000+.05*call['cycle'] and call['direct_plant_advances'] == 0
        assert call['elapsed_s'] <= call['complete_wall_s'] <= 1;times.append(call['complete_wall_s'])
        packet = read(path/f"tick_{call['cycle']}_source.json");pp = np.array(packet['points'])
        assert packet['origin'] == call['time'] and packet['tail_ood'] == (call['cycle'] == 4)
        assert pp.shape == (201, 19) and np.array_equal(pp[:, 15:], np.full((201, 4), .0001))
        for j, attempt in enumerate(call['attempts']):
            request = read(path/f"tick_{call['cycle']}_attempt_{j}_request.json")['request']
            assert sequence < request['request_sequence'] == attempt['sequence'];sequence = request['request_sequence']
            assert request['request_time_s'] == packet['origin'] and request['known_synthetic']
            close(request['x0'], call['x'], 0);close(request['previous_control'], call['previous'], 0)
            close(request['physical33'], p, 0)
            for k, node in enumerate(request['deck_nodes']):
                wanted = point.synthetic_deck(cfg, request['node_times_s'][k])
                # Declared epoch node_times are absolute offsets, independent of source age.
                close(node, wanted, 1e-12)
        if call['command'] is not None:
            assert call['state'] == 1 and call['evidence'] and min(call['path_lower']) > 0 and min(call['terminal_lower']) > 0
            result = read(path/f"tick_{call['cycle']}_attempt_{len(call['attempts'])-1}_result.json")
            assert result['raw'] == 0 and result['candidate'] is not None and result['kkt_max'] <= 1e-7
            close(call['command'], result['candidate']['u'][0], 0)
            close(next(v for v in adoption if v['time'] == call['time'])['u'], call['command'], 0)
            if call['cycle'] > 4:commands += 1
        else:
            for j in range(len(call['attempts'])):
                result_path = path/f"tick_{call['cycle']}_attempt_{j}_result.json"
                if result_path.exists():assert read(result_path)['candidate'] is None
    recovered = s['recovery_end'] is not None and s['ack_time'] is not None
    if recovered:
        assert 1000.2 < s['recovery_end'] <= s['ack_time'] < 1001 and event('ACTUAL_RECOVERY_ACK')['state'] == 0
        endpoint = next(v for v in trace if abs(v['time']+v['dt']-s['recovery_end']) < 1e-12)['next']
        assert s['failure_state'][2]-endpoint[2] >= .05 and endpoint[5] < 0
    terminal = np.array(s['final_terminal'])
    final_path, final_terminal, metrics = point.nominal(np.r_[x, trace[-1]['u'], trace[-1]['u'],
        point.synthetic_deck(cfg, now-1000), p])
    error = max(error, close(final_path, s['final_path']), close(final_terminal, terminal))
    rho, _, velocity, _, angle, angular, ep, _, mass, _ = metrics
    vn = velocity[-1, 2]
    approaching = (math.hypot(vn, p[32])-vn)/2
    separating = (math.hypot(vn, p[32])+vn)/2
    complete = (recovered and s['replanned_T'] is not None and abs(now-s['replanned_T']) <= 1e-10
                and commands == 18 and terminal.min() >= -1e-8)
    return {'scene': scene, 'pass': bool(complete and violations == 0 and im > 0 and contact == 0),
            'complete_fixed_T': bool(complete), 'replanned_commands': commands, 'duration_s': now-1000,
            'recovery_end': s['recovery_end'], 'ack_time': s['ack_time'], 'terminal_time': s['replanned_T'],
            'steps': len(trace), 'native_records': len(native_rows), 'path_violations': violations,
            'path_min': pm, 'geometry_interval_min_m': im, 'actual_terminal_min': float(terminal.min()),
            'max_plant_metric_error': error, 'max_point_error': point_error, 'max_native_float_error': native_error,
            'actual_final_precontact': {'ep_deck_m': ep.tolist(), 'ev_deck_mps': velocity[-1].tolist(),
                'attitude_error_rad': float(angle), 'relative_angular_speed_radps': float(angular),
                'foot_gaps_m': rho[:4, 2].tolist(), 'normal_speed_mps': velocity[:4, 2].tolist(),
                'tangential_speed_mps': np.linalg.norm(velocity[:4, :2], axis=1).tolist(),
                'smooth_impulse_ns': float((1+p[31])*mass*approaching),
                'smooth_energy_j': float(.5*mass*approaching**2),
                'smooth_separation_mps': float(separating+p[31]*approaching)},
            'actual_touchdown': False, 'landing_success': None, 'complete_api_s': times}


def main():
    parser = argparse.ArgumentParser();parser.add_argument('--build', type=Path);parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--frozen', type=Path, required=True);parser.add_argument('--emit-fixture', action='store_true')
    args = parser.parse_args()
    if args.emit_fixture:
        r = read(args.frozen/'tick_19_attempt_0_request.json')['request']
        assert r['known_synthetic'] and r['request_time_s'] == 1000.95 and r['fixed_terminal_time_s'] == 1001.95
        text = '#include <array>\n#include <cstdint>\n'
        text += 'inline const std::array<double,10> translation_x{{'+','.join(map(repr, r['x0']))+'}};\n'
        text += 'inline const std::array<double,4> translation_u{{'+','.join(map(repr, r['previous_control']))+'}};\n'
        text += 'inline constexpr std::uint64_t translation_sequence='+str(r['request_sequence'])+';\n'
        if args.output.exists():assert args.output.read_text() == text, 'refuse differing fixture overwrite'
        else:args.output.write_text(text)
        return
    assert not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    protocol = module('scenes_protocol', tests/'contact_window_offline/test_window_protocol_reference.py')
    native = module('scenes_native', tests/'contact_native_offline/test_native_float_reference.py')
    parameters = read(args.build/'reservation/recovery/native/native_headers/native_default_parameters.json')['parameters']
    episodes, errors = [], []
    for scene in range(5):
        try:episodes.append(audit(args.build/'scenes_cases'/str(scene), scene, parameters, protocol, native))
        except (AssertionError, OSError, KeyError, StopIteration) as error:errors.append({'scene': scene, 'error': repr(error)})
    try:
        cases = args.build/'scenes_cases';f = read(cases/'increment_formula.json')
        request = read(cases/'increment_request.json')['request'];candidate = read(cases/'increment_result.json')['candidate']
        point = protocol.point;physical = np.array(request['physical33'])
        nominal = np.array([point.nominal(np.r_[z[:10], u, z[10:], d, physical])[0]
            for z, u, d in zip(candidate['z'], candidate['u'], request['deck_nodes'])])
        last = candidate['z'][-1];terminal = point.nominal(np.r_[last[:10], last[10:], last[10:], request['deck_nodes'][-1], physical])[1]
        first_minimum = np.array(f['first_cells']).reshape(20,10,39).min(axis=1)
        large_minimum = np.array(f['large_cells']).reshape(20,10,39).min(axis=1)
        first = np.maximum(0, nominal-first_minimum+1e-7)
        for indices in (slice(0,20),slice(36,39)):
            first[0,indices]=np.where(first_minimum[0,indices]>1e-7,0.,first[0,indices])
        base = np.maximum(first, nominal-large_minimum+1e-7)
        expected = base+np.where(first>0, np.maximum(base-first,0),0)
        for indices in (slice(0,20),slice(36,39)):
            expected[0,indices]=np.where(large_minimum[0,indices]>1e-7,first[0,indices],expected[0,indices])
        ft = np.maximum(0, terminal-np.array(f['first_terminal'])+1e-7)
        bt = np.maximum(ft, terminal-np.array(f['large_terminal'])+1e-7)
        formula_error = max(close(expected, f['path'], 1e-9), close(bt+np.where(ft>0,np.maximum(bt-ft,0),0), f['terminal'], 1e-9))
        assert read(cases/'translation_original_19_attempt_0_request.json')['request'] == read(args.frozen/'tick_19_attempt_0_request.json')['request']
        assert read(cases/'translation_original_19_source.json') == read(args.frozen/'tick_19_source.json')
        assert read(cases/'translation_original_19_attempt_0_result.json')['candidate'] is not None
    except (AssertionError, OSError, KeyError) as error:errors.append({'scene': 'increment_and_frozen_request', 'error': repr(error)});formula_error = None
    try:
        negative = rows(args.build/'scenes_cases/infeasible.jsonl')
        assert len(negative) == 3
        for k, v in enumerate(negative):
            assert v['cycle'] == k and v['time'] == [1000, 1000.05, 1000.86][k] and v['state'] == [0, 2, 3][k]
            assert v['commands'] == v['plant_advances'] == 0 and all(status != 5 for status in v['attempts'])
    except (AssertionError, OSError, KeyError) as error:errors.append({'scene': 'original_infeasible', 'error': repr(error)})
    timing = [t for e in episodes for t in e['complete_api_s']]
    result = {'pass': not errors and len(episodes) == 5 and all(e['pass'] for e in episodes),
              'episodes': episodes, 'errors': errors, 'negative_software_clock_only': True,
              'increment_formula_error': formula_error,
              'terminal_compute_adoption_delay_s': 0, 'recovery_gap_hold_s': .02,
              'runtime': False, 'formal': False, 'real_H_s': 0, 'actual_touchdown': False, 'goal_achieved': False}
    if timing:result['complete_api_s'] = {'count': len(timing), 'mean': float(np.mean(timing)),
        'p95': float(np.quantile(timing, .95)), 'max': max(timing), '50ms_misses': sum(t > .05 for t in timing)}
    with args.output.open('x') as out:json.dump(result, out, indent=2);out.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'episodes'}));raise SystemExit(not result['pass'])


if __name__ == '__main__':main()
