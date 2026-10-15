"""Independent actual delayed clock/cache/plant/source/contact checks; no tested binaries called."""
import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import numpy as np


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def read(path):
    return json.loads(path.read_text())


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def emit_fixture():
    parser = argparse.ArgumentParser()
    parser.add_argument('--emit-fixture', action='store_true')
    parser.add_argument('--frozen', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    data = []
    for scene, cycle in [(0, 12), (1, 12), (2, 12), (4, 10)]:
        req = read(args.frozen/f'scene_{scene}_tick_{cycle}_audit_request.json')['request']
        plan = [e for e in rows(args.frozen/f'scene_{scene}_events.jsonl') if e['kind'] == 'PLAN' and e['cycle'] == cycle][0]
        assert plan['state'] == 2 and plan['reason'] == 'whole window offline wall deadline'
        data.append([scene, cycle, req['request_sequence'], req['active_steps'], *plan['x'], *req['x0'], *req['previous_control']])
    args.output.write_text('#include <array>\nstatic constexpr std::array<std::array<double,28>,4> frozen_delays{{\n'+
                           ',\n'.join('{{'+','.join(repr(float(v)) for v in row)+'}}' for row in data)+'\n}};\n')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--frozen', type=Path, required=True)
    parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    tests = Path(__file__).resolve().parents[1]
    protocol = load_module('dispatch_independent_protocol', tests/'contact_window_offline/test_window_protocol_reference.py')
    basis, point, close = protocol.basis, protocol.point, protocol.close
    cases = args.build/'cases'
    error = 0.
    samples = adoptions = 0
    times, receipt_times, combined_times, episodes = [], [], [], []

    def contact(x, u, old, p, cfg, t, actual):
        nonlocal error
        deck = point.synthetic_deck(cfg, t)
        path, terminal, data = point.nominal(np.r_[x, u, old, deck, p])
        rho, bs, vel, arms, angle, angular, ep, h, mass, inverse = data
        error = max(error, close(path, actual['path']), close(terminal, actual['terminal']),
                    close(rho[:4, 2], actual['gap']), close(vel[:4, 2], actual['normal_speed']),
                    close(np.linalg.norm(vel[:4, :2], axis=1), actual['tangential_speed']),
                    close(ep, actual['ep']), close(bs[4]-np.cross(deck[10:13], p[14:17]), actual['ev']),
                    close(angle, np.linalg.norm(actual['eR'])), close(angular, np.linalg.norm(actual['ew'])))
        vn = vel[4, 2]
        approaching = (math.hypot(vn, p[32])-vn)/2
        separating = (math.hypot(vn, p[32])+vn)/2
        error = max(error, close([(1+p[31])*mass*approaching, .5*mass*approaching**2,
                                  separating+p[31]*approaching], actual['smooth']),
                    close([(1+p[31])*mass*max(0, -vn), .5*mass*max(0, -vn)**2,
                           max(0, vn)+p[31]*max(0, -vn)], actual['raw']))
        return path, terminal

    for scene in range(5):
        name = f'scene_{scene}'
        summary = read(cases/f'{name}_summary.json')
        events, steps = rows(cases/f'{name}_events.jsonl'), rows(cases/f'{name}_steps.jsonl')
        assert summary['samples'] == len(steps) == 200 and summary['adopted'] == 17 and summary['tail'] == 1
        assert summary['duration_s'] == 1 and summary['end_state'] == 2
        assert not summary['actual_touchdown'] and summary['landing_success'] is None
        p, cfg = np.array(summary['physical']), summary['deck_config']
        assert cfg['motion'] == scene
        plans = [e for e in events if e['kind'] == 'PLAN']
        receipts = [e for e in events if e['kind'] == 'RECEIPT']
        assert len(plans) == 20 and len(receipts) == 17
        x = np.array(plans[0]['x'])
        reference = x[6:].copy()
        cache = np.array(plans[0]['cache'])
        cache_seq, cache_time = 1, 999.996
        pm, gm = math.inf, math.inf
        for k, plan in enumerate(plans):
            assert plan['cycle'] == k and plan['Tc'] == 1000+.05*k and plan['Ta'] == 1000+.05*(k+1)
            assert plan['T'] == 1001 and plan['state'] == (0 if k == 0 else 1)
            assert plan['cache_sequence'] == cache_seq and plan['cache_time'] == cache_time
            assert plan['wall_s'] <= .05
            times.append(plan['wall_s'])
            error = max(error, close(x, plan['x']), close(cache, plan['cache']), close(reference, plan['reference']))
            source = read(cases/f'{name}_tick_{k}_source.json')
            src = np.array(source['points'])
            original = read(cases/f'{name}_tick_{k}_original_request.json')['request']
            assert src.shape == (201, 19) and len(original['input_deck_nodes']) == 21
            assert source['origin'] == original['source_time_s'] == original['request_time_s'] == plan['Tc']
            assert original['fixed_terminal_time_s'] == 1001 and original['provenance'] == source['id']
            assert original['known_synthetic'] and original['epoch'] == original['expected_epoch'] == 20260923
            assert np.array_equal(src[:, 15:], np.full((201, 4), .0001))
            for v in src:
                deck = point.synthetic_deck(cfg, v[0]-1000)
                error = max(error, close(v[2:8], deck[:6]), close(v[8:12], deck[6:10]),
                            close(v[12:15], point.rotate(deck[6:10])@deck[10:13]))
            if k < 2:
                assert plan['dispatch'] is None and plan['retained_until'] is None and not plan['eligible']
            elif k == 19:
                assert plan['dispatch'] is None and plan['retained_until'] == 1001 and not plan['attempts']
            else:
                descriptor = plan['dispatch']
                assert descriptor[0] == 20260923 and descriptor[4:] == [plan['Tc'], plan['Ta'], 1000+.05*(k+2)]
                assert plan['retained_until'] == plan['Ta'] and plan['attempts'][-1]['status'] == 5
                assert plan['eligible'] == (k > 2)
            start = x.copy()
            for j in range(10):
                step = steps[10*k+j]
                a = plan['Tc']+(plan['Ta']-plan['Tc'])*j/10
                b = plan['Ta'] if j == 9 else plan['Tc']+(plan['Ta']-plan['Tc'])*(j+1)/10
                assert step['a'] == a and step['b'] == b and step['cache_sequence'] == cache_seq and step['cache_time'] == cache_time
                assert np.array_equal(step['u'], cache)
                assert step['kind'] == ('INDEPENDENT_APPROACH_HOLD' if k < 2 else 'QUALIFIED_TAIL' if k == 19 else 'POSITIVE_PENDING_OLD_CACHE')
                error = max(error, close(x, step['x']))
                path, _ = contact(x, cache, np.array(step['old']), p, cfg, a-1000, step['metrics'])
                y = basis.rk4(x, cache, p, b-a)
                error = max(error, close(y, step['next']), close(basis.exact(x, cache, p, b-a), step['next']))
                geometry = protocol.interval(x, y, cache, p, cfg, a-1000, b-a)
                error = max(error, close(geometry, step['geometry']))
                assert path.min() >= -1e-8 and geometry.min() > 0
                pm, gm = min(pm, float(path.min())), min(gm, float(geometry.min()))
                x = y
                samples += 1
            error = max(error, close(basis.exact(start, cache, p, plan['Ta']-plan['Tc']), x))
            ref_state = np.r_[np.zeros(6), reference]
            reference = basis.exact(ref_state, cache, p, plan['Ta']-plan['Tc'])[6:]
            if 2 <= k < 19:
                receipt = receipts[k-2]
                assert receipt['Ta'] == plan['Ta'] and receipt['descriptor'] == plan['dispatch']
                error = max(error, close(x, receipt['x']), close(reference, receipt['reference']))
                receipt_times.append(receipt['wall_s'])
                combined_times.append(plan['wall_s']+receipt['wall_s'])
                req = read(cases/f'{name}_tick_{k}_future_request.json')['request']
                result = read(cases/f'{name}_tick_{k}_future_result.json')
                prepared = read(cases/f'{name}_tick_{k}_prepared.json')
                assert req['initial_node_index'] == 1 and req['active_steps'] == 19-k
                assert req['request_time_s'] == plan['Ta'] and req['source_time_s'] == plan['Tc'] and req['fixed_terminal_time_s'] == 1001
                assert req['input_deck_nodes'] == original['input_deck_nodes'] and req['input_node_times_s'] == original['input_node_times_s']
                assert req['previous_control'] == original['previous_control'] == plan['cache']
                prefix = basis.exact(np.array(plan['x']), cache, p, plan['Ta']-plan['Tc'])
                error = max(error, close(prefix, req['x0']))
                displacement = np.r_[np.linalg.norm(x[:3]-np.array(req['x0'])[:3]),
                                     np.linalg.norm(x[3:6]-np.array(req['x0'])[3:6]),
                                     2*math.atan2(np.linalg.norm(point.multiply(x[6:], np.r_[req['x0'][6], -np.array(req['x0'][7:])])[1:]),
                                                   abs(float(np.dot(x[6:], np.array(req['x0'])[6:])))), 0]
                assert np.all(displacement+receipt['observed_ball'] <= np.array(prepared['ball']))
                assert min(prepared['prefix_path']) > 0 and min(prepared['path']) > 0 and min(prepared['terminal']) > 0
                assert result['semantic'] == 'VALIDATED_CANDIDATE' and result['raw'] == 0 and result['kkt_max'] <= 1e-7
                candidate = result['candidate']
                assert receipt['adopted'] == candidate['u'][0]
                for node, u in enumerate(candidate['u']):
                    z, u = np.array(candidate['z'][node]), np.array(u)
                    deck = np.array(req['deck_nodes'][node])
                    path, _, _ = point.nominal(np.r_[z[:10], u, z[10:], deck, p])
                    assert path.min() >= -1e-8
                    dt = req['node_times_s'][node+1]-req['node_times_s'][node]
                    close(basis.rk4(z[:10], u, p, dt), candidate['z'][node+1][:10], 1e-8)
                z = np.array(candidate['z'][-1])
                _, terminal, _ = point.nominal(np.r_[z[:10], z[10:], z[10:], req['deck_nodes'][-1], p])
                assert terminal.min() >= -1e-8
                for attempt in result['attempts']:
                    assert np.array_equal(np.array(attempt['initial']['submitted_runtime_parameters'])[:, :19], req['deck_nodes'])
                cache = np.array(receipt['adopted'])
                cache_time, cache_seq = receipt['Ta'], cache_seq+1
                adoptions += 1
        error = max(error, close(x, summary['actual_state']), close(pm, summary['path_min']), close(gm, summary['geometry_min']))
        path, terminal = contact(x, cache, cache, p, cfg, 1, summary['actual'])
        assert terminal.min() >= -1e-8 and min(summary['actual']['gap']) > 0
        episodes.append({'scene': scene, 'duration_s': 1, 'samples': 200, 'adoptions': 17,
                         'path_min': pm, 'geometry_min_m': gm, 'terminal_min': float(terminal.min()),
                         'actual': summary['actual'], 'actual_state': summary['actual_state']})
    frozen_results = []
    for scene, cycle in [(0, 12), (1, 12), (2, 12), (4, 10)]:
        stem = f'frozen_{scene}'
        req = read(cases/f'{stem}_request.json')['request']
        original = read(args.frozen/f'scene_{scene}_tick_{cycle}_audit_request.json')['request']
        assert req == original
        result = read(cases/f'{stem}_result.json')
        assert result['raw'] == 0 and result['semantic'] == 'VALIDATED_CANDIDATE' and not result['warm_start_accepted']
        c, par = result['candidate'], np.array(req['physical33'])
        for k, u in enumerate(c['u']):
            z, u, d = np.array(c['z'][k]), np.array(u), np.array(req['deck_nodes'][k])
            path, _, _ = point.nominal(np.r_[z[:10], u, z[10:], d, par])
            assert path.min() >= -1e-8
            close(basis.rk4(z[:10], u, par, req['node_times_s'][k+1]-req['node_times_s'][k]), c['z'][k+1][:10], 1e-8)
        z = np.array(c['z'][-1])
        _, terminal, _ = point.nominal(np.r_[z[:10], z[10:], z[10:], req['deck_nodes'][-1], par])
        assert terminal.min() >= -1e-8
        frozen_results.append({'scene': scene, 'original_cycle': cycle, 'identical_request': True, 'raw': 0,
                               'elapsed_s': result['elapsed_s'], 'original_file_sha256': hashlib.sha256(
                               (args.frozen/f'scene_{scene}_tick_{cycle}_audit_request.json').read_bytes()).hexdigest()})
    negative = rows(cases/'negative_receipts.jsonl')
    assert len(negative) == 20 and all(r['commands'] == r['direct_plant_advances'] == 0 and r['state'] in (2, 3) for r in negative)
    stats = lambda a: {'count': len(a), 'mean_s': float(np.mean(a)), 'p95_s': float(np.percentile(a, 95)),
                       'max_s': max(a), '50ms_misses': sum(t > .05 for t in a)}
    output = {'pass': True, 'scope': 'KNOWN_SYNTHETIC_ONE_PERIOD_DELAY_FULL_PHYSICAL_PRECONTACT',
              'frozen_failure_requests': frozen_results, 'actual_samples': samples, 'actual_adoptions': adoptions, 'maximum_independent_error': error,
              'episodes': episodes, 'planning_wall': stats(times), 'receipt_wall': stats(receipt_times),
              'planning_plus_receipt_wall': stats(combined_times), 'negative_receipts': len(negative),
              'actual_touchdown': False, 'landing_success': None, 'runtime_qualified': False,
              'formal_qualified': False, 'real_H_s': 0, 'goal_achieved': False,
              'source_files': {str(f): hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(cases.glob('*')) if f.is_file()}}
    with args.output.open('x') as f:
        json.dump(output, f, indent=2)
        f.write('\n')
    print(json.dumps({k: v for k, v in output.items() if k not in ('episodes', 'source_files')}))


if __name__ == '__main__':
    import sys
    if '--emit-fixture' in sys.argv:
        emit_fixture()
    else:
        main()
