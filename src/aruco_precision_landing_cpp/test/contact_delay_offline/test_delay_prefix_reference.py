"""Independent delayed-prefix numerics and original source identity; no solver or plant calls."""
import argparse
from decimal import Decimal, localcontext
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


def close(a, b, budget=1e-10):
    difference = float(np.max(np.abs(np.asarray(a)-np.asarray(b))))
    assert difference <= budget, (difference, budget)
    return difference


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    tests = Path(__file__).resolve().parents[1]
    reference = module('prefix_zoh_reference', tests/'contact_approach_offline/test_contact_approach_reference.py')
    binding = module('prefix_binding_reference', tests/'contact_terminal_offline/test_contact_reachability_reference.py')
    point = reference.point
    cases = args.build/'cases'
    prefixes = sorted(cases.glob('*_prefix.json'))
    assert len(prefixes) == 55
    mean_error = exact_error = ball_error = 0.
    decimal_steps = joint_steps = 0
    rng = np.random.default_rng(2026101203)
    for path in prefixes:
        p = read(path)
        assert p['commands'] == p['plant_advances'] == 0 and not p['runtime_qualified'] and not p['formal_qualified']
        assert len(p['cells']) == 10 and p['path_feasible'] and min(p['path']) > 1e-9
        x, exact, error = np.asarray(p['original_x0']), np.asarray(p['original_x0']), np.asarray(p['initial_ball'])
        u, par = np.asarray(p['control']), np.asarray(p['physical'])
        now = p['Tc']
        for c in p['cells']:
            assert c['a'] == now and 0 < c['b']-c['a'] <= .01
            dt = c['b']-c['a']
            x = reference.rk4(x, u, par, dt)
            exact = reference.exact(exact, u, par, dt)
            mean_error = max(mean_error, close(x, c['x']))
            exact_error = max(exact_error, close(exact, c['x']))
            actual = np.asarray(c['ball'])
            with localcontext() as ctx:
                ctx.prec = 90
                d = lambda value: Decimal.from_float(float(value))
                time = d(c['b'])-d(c['a'])
                theta = min(d(math.pi), d(error[2])+d(p['rate_error'])*time+d(1e-10))
                acceleration = d(p['thrust_error'])/d(par[0])+(abs(d(u[0]))+d(p['thrust_error']))/d(par[0])*min(Decimal(2), d(actual[2]))
                required = [d(error[0])+d(error[1])*time+acceleration*time*time/2+d(1e-10),
                            d(error[1])+acceleration*time+d(1e-10), theta, d(p['rate_error'])]
                assert all(d(actual[j]) >= required[j] for j in range(4)), (path.name, c, required)
                ball_error = max(ball_error, max(float(d(actual[j])-required[j]) for j in range(4)))
                decimal_steps += 1
            now = c['b']
            error = actual
        close(p['future_x0'], x)
        assert p['future_ball'] == p['cells'][-1]['ball'] and now == p['Ta'] < p['T']
        # One held draw persists through all ten substeps, matching the prefix hypothesis.
        for _ in range(10):
            actual = np.asarray(p['original_x0']).copy()
            actual[:3] += point.ball(rng, p['initial_ball'][0]*.9)
            actual[3:6] += point.ball(rng, p['initial_ball'][1]*.9)
            actual[6:] = point.multiply(actual[6:], point.axis_quaternion(point.ball(rng, p['initial_ball'][2]*.9)))
            held = u.copy()
            held[0] += rng.uniform(-p['thrust_error'], p['thrust_error'])
            held[1:] += point.ball(rng, p['rate_error']*.9)
            for c in p['cells']:
                actual = reference.exact(actual, held, par, c['b']-c['a'])
                nominal = np.asarray(c['x'])
                turn = point.multiply(nominal[6:]*[1, -1, -1, -1], actual[6:])
                delta = [np.linalg.norm(actual[:3]-nominal[:3]), np.linalg.norm(actual[3:6]-nominal[3:6]),
                         2*math.atan2(np.linalg.norm(turn[1:]), abs(turn[0]))]
                assert np.all(np.asarray(delta) <= np.asarray(c['ball'])[:3]), (path.name, delta, c['ball'])
                joint_steps += 1
        original = read(path.with_name(path.name.replace('_prefix.json', '_original.json')))['request']
        future = read(path.with_name(path.name.replace('_prefix.json', '_future.json')))['request']
        assert 'initial_node_index' not in original and future['initial_node_index'] == 1
        assert original['input_deck_nodes'] == future['input_deck_nodes']
        assert original['input_node_times_s'] == future['input_node_times_s']
        assert original['deck_nodes'][1:] == future['deck_nodes'] and original['node_times_s'][1:] == future['node_times_s']
        assert original['fixed_terminal_time_s'] == future['fixed_terminal_time_s'] == p['T']
        for key in ['physical33', 'evidence', 'previous_control', 'epoch', 'expected_epoch', 'request_sequence',
                    'epoch_origin_s', 'source_time_s', 'evaluation_time_s', 'provenance', 'prediction_contract', 'known_synthetic', 'variant']:
            assert original[key] == future[key], key
        assert future['request_time_s'] == p['Ta'] and future['x0'] == p['future_x0'] and future['active_steps'] == 19
    scenes = []
    for scene in range(5):
        name = f'scene_{scene}_bound'
        b, req, result = read(cases/f'{name}_binding.json'), read(cases/f'{name}_request.json')['request'], read(cases/f'{name}_result.json')
        source = read(cases/f'scene_{scene}_original_source_binding.json')
        assert b['source'] == source['source'] and len(b['source']) == 201
        assert b['has_witness'] and b['status'] == 5 and result['semantic'] == 'VALIDATED_CANDIDATE' and result['raw'] == 0
        assert result['kkt_max'] <= 1e-7 and b['whole_elapsed_s'] <= 1 and b['commands'] == b['plant_advances'] == 0
        assert b['cells'] == 190 and min(b['path']) > 1e-9 and min(b['terminal']) > 1e-9
        c = result['candidate']
        assert c['active_steps'] == 19 and b['first_previous'] == req['previous_control']
        for k in range(19):
            z, u, deck, par = map(np.asarray, [c['z'][k], c['u'][k], req['deck_nodes'][k], req['physical33']])
            path, _, _ = point.nominal(np.r_[z[:10], u, z[10:], deck, par])
            assert path.min() >= -1e-8
            close(reference.rk4(z[:10], u, par, .05), c['z'][k+1][:10], 1e-8)
        z, deck = np.asarray(c['z'][-1]), np.asarray(req['deck_nodes'][-1])
        _, terminal, _ = point.nominal(np.r_[z[:10], z[10:], z[10:], deck, par])
        assert terminal.min() >= -1e-8
        for attempt in result['attempts']:
            actual = np.asarray(attempt['initial']['submitted_runtime_parameters'])[:, :19]
            assert np.array_equal(actual, np.asarray(req['deck_nodes']))
        p = read(cases/f'scene_{scene}_prefix.json')
        scenes.append({'scene': scene, 'prospective_fixed_T': p['T'], 'future_request_time': p['Ta'],
                       'active_steps': 19, 'path_lower_min': min(b['path']), 'terminal_lower_min': min(b['terminal']),
                       'prepare_s': p['prepare_elapsed_s'], 'binder_s': b['whole_elapsed_s'],
                       'whole_prepare_and_binder_s': p['prepare_elapsed_s']+b['whole_elapsed_s'],
                       **binding.audit_motion(b, req, result)})
    assert read(cases/'history_warm.json')['warm_start_accepted']
    assert not read(cases/'history_reset.json')['warm_start_accepted']
    for offset in [-1, 2]:
        r = read(cases/f'history_invalid_{offset}.json')
        assert not r['solver_called'] and r['candidate'] is None
    assert not (cases/'unsupported_offset.bin').exists()
    grid = [json.loads(line) for line in (cases/'grid_requests.jsonl').read_text().splitlines()]
    assert [r['future_N'] for r in grid] == list(range(1, 20))
    assert all(r['offset'] == 1 and r['T'] == r['selected_terminal_node'] and
               abs(r['T']-r['Ta']-r['future_N']*.05) <= 1e-10 for r in grid)
    output = {'pass': True, 'prefixes': 55, 'decimal_steps': decimal_steps, 'joint_endpoint_checks': joint_steps,
              'maximum_mean_difference': mean_error, 'maximum_analytic_difference': exact_error,
              'maximum_outward_ball_slack': ball_error, 'scenes': scenes, 'commands': 0, 'plant_advances': 0,
              'supported_remaining_horizons': grid,
              'full_delayed_task_verified': False, 'runtime_qualified': False, 'formal_qualified': False,
              'real_H_s': 0, 'actual_touchdown': False, 'goal_achieved': False,
              'source_files': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(cases.glob('*.json'))}}
    with args.output.open('x') as f:
        json.dump(output, f, indent=2)
        f.write('\n')
    print(json.dumps({k: v for k, v in output.items() if k != 'source_files'}))


if __name__ == '__main__':
    main()
