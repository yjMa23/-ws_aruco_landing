"""Read-only inner OCP qualification and original full outer/actual execution replay."""
import argparse
import csv
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np

SCENES = ('SYN_STATIC', 'SYN_TRANSLATION', 'SYN_HEAVE', 'SYN_ROLLPITCH', 'SYN_COMBINED', 'SYN_INFEASIBLE')


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec); spec.loader.exec_module(result)
    return result


def read(path):
    return json.loads(path.read_text())


def close(a, b, budget):
    error = float(np.max(np.abs(np.asarray(a)-np.asarray(b))))
    assert np.isfinite(error) and error <= budget, (error, budget)
    return error


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--cases', type=Path, required=True)
    parser.add_argument('--frozen', type=Path, required=True); parser.add_argument('--landing', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True); args = parser.parse_args(); assert not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    physics_path = args.frozen.parent/'full_duration_collect.py'
    physics = module('ablation_independent_physics', physics_path)
    events = module('ablation_guard_events', args.frozen.parent/'test_shrinking_result_reference.py')
    guard = events.load_math(tests/'terminal_nmpc_offline/test_shrinking_curvature_reference.py')
    variant = read(args.landing/'manifest.json')['variant']; config = read(tests.parent/'config/terminal_nmpc_synthetic_development.json')
    weights, terminal_weights = [np.asarray(config['residual'][name]) for name in ('stage_weight_diagonal', 'terminal_weight_diagonal')]
    episodes = []; inner = []; hashes = {}; maximum = 0.; candidate_states = curvature_events = 0
    for scene in SCENES:
        directory = args.cases/scene; original = args.frozen/scene/'request_0/request.json'; first = directory/'request_0/request.json'
        assert first.read_bytes() == original.read_bytes(), (variant, scene, 'original first request changed')
        hashes[scene] = hashlib.sha256(original.read_bytes()).hexdigest()
        episode = physics.audit_episode(directory/'episode.json'); assert not episode['audit_issues'], (variant, scene, episode['audit_issues'])
        episodes.append(episode); cfg = read(directory/'episode.json')['synthetic_config']
        for result_path in sorted(directory.glob('request_*/result.json')):
            req = read(result_path.with_name('request.json'))['request']; result = read(result_path)
            for attempt in result['attempts']:
                assert attempt['curvature_guard_enabled'] and attempt['configured_max_iterations'] == 100
                assert not attempt['curvature_guard_failed']
                for event in attempt['curvature_events']:
                    checked = events.event_reference(event, req['active_steps'], guard)
                    assert checked['pass'], (variant, scene, result_path.name, checked)
                    curvature_events += 1
            if result['raw'] != 0:
                assert result['candidate'] is None
                inner.append({'scene': scene, 'request': result_path.parent.name, 'raw': result['raw'],
                              'inner_math_pass': False, 'reason': 'raw non-success/certificate preserved', 'outer': result['semantic']}); continue
            assert result['attempts'] and result['kkt_max'] <= 1e-7
            last = result['attempts'][-1]; final = last['final_iterate']; n = req['active_steps']; physical = np.asarray(req['physical33'])
            state = np.asarray(req['x0']); previous = np.asarray(req['previous_control']); min_path = float('inf'); cost = 0.; defect = 0.
            assert len(final['z']) == n+1 and len(final['u']) == n
            for k, u in enumerate(final['u']):
                u = np.asarray(u); z = np.asarray(final['z'][k]); x = z[:10]
                defect = max(defect, close(x, state, 1e-8), close(z[10:], previous, 1e-8))
                assert abs(np.linalg.norm(x[6:])-1.) <= 1e-8
                t = req['node_times_s'][k]; e = physics.evaluate(x, u, previous, physical, cfg, t)
                min_path = min(min_path, float(np.min(e['path39'])))
                r = np.r_[np.asarray(e['ep'])/.2, np.asarray(e['ev'])/.2, np.asarray(e['eR'])/.2,
                           np.asarray(e['eOmega'])/.3,
                           (u-np.r_[physical[0]*physical[1], 0., 0., 0.])/np.r_[physical[0]*physical[1], 1.5, 1.5, 1.5],
                           (u-previous)/np.r_[3., .15, .15, .15]]
                if variant == 'IMPACT_CAPTURE_ONLY': r[:12] = 0.
                cost += .05*.5*np.dot(weights*r, r)
                state = physics.rk4(x, u, physical, .05); previous = u
                defect = max(defect, close(state, final['z'][k+1][:10], 1e-8)); candidate_states += 1
            last_z = np.asarray(final['z'][-1]); defect = max(defect, close(last_z[10:], previous, 1e-8))
            e = physics.evaluate(last_z[:10], previous, previous, physical, cfg, req['node_times_s'][-1])
            terminal = np.asarray(e['terminal42']); selected = terminal[:24] if variant == 'TRACKING_ONLY' else terminal
            r = np.r_[np.asarray(e['ep'])/.2, np.asarray(e['ev'])/.2, np.asarray(e['eR'])/.2, np.asarray(e['eOmega'])/.3,
                       e['smooth_J_ns']/.1, e['smooth_E_j']/.005, e['smooth_separating_mps']/.02]
            if variant == 'TRACKING_ONLY': r[12:] = 0.
            elif variant == 'IMPACT_CAPTURE_ONLY': r[:12] = 0.
            cost += .5*np.dot(terminal_weights*r, r)
            maximum = max(maximum, close(cost, last['evaluated_cost'], 1e-9))
            inner_pass = min_path >= -1e-8 and selected.min() >= -1e-8
            assert inner_pass, (variant, scene, 'raw0 inner constraint failure', min_path, selected.min())
            if result['candidate'] is not None:
                assert result['semantic'] == 'VALIDATED_CANDIDATE' and terminal.min() >= -1e-8
                close(result['candidate']['z'], final['z'], 0.); close(result['candidate']['u'], final['u'], 0.)
            inner.append({'scene': scene, 'request': result_path.parent.name, 'raw': 0, 'KKT': result['kkt_max'],
                          'inner_math_pass': True, 'outer': result['semantic'], 'outer_candidate': result['candidate'] is not None,
                          'inner_path_min': min_path, 'inner_terminal_min': float(selected.min()), 'full_terminal_min': float(terminal.min()),
                          'full_terminal_violated_indices': np.flatnonzero(terminal < -1e-8).tolist(), 'cost': cost,
                          'dynamics_defect': defect, 'elapsed_s': result['elapsed_s']})
    times = [t for e in episodes for t in e['complete_request_elapsed_s']]
    out = {'pass': True, 'variant': variant, 'first_request_byte_identity': True, 'original_input_sha256': hashes,
           'independent_physics_reference_sha256': hashlib.sha256(physics_path.read_bytes()).hexdigest(),
           'episodes': episodes, 'inner_requests': inner, 'candidate_state_checks': candidate_states,
           'independent_curvature_events': curvature_events, 'maximum_cost_recompute_error': maximum,
           'actual_steps': sum(e['intervals'] for e in episodes), 'executed_commands': sum(e['command_count'] for e in episodes),
           'full_precontact_envelope_count': sum(e['success'] for e in episodes),
           'inner_raw0_qualified': sum(r['inner_math_pass'] for r in inner),
           'complete_solve_timing': {**physics.stats(times), 'miss_50ms': sum(t > .05 for t in times)},
           'actual_touchdown': False, 'landing_success': None, 'runtime': False, 'formal': False, 'real_H_s': 0, 'goal_achieved': False}
    with args.output.open('x') as f: json.dump(out, f, indent=2); f.write('\n')
    columns = ['variant', 'scene', 'reported_status', 'success', 'executed_duration_s', 'command_count', 'intervals',
               'actual_position_error_norm_m', 'actual_relative_velocity_norm_mps', 'actual_attitude_error_norm_rad',
               'actual_angular_rate_error_norm_radps', 'minimum_actual_path_margin', 'minimum_actual_raw_gap_m', 'maximum_constraint_violation']
    with args.output.with_suffix('.csv').open('x') as f:
        writer = csv.DictWriter(f, fieldnames=columns); writer.writeheader()
        for e in episodes: writer.writerow({'variant': variant, 'scene': e['scenario'], **{k: e[k] for k in columns[2:]}})
    print(json.dumps({k: v for k, v in out.items() if k not in ('episodes', 'inner_requests', 'original_input_sha256')}))


if __name__ == '__main__':
    main()
