"""Frozen original targets, actual MERIT history, FIXED solves; no candidate/plant injection."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np

SCENES = ('SYN_STATIC', 'SYN_TRANSLATION', 'SYN_HEAVE', 'SYN_ROLLPITCH', 'SYN_COMBINED')


def read(path):
    return json.loads(path.read_text())


def rows(args):
    variant = read(args.landing/'manifest.json')['variant']; groups = []; result = []
    for scene_index, scene in enumerate(SCENES):
        base = args.frozen/variant/'release_final/cases'/scene
        for path in sorted(base.glob('request_*/result.json'), key=lambda p: int(p.parent.name.split('_')[1])):
            solved = read(path)
            if solved['raw'] != 2 and solved['elapsed_s'] <= .05: continue
            target = int(path.parent.name.split('_')[1]); group = len(groups); groups.append((scene, target, solved))
            for cycle in range(target+1):
                p = base/f'request_{cycle}/request.json'; req = read(p)['request']; old = read(p.with_name('result.json'))
                assert req['fixed_terminal_time_s'] == 1001 and req['variant'] == 0 and req['known_synthetic']
                result.append((group, scene_index, cycle, cycle == target, p, req, old))
    assert len(groups) == {'FULL': 6, 'TRACKING_ONLY': 8, 'IMPACT_CAPTURE_ONLY': 5}[variant]
    return variant, groups, result


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path); result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result); return result


def close(a, b, budget=1e-8):
    error = float(np.max(np.abs(np.asarray(a)-np.asarray(b)))); assert np.isfinite(error) and error <= budget, error
    return error


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--emit-fixture', action='store_true')
    parser.add_argument('--frozen', type=Path, required=True); parser.add_argument('--landing', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True); parser.add_argument('--build', type=Path)
    args = parser.parse_args(); variant, groups, records = rows(args)
    if args.emit_fixture:
        lines = ['#include <array>',
                 'struct FrozenAblationStep {int group,scene,cycle,raw; bool target; std::array<double,10> x; std::array<double,4> previous;};',
                 'static constexpr std::array<FrozenAblationStep,'+str(len(records))+'> frozen_ablation_nominal_step{{']
        for group, scene, cycle, target, _, req, old in records:
            lines.append('{'+','.join(map(str, [group, scene, cycle, old['raw']]))+','+str(target).lower()+',{{'+
                         ','.join(map(repr, req['x0']))+'}},{{'+','.join(map(repr, req['previous_control']))+'}}},')
        lines.append('}};'); text = '\n'.join(lines)+'\n'
        if args.output.exists(): assert args.output.read_text() == text
        else: args.output.write_text(text)
        print(variant, 'frozen targets', len(groups), 'actual-history requests', len(records)); return
    assert args.build and not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    physics = module('ablation_step_physics', tests/'contact_approach_offline/test_contact_approach_reference.py')
    events = module('ablation_step_events', tests.parents[2]/'build/terminal_nmpc_full_duration_20261011/test_shrinking_result_reference.py')
    guard = events.load_math(tests/'terminal_nmpc_offline/test_shrinking_curvature_reference.py')
    evaluator = module('ablation_step_cost', tests.parents[2]/'build/terminal_nmpc_full_duration_20261011/full_duration_collect.py')
    config = read(tests.parent/'config/terminal_nmpc_synthetic_development.json')
    weights, terminal_weights = [np.asarray(config['residual'][k]) for k in ('stage_weight_diagonal', 'terminal_weight_diagonal')]
    # Only the unchanged independent equation modules evaluate results; none call a tested solver.
    point = physics.point; hashes = {}; targets = []; states = guard_events = 0; max_dynamic = max_cost = 0.
    history = [json.loads(line) for line in (args.build/'nominal_cases/actual_history.jsonl').read_text().splitlines()]
    assert len(history) == 2*len(records)
    for h in history:
        if not h['target']: assert h['raw'] == 0 and h['candidate'] and h['KKT'] <= 1e-7
    for kind in ('merit', 'fixed'):
        for group, scene, cycle, target, original, req, old in records:
            stem = args.build/'nominal_cases'/f'{kind}_{group}_{cycle}'; snapshot_path = Path(str(stem)+'_request.json')
            assert snapshot_path.read_bytes() == original.read_bytes(), (kind, group, cycle, 'original snapshot/primal changed')
            hashes[str(original)] = hashlib.sha256(original.read_bytes()).hexdigest()
            if not target: continue
            result = read(Path(str(stem)+'_result.json')); wall = read(Path(str(stem)+'_wall.json'))
            assert wall['direct_plant_advances'] == 0
            for attempt in result['attempts']:
                assert attempt['curvature_guard_enabled'] and not attempt['curvature_guard_failed']
                for event in attempt['curvature_events']:
                    assert events.event_reference(event, req['active_steps'], guard)['pass']; guard_events += 1
            if kind == 'merit': assert result['raw'] == old['raw']
            if result['raw'] != 0:
                assert kind == 'merit' and result['raw'] == 2 and result['candidate'] is None
                assert result['attempts'][-1]['sqp_iterations'] == 100
                targets.append({'kind': kind, 'group': group, 'scene': SCENES[scene], 'cycle': cycle, 'raw': 2,
                                'wall_s': wall['wall_s'], 'preserved_original_fail': True}); continue
            assert result['kkt_max'] <= 1e-7 and result['attempts'][-1]['configured_max_iterations'] == 100
            final = result['attempts'][-1]['final_iterate']; n = req['active_steps']; p = np.asarray(req['physical33'])
            x = np.asarray(req['x0']); previous = np.asarray(req['previous_control']); min_path = float('inf'); cost = 0.
            cfg = read(args.frozen/variant/'release_final/cases'/SCENES[scene]/'episode.json')['synthetic_config']
            for k, control in enumerate(final['u']):
                z = np.asarray(final['z'][k]); control = np.asarray(control)
                max_dynamic = max(max_dynamic, close(z[:10], x), close(z[10:], previous))
                path, _, _ = point.nominal(np.r_[z[:10], control, previous, req['deck_nodes'][k], p])
                min_path = min(min_path, float(path.min())); assert path.min() >= -1e-8
                e = evaluator.evaluate(z[:10], control, previous, p, cfg, req['node_times_s'][k])
                residual = np.r_[np.asarray(e['ep'])/.2, np.asarray(e['ev'])/.2, np.asarray(e['eR'])/.2, np.asarray(e['eOmega'])/.3,
                                 (control-np.r_[p[0]*p[1], 0., 0., 0.])/np.r_[p[0]*p[1], 1.5, 1.5, 1.5],
                                 (control-previous)/np.r_[3., .15, .15, .15]]
                if variant == 'IMPACT_CAPTURE_ONLY': residual[:12] = 0.
                cost += .05*.5*np.dot(weights*residual, residual)
                x = physics.exact(z[:10], control, p, .05); max_dynamic = max(max_dynamic, close(x, final['z'][k+1][:10]))
                assert abs(np.linalg.norm(z[6:10])-1.) <= 1e-8; previous = control; states += 1
            _, terminal, _ = point.nominal(np.r_[final['z'][-1][:10], previous, previous, req['deck_nodes'][-1], p])
            assert abs(np.linalg.norm(final['z'][-1][6:10])-1.) <= 1e-8
            e = evaluator.evaluate(np.asarray(final['z'][-1][:10]), previous, previous, p, cfg, req['node_times_s'][-1])
            residual = np.r_[np.asarray(e['ep'])/.2, np.asarray(e['ev'])/.2, np.asarray(e['eR'])/.2, np.asarray(e['eOmega'])/.3,
                             e['smooth_J_ns']/.1, e['smooth_E_j']/.005, e['smooth_separating_mps']/.02]
            if variant == 'TRACKING_ONLY': residual[12:] = 0.
            elif variant == 'IMPACT_CAPTURE_ONLY': residual[:12] = 0.
            cost += .5*np.dot(terminal_weights*residual, residual); max_cost = max(max_cost, close(cost, result['attempts'][-1]['evaluated_cost'], 1e-9))
            selected = terminal[:24] if variant == 'TRACKING_ONLY' else terminal
            assert selected.min() >= -1e-8
            if result['candidate'] is not None:
                assert result['semantic'] == 'VALIDATED_CANDIDATE' and terminal.min() >= -1e-8
                close(result['candidate']['z'], final['z'], 0.); close(result['candidate']['u'], final['u'], 0.)
            else: assert result['semantic'] == 'REJECTED_CANDIDATE' and terminal.min() < -1e-8
            if kind == 'fixed':
                assert wall['wall_s'] <= .05 and result['attempts'][0]['initialization_mode'].startswith('FIXED_STEP_NOMINAL_')
                assert all(row[7] == 1. for row in result['attempts'][0]['statistics'][1:])
            targets.append({'kind': kind, 'group': group, 'scene': SCENES[scene], 'cycle': cycle, 'raw': 0,
                            'wall_s': wall['wall_s'], 'full_outer': result['semantic'], 'path_min': min_path,
                            'inner_terminal_min': float(selected.min()), 'full_terminal_min': float(terminal.min()),
                            'sqp_iterations': [a['sqp_iterations'] for a in result['attempts']]})
    out = {'pass': True, 'variant': variant, 'original_targets': len(groups), 'targets': targets,
           'snapshot_byte_identity': True, 'original_snapshot_sha256': hashes, 'candidate_state_checks': states,
           'max_independent_dynamics_error': max_dynamic, 'real_H_s': 0, 'runtime': False, 'formal': False,
           'independent_curvature_events': guard_events,
           'actual_history_calls': len(history), 'maximum_cost_recompute_error': max_cost,
           'goal_achieved': False}
    with args.output.open('x') as f: json.dump(out, f, indent=2); f.write('\n')
    print(json.dumps({k: v for k, v in out.items() if k not in ('targets', 'original_snapshot_sha256')}))


if __name__ == '__main__':
    main()
