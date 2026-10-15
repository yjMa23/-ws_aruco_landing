"""Immutable request fixtures and independent original OCP checks; no solver/native calls."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np

TARGETS = [(4, 0, 276), (4, 1, 278), (4, 3, 277), (4, 4, 276), (6, 2, 274), (7, 1, 282)]


def read(path):
    return json.loads(path.read_text())


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec); spec.loader.exec_module(result)
    return result


def originals(frozen):
    for group, (method, scene, target) in enumerate(TARGETS):
        for tick in range(273, target+1):
            path = frozen/f'method_{method}_scene_{scene}_tick_{tick}_attempt_0_request.json'
            req = read(path)['request']; result = read(path.with_name(path.name.replace('_request', '_result')))
            assert req['fixed_terminal_time_s'] == 1014.65 and req['known_synthetic']
            assert req['variant'] == {6: 2, 7: 3}.get(method, 0)
            yield group, method, scene, tick, tick == target, path, req, result


def close(a, b, budget=1e-8):
    error = float(np.max(np.abs(np.asarray(a)-np.asarray(b))))
    assert np.isfinite(error) and error <= budget, (error, budget)
    return error


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--emit-fixture', action='store_true')
    parser.add_argument('--frozen', type=Path, required=True); parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--build', type=Path); args = parser.parse_args(); rows = list(originals(args.frozen))
    if args.emit_fixture:
        lines = ['#include <array>', '#include <cstdint>',
                 'struct FrozenNominalStep {int group,method,scene,tick,variant,raw; bool target; std::uint64_t sequence; std::array<double,10> x; std::array<double,4> previous;};',
                 'static constexpr std::array<FrozenNominalStep,'+str(len(rows))+'> frozen_nominal_step{{']
        for group, method, scene, tick, target, _, req, result in rows:
            prefix = [group, method, scene, tick, req['variant'], result['raw']]
            lines.append('{'+','.join(map(str, prefix))+','+str(target).lower()+','+str(req['request_sequence'])+
                         ',{{'+','.join(map(repr, req['x0']))+'}},{{'+','.join(map(repr, req['previous_control']))+'}}},')
        lines.append('}};'); text = '\n'.join(lines)+'\n'
        if args.output.exists(): assert args.output.read_text() == text
        else: args.output.write_text(text)
        print('Verified original requests:', len(rows)); return
    assert args.build and not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    protocol = module('nominal_step_protocol', tests/'contact_window_offline/test_window_protocol_reference.py')
    rollout = module('nominal_step_rollout', tests/'contact_rollout_offline/test_contact_rollout_reference.py')
    point = protocol.point; basis = protocol.basis; sha = {}; records = []; maximum = 0.; states = 0; covered_cells = 0
    for kind in ('merit', 'fixed'):
        for group, method, scene, tick, target, original, req, old in rows:
            stem = args.build/'cases'/f'{kind}_{group}_{tick}'
            path = Path(str(stem)+'_request.json')
            assert path.read_bytes() == original.read_bytes(), (kind, group, tick, 'request bytes changed')
            sha[original.name] = hashlib.sha256(original.read_bytes()).hexdigest()
            result = read(Path(str(stem)+'_result.json')); evaluation = read(Path(str(stem)+'_evaluation.json'))
            assert result['candidate'] is None and evaluation['direct_plant_advances'] == 0
            if kind == 'merit' or not target: assert result['raw'] == old['raw']
            if result['raw'] != 0:
                assert kind == 'merit' and group == 4 and target and result['raw'] == 2
                records.append({'kind': kind, 'group': group, 'tick': tick, 'raw': 2, 'original_fail_preserved': True}); continue
            assert result['semantic'] == 'VALIDATED_CANDIDATE' and result['kkt_max'] <= 1e-7
            final = result['attempts'][-1]['final_iterate']; n = req['active_steps']; physical = np.asarray(req['physical33'])
            assert len(final['u']) == n and len(final['z']) == n+1
            witness_path = Path(str(stem)+'_witness.json')
            if evaluation['witness']:
                witness = read(witness_path); assert witness['raw'] == 0 and witness['candidate'].get('active_steps', 20) == n
                close(witness['candidate']['z'], final['z'], 0.); close(witness['candidate']['u'], final['u'], 0.)
            else: assert not witness_path.exists()
            deck_nodes = np.asarray(req['deck_nodes'])
            if req['variant'] == 2: deck_nodes = np.repeat(deck_nodes[:1], n+1, axis=0)
            for k, submitted in enumerate(final['submitted_runtime_parameters']):
                close(submitted, np.r_[deck_nodes[k], physical, 0., float(req['variant'] == 3)], 0.)
            y = np.asarray(req['x0']); previous = np.asarray(req['previous_control']); min_path = float('inf')
            bounds = result['attempts'][-1].get('constraint_lower_bounds', {'path': np.zeros((n, 39)), 'terminal': np.zeros(42)})
            for node, control in enumerate(final['u']):
                control = np.asarray(control); x = np.asarray(final['z'][node][:10])
                maximum = max(maximum, close(x, y), close(final['z'][node][10:], previous))
                path_m, _, _ = point.nominal(np.r_[x, control, previous, deck_nodes[node], physical])
                assert path_m.min() >= -1e-8 and np.min(path_m-np.asarray(bounds['path'][node])) >= -1e-8
                min_path = min(min_path, float(path_m.min()))
                y = basis.exact(x, control, physical, req['node_times_s'][node+1]-req['node_times_s'][node])
                maximum = max(maximum, close(y, final['z'][node+1][:10])); states += 1; previous = control
                assert abs(np.linalg.norm(x[6:])-1.) <= 1e-6
            _, terminal, _ = point.nominal(np.r_[final['z'][-1][:10], previous, previous, deck_nodes[-1], physical])
            selected = np.ones(42, dtype=bool)
            if req['variant'] == 3: selected[[37, 38]] = False
            assert terminal[selected].min() >= -1e-8
            # A-ATT's original outer robust gate still checks the full terminal attitude.
            assert np.min((terminal-np.asarray(bounds['terminal']))[selected]) >= -1e-8
            if target and kind == 'fixed':
                assert result['attempts'][0]['initialization_mode'].startswith('FIXED_STEP_NOMINAL_')
                assert all(row[7] == 1. for row in result['attempts'][0]['statistics'][1:])
                assert evaluation['elapsed_s'] <= .05
                if method == 4:
                    assert evaluation['status'] == 5 and evaluation['witness']
                    assert evaluation['coverage_path_min'] > 0 and evaluation['coverage_terminal_min'] > 0
            if target and evaluation['witness']:
                assert method == 4
                source = read(args.frozen/f'common_scene_{scene}_tick_{tick}.json')
                data = np.asarray(source['points']); times = data[:, 0]; dense_nodes = []
                for row in data:
                    dense_nodes.append(np.r_[row[2:12], point.rotate(row[8:12]).T@row[12:15], np.zeros(6)])
                error = np.zeros(12); row = np.r_[req['x0'], final['u'][0], req['previous_control'], dense_nodes[0], physical,
                                                error, 5, 20, 3, 4, 5, 2, 3, 1]
                packet = rollout.basis.case(row, nodes=dense_nodes, index=0, origin=req['request_time_s'],
                                            bounds=np.zeros(4), tau=times-req['request_time_s'])
                packet['epoch'] = req['epoch']; packet['sequence'] = tick+1
                coarse = req['epoch_origin_s']+np.asarray(req['node_times_s'])
                request = {'packet': packet, 'initial': rollout.coverage.use(0, req['request_time_s'], req['request_time_s'], row),
                           'holds': [[float(coarse[k+1]), *final['u'][k], 0., 0.] for k in range(n)],
                           'points': [(float(t), k) for k, t in enumerate(times[:n*10+1])], 'terminal_begin': 1014.65}
                saved = np.fromstring(Path(str(stem)+'_rollout.txt').read_text(), sep=' ')
                rollout.compare(request, saved, (kind, group, tick)); covered_cells += int(saved[6])
                close(evaluation['coverage_path_min'], np.min(saved[7:46]), 0.)
                close(evaluation['coverage_terminal_min'], np.min(saved[46:88]), 0.)
            records.append({'kind': kind, 'group': group, 'tick': tick, 'target': target, 'raw': 0,
                            'evaluation_s': evaluation['elapsed_s'], 'N': n, 'path_min': min_path,
                            'terminal_selected_min': float(terminal[selected].min()), 'full_terminal_min': float(terminal.min()),
                            'status': evaluation['status'], 'witness': evaluation['witness']})
    for name in ('default_after_failure', 'default_after_reset'):
        result = read(args.build/'cases'/f'{name}.json')
        assert result['raw'] == 0 and not result['warm_start_accepted']
        assert result['attempts'][0]['initialization_mode'] == 'RESET_COLD'
        close(result['attempts'][0]['statistics'], read(args.build/'cases/merit_0_273_result.json')['attempts'][0]['statistics'], 1e-12)
    out = {'pass': True, 'request_byte_identity': True, 'source_sha256': sha, 'records': records,
           'candidate_state_checks': states, 'max_independent_dynamics_error': maximum,
           'independent_coverage_cells': covered_cells,
           'max_independent_coverage_error': rollout.coverage.MAX_ERROR,
           'original_raw2_preserved': True, 'default_merit_reset_verified': True,
           'runtime': False, 'formal': False, 'real_H_s': 0, 'goal_achieved': False}
    with args.output.open('x') as f: json.dump(out, f, indent=2); f.write('\n')
    print(json.dumps({k: v for k, v in out.items() if k not in ('records', 'source_sha256')}))


if __name__ == '__main__':
    main()
