"""Original-request fixture and independent dynamics; never calls tested solver/native."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np


def read(path):
    return json.loads(path.read_text())


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec); spec.loader.exec_module(result)
    return result


def close(a, b, budget=1e-8):
    error = float(np.max(np.abs(np.asarray(a)-np.asarray(b))))
    assert np.isfinite(error) and error <= budget, error
    return error


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--emit-fixture', action='store_true')
    parser.add_argument('--frozen', type=Path, required=True); parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--build', type=Path); args = parser.parse_args()
    originals = []
    for tick in range(273, 286):
        path = args.frozen/f'method_3_scene_2_tick_{tick}_attempt_0_request.json'
        req = read(path)['request']; result = read(path.with_name(path.name.replace('_request', '_result')))
        assert req['fixed_terminal_time_s'] == 1014.65 and req['variant'] == 0 and req['known_synthetic']
        assert req['request_time_s'] == 1000.+tick*.05 and req['active_steps'] == 293-tick
        assert result['raw'] == (2 if tick == 285 else 0)
        originals.append((tick, path, req))
    if args.emit_fixture:
        lines = ['#include <array>', '#include <cstdint>',
                 'struct FrozenRefinement {int cycle; std::uint64_t sequence; std::array<double,10> x; std::array<double,4> previous;};',
                 'static constexpr std::array<FrozenRefinement,13> frozen_refinement{{']
        for tick, _, req in originals:
            lines.append('{'+str(tick)+','+str(req['request_sequence'])+',{{'+','.join(repr(x) for x in req['x0'])+
                         '}},{{'+','.join(repr(x) for x in req['previous_control'])+'}}},')
        lines.append('}};'); text = '\n'.join(lines)+'\n'
        if args.output.exists(): assert args.output.read_text() == text
        else: args.output.write_text(text)
        print('Verified immutable HEAVE requests', len(originals)); return
    assert args.build and not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    protocol = module('refinement_protocol', tests/'contact_window_offline/test_window_protocol_reference.py')
    point = protocol.point; basis = protocol.basis; records = []; maximum = 0.; states = 0; source_sha = {}
    for kind in ('merit', 'fixed'):
        for tick, old, expected_request in originals:
            stem = args.build/'cases'/f"{kind}_{expected_request['request_sequence']}"
            path = Path(str(stem)+'_request.json'); req = read(path)['request']
            assert req == expected_request and path.read_bytes() == old.read_bytes(), (kind, tick, 'original request changed')
            source_sha[old.name] = hashlib.sha256(old.read_bytes()).hexdigest()
            evaluation = read(Path(str(stem)+'_evaluation.json')); result = read(Path(str(stem)+'_result.json'))
            assert result['candidate'] is None and evaluation['direct_plant_advances'] == 0
            witness = Path(str(stem)+'_witness.json')
            if kind == 'merit' and tick == 285:
                assert result['raw'] == 2 and evaluation['status'] == 3 and not witness.exists()
                assert result['attempts'][-1]['configured_max_iterations'] == 100
                assert result['attempts'][-1]['initialization_mode'] == 'SAME_REQUEST_VALIDATED_PRIMAL_COLD_DUAL'
                records.append({'kind': kind, 'tick': tick, 'raw': 2, 'preserved_failure': True}); continue
            assert evaluation['status'] == 5 and evaluation['witness'] and witness.exists()
            solved = read(witness); candidate = solved['candidate']; assert solved['raw'] == 0 and candidate is not None
            assert solved['kkt_max'] <= 1e-7
            n = req['active_steps']; physical = np.asarray(req['physical33']); y = np.asarray(req['x0'])
            assert len(candidate['u']) == n and len(candidate['z']) == n+1
            previous = np.asarray(req['previous_control']); minimum = float('inf')
            for node, control in enumerate(candidate['u']):
                control = np.asarray(control); x = np.asarray(candidate['z'][node][:10])
                path_m, _, _ = point.nominal(np.r_[x, control, previous, req['deck_nodes'][node], physical])
                minimum = min(minimum, float(path_m.min())); assert path_m.min() >= -1e-8
                y = basis.exact(y, control, physical, req['node_times_s'][node+1]-req['node_times_s'][node])
                maximum = max(maximum, close(y, candidate['z'][node+1][:10])); states += 1; previous = control
            _, terminal, _ = point.nominal(np.r_[candidate['z'][-1][:10], previous, previous, req['deck_nodes'][-1], physical])
            assert terminal.min() >= -1e-8
            if kind == 'fixed' and tick == 285:
                assert evaluation['elapsed_s'] <= .05
                assert solved['attempts'][-1]['initialization_mode'] == 'FIXED_STEP_SAME_REQUEST_VALIDATED_PRIMAL_COLD_DUAL'
                assert all(row[7] == 1 for row in solved['attempts'][-1]['statistics'][1:])
            records.append({'kind': kind, 'tick': tick, 'raw': 0, 'N': n, 'evaluation_s': evaluation['elapsed_s'],
                            'min_path': minimum, 'min_terminal': float(terminal.min())})
    invalid = read(args.build/'cases/unreserved_evaluation.json')
    assert invalid['status'] == 0 and not invalid['witness'] and not (args.build/'cases/unreserved_result.json').exists()
    for name in ('fresh', 'after_failure', 'reset'):
        result = read(args.build/'cases'/f'{name}_result.json')
        assert not result['warm_start_accepted'] and result['attempts'][0]['initialization_mode'] == 'RESET_COLD'
        req = read(args.build/'cases'/f'{name}_request.json')['request']
        witness = args.build/'cases'/f'{name}_witness.json'
        if witness.exists():
            solved = read(witness); assert solved['raw'] == 0 and solved['kkt_max'] <= 1e-7
            candidate = solved['candidate']; y = np.asarray(req['x0']); previous = np.asarray(req['previous_control'])
            for node, control in enumerate(candidate['u']):
                control = np.asarray(control)
                path_m, _, _ = point.nominal(np.r_[candidate['z'][node][:10], control, previous, req['deck_nodes'][node], req['physical33']])
                assert path_m.min() >= -1e-8
                y = basis.exact(y, control, np.asarray(req['physical33']), req['node_times_s'][node+1]-req['node_times_s'][node])
                maximum = max(maximum, close(y, candidate['z'][node+1][:10])); states += 1; previous = control
            _, terminal, _ = point.nominal(np.r_[candidate['z'][-1][:10], previous, previous, req['deck_nodes'][-1], req['physical33']])
            assert terminal.min() >= -1e-8
        else: assert result['raw'] != 0
    out = {'pass': True, 'source_sha256': source_sha, 'request_byte_identity': True, 'candidate_state_checks': states,
           'max_independent_dynamics_error': maximum, 'records': records, 'merit_raw2_preserved': True,
           'new_fixed_flag_default_false': True, 'runtime': False, 'formal': False, 'real_H_s': 0, 'goal_achieved': False}
    with args.output.open('x') as f: json.dump(out, f, indent=2); f.write('\n')
    print(json.dumps({k: v for k, v in out.items() if k not in ('records', 'source_sha256')}))


if __name__ == '__main__':
    main()
