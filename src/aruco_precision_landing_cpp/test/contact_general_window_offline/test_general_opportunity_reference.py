"""Independent wire endpoint intersection; does not load tested helpers or solver."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import numpy as np


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    sys.modules[name] = result
    spec.loader.exec_module(result)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cases', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    checks = []
    for path in sorted(args.cases.glob('general_*.json')):
        row = json.loads(path.read_text())
        end = min(row['horizon'], row['last_tau'])
        expected = [t for t in row['coarse'][1:] if t in row['source'] and t > row['now']
                    and row['now']-row['origin']-row['radius'] >= 0
                    and t-row['origin']+row['radius'] <= end]
        assert expected == row['times'] and len(expected) <= 20
        assert all(a < b for a, b in zip(expected, expected[1:]))
        checks.append({'file': path.name, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(), 'endpoints': len(expected)})
    assert len(checks) == 5
    tests = Path(__file__).resolve().parents[1]
    protocol = module('general_protocol_reference', tests/'contact_window_offline/test_window_protocol_reference.py')
    point = module('general_point_reference', tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py')
    maximum = 0.; actual_states = 0
    for prefix in ('generated_accepted', 'generated_longest'):
        request = json.loads((args.cases/(prefix+'_request.json')).read_text())['request']
        result = json.loads((args.cases/(prefix+'_result.json')).read_text())
        candidate = result['candidate'];n = request['active_steps']
        assert candidate and result['raw'] == 0 and result['kkt_max'] <= 1e-7
        assert request['fixed_terminal_time_s'] in json.loads((args.cases/'general_0.json').read_text())['times']
        state = np.asarray(request['x0']);physical = np.asarray(request['physical33'])
        for k, control in enumerate(candidate['u']):
            saved = np.asarray(candidate['z'][k]);assert np.max(np.abs(state-saved[:10])) <= 1e-8
            path, _, _ = point.nominal(np.r_[state, control, saved[10:], request['deck_nodes'][k], physical])
            assert np.min(path) >= -1e-8
            dt = request['node_times_s'][k+1]-request['node_times_s'][k]
            state = protocol.basis.exact(state, np.asarray(control), physical, dt)
            maximum = max(maximum, float(np.max(np.abs(state-np.asarray(candidate['z'][k+1])[:10]))))
            assert maximum <= 1e-8
        last = np.asarray(candidate['z'][n])
        _, terminal, _ = point.nominal(np.r_[state, last[10:], last[10:], request['deck_nodes'][n], physical])
        assert np.min(terminal) >= -1e-8
        actual_states += n+1
    with args.output.open('x') as stream:
        json.dump({'pass': True, 'cases': checks, 'actual_candidate_states': actual_states,
                   'candidate_dynamics_max': maximum, 'contact_qualified': False}, stream, indent=2)


if __name__ == '__main__':
    main()
