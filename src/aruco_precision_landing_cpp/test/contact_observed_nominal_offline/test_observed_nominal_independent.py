"""Independent original-source/effective-error and original39/42 replay; no tested binary calls."""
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
    value = importlib.util.module_from_spec(spec); spec.loader.exec_module(value)
    return value


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    assert not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    ref = module('nominal_independent_point', tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py')
    basis = module('nominal_independent_basis', tests/'contact_approach_offline/test_contact_approach_reference.py')
    original = list(csv.DictReader(args.source.open()))
    rows = list(csv.DictReader((args.cases/'paired_inputs_and_margins.csv').open()))
    assert len(original) == 201 and len(rows) == 804
    maximum = 0.; source_maximum = 0.; execution_error_pairs = 0; time_error_pairs = 0
    for a, b in zip(rows[::2], rows[1::2], strict=True):
        assert a['mode'] == b['mode'] and a['index'] == b['index']
        assert a['purpose'] == '2' and b['purpose'] == '3'
        assert a['statistical_prediction_set_used'] == '1' and b['statistical_prediction_set_used'] == '0'
        x = np.array([float(a[f'input_{k}']) for k in range(90)])
        y = np.array([float(b[f'input_{k}']) for k in range(90)])
        assert np.array_equal(x[:74], y[:74]) and np.array_equal(x[78:], y[78:])
        assert np.array_equal(y[74:78], np.zeros(4))
        src = original[int(a['index'])]
        mean = np.array([float(src[key]) for key in ('px','py','pz','vx','vy','vz','qw','qx','qy','qz')])
        assert np.array_equal(x[18:28], mean)
        omega = ref.rotate(mean[6:10]).T @ np.array([float(src[key]) for key in ('wx','wy','wz')])
        radii = np.array([float(src['position_m']), float(src['velocity_mps']), float(src['orientation_rad']),
                          float(src['angular_velocity_radps'])+2*math.sin(float(src['orientation_rad'])/2)*np.linalg.norm([float(src[key]) for key in ('wx','wy','wz')])])
        error = max(float(np.abs(x[28:31]-omega).max()), float(np.abs(x[74:78]-radii).max()))
        source_maximum = max(source_maximum, error); assert error <= 1e-12
        assert x[74] >= .05199825531284588 and np.array_equal(x[86:90], [2,5,3,1])
        if int(a['mode']):
            assert np.array_equal(x[70:74], [.0001]*4) and np.array_equal(x[78:81], [.001,.001,.0001])
            execution_error_pairs += 1
            if 0 < int(a['index']) < 200:
                # Original age remains zero; interval error is measured with the actual absolute doubles.
                anchor = 1000.95 + float(src['tau_s'])
                expected_time = max(abs((anchor-.001)-anchor), abs((anchor+.001)-anchor))
                assert x[81] == y[81] == expected_time > 0.; time_error_pairs += 1
        else:
            assert np.array_equal(x[70:74], np.zeros(4)) and x[81] == 0.
        for record, row in ((a,x),(b,y)):
            actual = np.array([float(record[f'path_{k}']) for k in range(39)]+[float(record[f'terminal_{k}']) for k in range(42)])
            expected = ref.reference(row)[1:82]
            diff = np.abs(actual-expected); maximum = max(maximum, float(diff.max()))
            assert np.all(diff <= 1e-9+2e-12*np.abs(expected))
    full = json.loads((args.cases/'full_evaluation.json').read_text())
    nominal = json.loads((args.cases/'nominal_evaluation.json').read_text())
    assert full['purpose'] == 2 and full['status'] == 2 and full['reason'] == 'ROBUST_GAP_NECESSARY_SET_EMPTY'
    assert not full['has_witness'] and not (args.cases/'full_result.json').exists()
    assert (args.cases/'full_request.json').read_bytes() == (args.cases/'nominal_request.json').read_bytes()
    request = json.loads((args.cases/'nominal_request.json').read_text())['request']
    result = json.loads((args.cases/'nominal_result.json').read_text())
    assert request['known_synthetic'] is False and request['prediction_contract'].startswith('OFFLINE_SIMULATION_JOINT_DERIVED_ESTIMATED_NODES:')
    assert nominal['purpose'] == 3 and nominal['commands'] == nominal['plant_advances'] == 0
    assert nominal['landing_success'] is None and nominal['real_H_s'] == 0
    assert result['solver_called'] and result['candidate'] is None
    assert nominal['has_witness'] == (nominal['status'] == 5)
    assert nominal['statistical_prediction_set_used'] is (False if nominal['has_witness'] else None)
    # Validate every submitted nominal iterate even when numerical/coverage acceptance fails.
    states = 0; dynamics_maximum = 0.; constraint_negative_counts = {}
    p = np.array(request['physical33']); deck = np.array(request['deck_nodes']); n = request['active_steps']
    for attempt_index, attempt in enumerate(result['attempts']):
        final = attempt.get('final_iterate')
        if final is None: continue
        u = np.array(final['u']); z = np.array(final['z']); times = request['node_times_s']
        assert len(u) == n and len(z) == n+1
        y = np.array(request['x0']); previous = np.array(request['previous_control']); negatives = 0
        for k, control in enumerate(u):
            difference = max(float(np.abs(z[k,:10]-y).max()),float(np.abs(z[k,10:]-previous).max()))
            dynamics_maximum = max(dynamics_maximum,difference)
            expected_parameters = np.r_[deck[k],p,0.,0.]
            assert np.array_equal(final['submitted_runtime_parameters'][k], expected_parameters)
            path, _, _ = ref.nominal(np.r_[z[k,:10],control,z[k,10:],deck[k],p])
            negatives += int(path.min() < -1e-8)
            y = basis.exact(z[k,:10],control,p,times[k+1]-times[k]); previous = control; states += 1
        _, terminal, _ = ref.nominal(np.r_[z[-1,:10],previous,previous,deck[-1],p])
        constraint_negative_counts[str(attempt_index)] = {'path_nodes':negatives,'terminal_components':int((terminal < -1e-8).sum())}
        # A failed iterate need not satisfy dynamics/KKT; retain its measured mismatch.
        if attempt['raw'] == 0:
            assert dynamics_maximum <= 1e-8 and negatives == 0 and terminal.min() >= -1e-8
    covered_cells = 0
    if nominal['has_witness']:
        witness = json.loads((args.cases/'nominal_witness.json').read_text())
        assert witness['raw'] == 0 and witness['candidate']['u'] == result['attempts'][-1]['final_iterate']['u']
        preserved = list(csv.DictReader((args.cases/'nominal_witness_source.csv').open()))
        assert len(preserved) == 201
        for src, copied in zip(original, preserved, strict=True):
            for key in copied:
                if key != 'index': assert float(src[key]) == float(copied[key]), key
        rollout = module('nominal_independent_rollout', tests/'contact_rollout_offline/test_contact_rollout_reference.py')
        nodes = []; points = []; tau = []
        for src in original:
            mean = np.array([float(src[key]) for key in ('px','py','pz','vx','vy','vz','qw','qx','qy','qz')])
            omega = np.array([float(src[key]) for key in ('wx','wy','wz')])
            nodes.append(np.r_[mean, ref.rotate(mean[6:10]).T@omega, np.zeros(6)])
            t = float(src['tau_s']); tau.append(t)
            # Independent effective algebra only; the actual source and its nonzero balls above stay intact.
            points.append(np.r_[t,mean[:6], [float(src[key]) for key in ('ax','ay','az')], mean[6:10], omega,
                                [float(src[key]) for key in ('alphax','alphay','alphaz')], np.zeros(4),15])
        final = result['attempts'][-1]['final_iterate']; now = request['request_time_s']
        row = np.r_[request['x0'],final['u'][0],request['previous_control'],nodes[0],p,np.zeros(12),2,35,3,4,2,5,3,1]
        packet = rollout.basis.case(row,nodes=nodes,index=0,origin=now,bounds=np.zeros(4),tau=tau)
        packet['motion'] = [2,5,3,1]; packet['points'] = points
        coarse = request['epoch_origin_s'] + np.array(request['node_times_s'])
        replay = {'packet':packet,'initial':rollout.coverage.use(0,now,now,row),
                  'holds':[[float(coarse[k+1]),*final['u'][k],0.,0.] for k in range(n)],
                  'points':[(now+t,k) for k,t in enumerate(tau)],'terminal_begin':request['fixed_terminal_time_s']}
        saved = np.fromstring((args.cases/'nominal_rollout.txt').read_text(),sep=' ')
        rollout.compare(replay,saved,'actual_observed_nominal'); covered_cells = int(saved[6])
        assert saved[2] == saved[3] == 1 and saved[7:88].min() > 0
    output = {'pass':True,'source_sha256':sha(args.source),'original_source_points':201,'paired_rows':804,
              'execution_error_pairs':execution_error_pairs,'nonzero_interval_error_pairs':time_error_pairs,
              'maximum_original_source_conversion_difference':source_maximum,'maximum_original39_42_difference':maximum,
              'actual_nominal_status':nominal['status'],'actual_nominal_reason':nominal['reason'],
              'actual_nominal_raw':result['raw'],'independent_iterate_states':states,'maximum_iterate_dynamics_difference':dynamics_maximum,
              'failed_iterate_constraint_counts':constraint_negative_counts,'has_witness':nominal['has_witness'],
              'independently_replayed_coverage_cells':covered_cells,'nominal_whole_50ms_miss':nominal['elapsed_s'] > .05,
              'commands':0,'plant_advances':0,'landing_success':None,'runtime':False,'real_H_s':0,
              'reference_sha256':sha(tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py')}
    with args.output.open('x') as f: json.dump(output,f,indent=2,allow_nan=False)
    print(json.dumps(output,allow_nan=False))


if __name__ == '__main__':
    main()
