"""Replay original private donors, frame transport, strict geometry and dense coverage.

Reads saved execution evidence only; does not load the solver or create controls.
The special prefix switch is not a production-matrix qualification.
"""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import numpy as np


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec); spec.loader.exec_module(result)
    return result


def read(path):
    return json.loads(path.read_text())


def cold_seed(q, source, initial, point):
    """Recompute the existing noncertifying seed from the actual first coverage input."""
    n = q['active_steps']; tau = n*.05; h = .01; allowance = math.ceil(tau/h)*1e-10
    ball, uav, deck = initial[70:74], initial[82:86], initial[86:90]
    physical = np.asarray(q['physical33']); thrust_error = initial[78]; rate_error = ball[3]
    assert np.array_equal(ball, [.0001]*4) and thrust_error == .001 and rate_error == .0001
    theta = min(math.pi, ball[2]+rate_error*tau+allowance)
    acceleration = (thrust_error+(30+thrust_error)*min(2, theta))/physical[0]
    ep = ball[0]+ball[1]*tau+.5*acceleration*tau*tau+allowance*(1+tau)
    rows = np.array([r for r in source['points'] if q['request_time_s'] <= r[0] <= q['fixed_terminal_time_s']])
    assert len(rows) > 0
    held = np.asarray(q['deck_nodes'][0]); normal = point.rotate(held[6:10])[:, 2]
    normal_motion = np.max(np.abs((rows[:, 2:5]-held[:3])@normal))
    rotating = np.any(np.linalg.norm(rows[:, 12:15], axis=1) > rows[:, 18])
    path = np.zeros((n, 39)); terminal = np.zeros(42)
    for foot in range(4):
        arm = np.linalg.norm(physical[17+3*foot:20+3*foot]-physical[8:11])
        radius = np.linalg.norm(np.asarray(q['x0'][:3])-rows[:, 2:5], axis=1)+arm+uav[0]*tau
        displacement = np.max(ep+rows[:, 15]+2*math.sin(theta/2)*arm+2*np.sin(rows[:, 17]/2)*radius)
        if normal_motion > displacement and not rotating: continue
        speed = uav[0]+deck[0]+uav[2]*arm
        curvature = (deck[3]+deck[2]**2)*(radius.max()+speed*h/2)+2*deck[2]*speed+uav[1]+deck[1]+(uav[3]+uav[2]**2)*arm
        path[:, 5*foot] = (displacement+curvature*h*h/8)/.2+1e-7
        if normal_motion <= displacement:
            terminal[5*foot] = displacement/.2+1e-7
            terminal[20+foot] = displacement/.01+1e-7
    return path, terminal


def main():
    parser = argparse.ArgumentParser()
    for name in ('frozen', 'build', 'manifest', 'output'):
        parser.add_argument('--'+name, type=Path, required=True)
    args = parser.parse_args(); assert not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    variant = module('adjacent_variant', tests/'contact_variant_reservation_offline/test_variant_reservation_reference.py')
    guard = module('adjacent_guard', tests/'terminal_nmpc_offline/test_shrinking_curvature_reference.py')
    point = module('adjacent_point', tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py')
    cases = args.build/'cases'; manifest = read(args.manifest)
    qualification = read(args.build/'objective_preflight.json')
    assert qualification['pass'] and qualification['common_terminal_constraints']
    targets = []; max_seed_error = 0.
    for group in manifest['groups']:
        stem = group['target']; previous = group['ordered_request_names'][-2].removesuffix('_request.json')
        for suffix in ('request', 'witness'):
            assert (cases/f'prior_{stem}_{suffix}.json').read_bytes() == (cases/f'{previous}_{suffix}.json').read_bytes()
        q = read(cases/f'{stem}_request.json')['request']
        oldq = read(cases/f'prior_{stem}_request.json')['request']
        donor = read(cases/f'prior_{stem}_witness.json')
        n = q['active_steps']; p = np.asarray(q['physical33'])
        assert q['variant'] == oldq['variant'] == 2 and oldq['active_steps'] == n+1
        assert q['request_sequence'] == oldq['request_sequence']+1
        assert abs(q['request_time_s']-oldq['request_time_s']-.05) < 1e-10
        for key in ('physical33', 'fixed_terminal_time_s', 'expected_epoch', 'epoch_origin_s', 'provenance', 'prediction_contract'):
            assert q[key] == oldq[key]
        assert donor['raw'] == 0 and donor['candidate'] is not None
        prior = donor['attempts'][-1]['constraint_lower_bounds']
        z, u = np.asarray(donor['candidate']['z']), np.asarray(donor['candidate']['u'])
        oldd, newd = np.asarray(oldq['deck_nodes'][0]), np.asarray(q['deck_nodes'][0])
        saved = read(cases/f'{stem}_cold_seed.json')
        fields = stem.split('_')
        source = read(args.frozen/f'common_scene_{fields[3]}_tick_{fields[5]}.json')
        initial = np.asarray(read(cases/f'{stem}_coverage.json')['cells'][0]['left'])
        path, terminal = cold_seed(q, source, initial, point)
        max_seed_error = max(max_seed_error, variant.close(path, saved['path'], 1e-12), variant.close(terminal, saved['terminal'], 1e-12))
        cold_path = path.copy(); deltas = []
        for k in range(n):
            old = point.nominal(np.r_[z[k+1, :10], u[k+1], z[k+1, 10:], oldd, p])[0]
            new = point.nominal(np.r_[z[k+1, :10], u[k+1], z[k+1, 10:], newd, p])[0]
            delta = new-old; assert np.array_equal(delta[20:36], np.zeros(16))
            path[k] = np.maximum(path[k], np.maximum(0, np.asarray(prior['path'][k+1])+delta))
            deltas.append(delta)
        path[0, :20] = cold_path[0, :20]; path[0, 36:] = cold_path[0, 36:]
        old = variant.variant_terminal(point, z[n+1, :10], z[n+1, 10:], oldd, p, 2)
        new = variant.variant_terminal(point, z[n+1, :10], z[n+1, 10:], newd, p, 2)
        terminal = np.maximum(terminal, np.maximum(0, np.asarray(prior['terminal'])+new-old))
        path[1:, :20:5] = np.maximum(path[1:, :20:5], 1e-7)
        terminal[:20:5] = np.maximum(terminal[:20:5], 1e-7)
        assert np.isfinite(path).all() and np.isfinite(terminal).all()
        assert path.min() >= 0 and terminal.min() >= 0 and max(path.max(), terminal.max()) <= 1e12
        result = read(cases/f'{stem}_result.json')
        actual = result['attempts'][0]['constraint_lower_bounds']
        error = max(variant.close(path, actual['path'], 1e-10), variant.close(terminal, actual['terminal'], 1e-10))
        current_g = point.nominal(np.r_[q['x0'], q['previous_control'], q['previous_control'], newd, p])[0]
        targets.append(dict(stem=stem,active_steps=n,cold_seed_error=max_seed_error,transport_error=error,
                            original_immutable_foot0_residual=float(current_g[0]-prior['path'][1][0]),
                            repaired_immutable_foot0_residual=float(current_g[0]-path[0, 0]),
                            max_frame_difference=float(np.max(np.abs(deltas))),
                            first_state_rows_exact_current_cold=True,raw=result['raw']))
        assert current_g[0] >= path[0, 0]
    expected = sum(len(g['ordered_request_names']) for g in manifest['groups'])
    outer = args.output.with_name(args.output.stem+'_outer.json')
    variant.replay(argparse.Namespace(frozen=args.frozen,build=args.build,output=outer),expected_records=(expected,))
    replay = read(outer); assert replay['actual_bound'] == expected
    dense = scalar = attempts = 0; maximum = 0.; minimum_gap = float('inf')
    for request in sorted(cases.glob('method_*_request.json')):
        stem = request.name.removesuffix('_request.json'); q = read(request)['request']
        r = read(cases/f'{stem}_result.json'); w = read(cases/f'{stem}_witness.json')
        retained = read(cases/f'{stem}_retention.json')['dense_matrices']
        e = read(cases/f'{stem}_evaluation.json')
        assert e['status'] == 5 and e['complete_call_s'] <= .05
        assert w['negative_raw_gap_count'] == 0 and w['minimum_raw_gap_m'] >= 0
        c = w['candidate']; d = np.asarray(q['deck_nodes'][0]); p = np.asarray(q['physical33'])
        for k, z in enumerate(c['z']):
            z = np.asarray(z); control = c['u'][min(k, len(c['u'])-1)]
            h = point.nominal(np.r_[z[:10], control, z[10:], d, p])[0]
            minimum_gap = min(minimum_gap, float(h[:20:5].min()*.2)); assert h[:20:5].min() >= 0
        for attempt in r['attempts']:
            attempts += 1
            assert attempt['qp_conditional_prediction_correction'] == 0 and attempt['configured_max_iterations'] == 100
            for event in attempt['curvature_events']:
                assert event['valid'] and not event['failure_reason']
                if not retained:
                    assert not event['hessian_before'] and event['post_minimum_eigenvalue'] > event['rho']; scalar += 1; continue
                n = event['active_steps']
                for suffix, key in [('before', 'minimum_eigenvalue'), ('after', 'post_minimum_eigenvalue')]:
                    _, _, reference, _, _, _, defect = guard.assemble(event['hessian_'+suffix], event['dynamics_a'], event['dynamics_b'], n)
                    comparison = guard.strict(guard.matrix(event['reduced_'+suffix], 4*n, 4*n), reference)
                    assert comparison['pass'] and defect < 1e-12
                    maximum = max(maximum, comparison['maxabs_error']); spectrum = guard.classify(reference)
                    assert guard.strict(event[key], spectrum['minimum_eigenvalue'])['pass']
                    if suffix == 'before':
                        assert guard.strict(event['rho'], spectrum['rho'])['pass'] and event['projected'] == spectrum['projected']
                    else: assert spectrum['minimum_eigenvalue'] > spectrum['rho']
                dense += 1
    old_rejected = list(cases.glob('original_rejected_*.json'))
    if manifest['arm'] == 'impact_capture_only':
        assert not old_rejected
        old = None  # The original FULL/TRACKING cohorts contain the two real negative-gap fixtures.
    else:
        assert len(old_rejected) == 1
        old = read(old_rejected[0]); assert old['candidate'] is False and old['minimum_raw_gap_m'] < 0 and old['negative_raw_gap_count'] > 0
    result = dict(pass_=True,original_requests=expected,targets=targets,actual_bound=expected,
                  coverage_cells=replay['coverage_cells'],max_independent_error=replay['max_independent_error'],
                  dense_full_4N_events=dense,scalar_only_events=scalar,max_matrix_error=maximum,
                  min_independent_nominal_raw_gap_m=minimum_gap,attempts_cond_pred_corr_zero=attempts,
                  original_negative_gap_iterate_still_strictly_rejected=old,solver_called=False,
                  special_prefix_control=True,ordinary_build_verified=False,controller_unseen_test=False,
                  full_offline_achieved=False)
    args.output.open('x').write(json.dumps(result,indent=2)+'\n')
    print({k:v for k,v in result.items() if k not in ('targets','original_negative_gap_iterate_still_strictly_rejected')})


if __name__ == '__main__': main()
