"""Independent original-input cold-branch/lower, full target rollout and 4N audit."""
import argparse
import importlib.util
import json
from pathlib import Path
import numpy as np


def module(name, path):
    s = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m); return m


def read(path):
    return json.loads(path.read_text())


def main():
    p = argparse.ArgumentParser()
    for name in ('build', 'frozen', 'manifest', 'output'):
        p.add_argument('--'+name, type=Path, required=True)
    a = p.parse_args(); assert not a.output.exists()
    tests = Path(__file__).resolve().parents[1]
    adjacent = module('scope_adjacent', tests/'contact_adjacent_reservation_offline/test_adjacent_reservation_reference.py')
    variant = module('scope_variant', tests/'contact_variant_reservation_offline/test_variant_reservation_reference.py')
    coverage = module('scope_coverage', tests/'contact_approach_offline/test_contact_approach_reference.py')
    guard = module('scope_guard', tests/'terminal_nmpc_offline/test_shrinking_curvature_reference.py')
    point = coverage.point; manifest = read(a.manifest)
    assert manifest['no_actual_prior_private_donor'] and manifest['all_actual_prior_requests_rejected']
    records = []; dense = cells = 0; maximum = matrix_error = 0.
    for i, group in enumerate(manifest['groups']):
        cases = a.build/f'scope_{i}'/'cases'; stem = group['target']
        q = read(cases/f'{stem}_request.json')['request']; r = read(cases/f'{stem}_result.json')
        e = read(cases/f'{stem}_evaluation.json'); w = read(cases/f'{stem}_witness.json')
        assert e['status'] == 5 and e['witness'] and e['complete_call_s'] <= .05 and r['raw'] == w['raw'] == 0
        assert w['kkt_max'] <= 1e-7 and w['minimum_raw_gap_m'] >= 0 and w['negative_raw_gap_count'] == 0
        for name in group['ordered_request_names'][:-1]:
            prior = read(cases/name.replace('_request', '_evaluation'))
            assert prior['status'] == 3 and not prior['witness'] and not prior['scope_fix_test_control']
        saved = read(cases/f'{stem}_cold_seed.json'); first = np.asarray(read(cases/f'{stem}_coverage.json')['cells'][0]['left'])
        source = read(a.frozen/f'common_scene_2_tick_{stem.split("_")[5]}.json')
        cold_path, cold_terminal = adjacent.cold_seed(q, source, first, point)
        maximum = max(maximum, variant.close(cold_path, saved['path'], 1e-12), variant.close(cold_terminal, saved['terminal'], 1e-12),
                      variant.close(saved['uav'], first[70:74], 0.), variant.close(saved['uav_motion'], first[82:86], 0.),
                      variant.close(saved['deck_motion'], first[86:90], 0.))
        assert not cold_path.any() and not cold_terminal.any()
        lower = r['attempts'][0].get('constraint_lower_bounds', dict(path=np.zeros_like(cold_path), terminal=np.zeros(42)))
        assert np.array_equal(lower['path'], cold_path) and np.array_equal(lower['terminal'], cold_terminal)
        old = read(a.frozen/f'{stem}_result.json'); old_lower = old['attempts'][1]['constraint_lower_bounds']
        old_lo = np.asarray(old_lower['terminal'])[:20:5]*.2
        old_hi = .01*(1-np.asarray(old_lower['terminal'])[20:24])
        # One exact gap enters both original inequalities; these seven large contradictions
        # concern the search lower, not the physical feasible set or a raw-status certificate.
        if q['active_steps'] >= 14:
            assert (old_lo > old_hi).any()
        final = w['attempts'][-1].get('constraint_lower_bounds', dict(path=np.zeros_like(cold_path), terminal=np.zeros(42)))
        new_lo = np.asarray(final['terminal'])[:20:5]*.2
        new_hi = .01*(1-np.asarray(final['terminal'])[20:24])
        assert np.all(new_lo <= new_hi)
        view = a.build/f'scope_{i}'/'target_reference_view'; (view/'cases').mkdir(parents=True)
        for path in cases.glob(stem+'_*'):
            if path.is_file(): (view/'cases'/path.name).symlink_to(path.resolve())
        outer = a.output.with_name(a.output.stem+f'_target_{i}.json')
        variant.replay(argparse.Namespace(build=view, frozen=a.frozen, output=outer), expected_records=(1,))
        replay = read(outer); assert replay['actual_bound'] == 1
        cells += replay['coverage_cells']; maximum = max(maximum, replay['max_independent_error'])
        d = np.asarray(q['deck_nodes'][0]); physical = np.asarray(q['physical33']); min_raw = float('inf')
        for k, z in enumerate(w['candidate']['z']):
            z = np.asarray(z); u = w['candidate']['u'][min(k, q['active_steps']-1)]
            gap = point.nominal(np.r_[z[:10], u, z[10:], d, physical])[0][:20:5]*.2
            assert gap.min() >= 0; min_raw = min(min_raw, float(gap.min()))
        for attempt in r['attempts']:
            assert attempt['qp_conditional_prediction_correction'] == 0 and attempt['configured_max_iterations'] == 100
            for event in attempt['curvature_events']:
                assert event['valid'] and not event['failure_reason']; n = event['active_steps']
                for suffix, key in [('before', 'minimum_eigenvalue'), ('after', 'post_minimum_eigenvalue')]:
                    _, _, ref, _, _, _, defect = guard.assemble(event['hessian_'+suffix], event['dynamics_a'], event['dynamics_b'], n)
                    comparison = guard.strict(guard.matrix(event['reduced_'+suffix], 4*n, 4*n), ref)
                    assert comparison['pass'] and defect < 1e-12; matrix_error = max(matrix_error, comparison['maxabs_error'])
                    spectrum = guard.classify(ref); assert guard.strict(event[key], spectrum['minimum_eigenvalue'])['pass']
                    if suffix == 'before':
                        assert guard.strict(event['rho'], spectrum['rho'])['pass'] and event['projected'] == spectrum['projected']
                    else: assert spectrum['minimum_eigenvalue'] > spectrum['rho']
                dense += 1
        records.append(dict(stem=stem,active_steps=q['active_steps'],complete_call_s=e['complete_call_s'],
                            original_gap_interval_empty=bool((old_lo > old_hi).any()),
                            final_gap_lower_m=new_lo.tolist(),final_gap_upper_m=new_hi.tolist(),
                            independently_computed_min_raw_gap_m=min_raw,first_actual_lower_all_zero=True))
    assert len(records) == 8
    result = dict(pass_=True,targets=8,coverage_cells=cells,max_independent_error=maximum,
                  dense_4N_events=dense,max_matrix_error=matrix_error,
                  all_original_requests_and_prefixes_required=True,solver_called=False,
                  no_physical_gate_relaxed=True,full_controller_matrix_qualified=False,records=records)
    a.output.open('x').write(json.dumps(result,indent=2)+'\n')
    print({k:v for k,v in result.items() if k != 'records'})


if __name__ == '__main__': main()
