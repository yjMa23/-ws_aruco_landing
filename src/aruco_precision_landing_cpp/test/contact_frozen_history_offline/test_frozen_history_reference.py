"""Replay original requests/coverage and full, unpruned T'H T independently."""
import argparse
from decimal import localcontext
import importlib.util
import json
from pathlib import Path

import numpy as np


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--frozen', type=Path, required=True)
    parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    assert not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    variant = module('frozen_variant_math', tests/'contact_variant_reservation_offline/test_variant_reservation_reference.py')
    guard = module('full_tangent_math', tests/'terminal_nmpc_offline/test_shrinking_curvature_reference.py')
    output = args.output
    args.output = output.with_name(output.stem+'_outer.json')
    expected = len(list(args.frozen.glob('*_request.json')))
    assert expected in (2, 121)
    # 必要排除须独立证明，不能把缺失solver结果直接跳过。
    vertical = module('frozen_vertical_math', tests/'contact_vertical_reachability_offline/test_coupled_reference.py')
    excluded = []
    for original in sorted(args.frozen.glob('*_request.json')):
        stem = original.name.removesuffix('_request.json')
        actual = args.build/'cases'/original.name
        assert actual.read_bytes() == original.read_bytes()
        evaluation = json.loads(actual.with_name(stem+'_evaluation.json').read_text())
        if evaluation['status'] != 2:
            continue
        assert stem in ('method_7_scene_3_tick_278_attempt_0','method_7_scene_3_tick_277_attempt_1','method_7_scene_3_tick_276_attempt_1','method_7_scene_3_tick_277_attempt_0')
        assert not actual.with_name(stem+'_result.json').exists()
        assert not actual.with_name(stem+'_witness.json').exists()
        bound = json.loads(actual.with_name(stem+'_vertical_bound.json').read_text())
        assert bound['valid'] and bound['applicable'] and not bound['not_excluded']
        with localcontext() as context:
            context.prec = 70
            required, velocity, reachable, separation = vertical.reference(
                json.loads(original.read_text())['request'], bound['initial_ball'],
                bound['terminal_ball'], bound['previous_thrust_error'], bound.get('previous_rate_error',.0001))
            assert vertical.D(bound['required']) <= required
            assert vertical.D(bound['terminal_velocity']) >= velocity
            assert vertical.D(bound['reachable']) >= reachable
            assert 0 < vertical.D(bound['separation']) <= separation
        excluded.append(dict(stem=stem, independent_separation=str(separation), actual=bound))
    assert len(excluded) in ((1,2,3,4) if expected==121 else (0,))
    replay_args = argparse.Namespace(**vars(args))
    if excluded:
        view = args.build/'solver_reference_view'
        (view/'cases').mkdir(parents=True, exist_ok=False)
        for path in (args.build/'cases').iterdir():
            if path.is_file() and not any(path.name.startswith(row['stem']+'_') for row in excluded):
                (view/'cases'/path.name).symlink_to(path.resolve())
        replay_args.build = view
    variant.replay(replay_args, expected_records=(expected-len(excluded),))
    count = 0
    maximum = 0.
    failures = []
    for path in sorted((args.build/'cases').glob('*_result.json')):
        result = json.loads(path.read_text())
        if result['failure_reason']:
            failures.append(dict(file=path.name, raw=result['raw'], reason=result['failure_reason']))
        for attempt in result['attempts']:
            for event in attempt['curvature_events']:
                assert event['valid'] and not event['failure_reason']
                n = event['active_steps']
                for suffix, minimum in [('before', 'minimum_eigenvalue'), ('after', 'post_minimum_eigenvalue')]:
                    _, _, reference, _, _, _, defect = guard.assemble(
                        event['hessian_'+suffix], event['dynamics_a'], event['dynamics_b'], n)
                    actual = guard.matrix(event['reduced_'+suffix], 4*n, 4*n)
                    comparison = guard.strict(actual, reference)
                    assert comparison['pass'] and defect < 1e-12
                    maximum = max(maximum, comparison['maxabs_error'])
                    spectrum = guard.classify(reference)
                    assert guard.strict(event[minimum], spectrum['minimum_eigenvalue'])['pass']
                    if suffix == 'before':
                        assert guard.strict(event['reduced_inf_norm'], spectrum['reduced_inf_norm'])['pass']
                        assert guard.strict(event['rho'], spectrum['rho'])['pass']
                        assert event['projected'] == spectrum['projected']
                        assert event['projected'] == (event[minimum] <= event['rho'])
                    else:
                        assert spectrum['minimum_eigenvalue'] > spectrum['rho']
                count += 1
    if args.frozen.name == 'tracking_only':
        # These are retained original failures; this check does not promote them to PASS.
        assert len(failures) == 20
        assert sum(row['raw'] == 4 for row in failures) == 0
        assert sum(row['raw'] == 0 for row in failures) == 20
        for scene, tick in enumerate((290, 292, 291, 290)):
            stem = f'method_5_scene_{scene}_tick_{tick}_attempt_0'
            original_n1 = json.loads((args.frozen/(stem+'_result.json')).read_text())
            assert original_n1['raw'] == 4 and original_n1['active_steps'] == 1
            assert (args.build/'cases'/(stem+'_witness.json')).is_file()
            assert not any(row['file'] == stem+'_result.json' for row in failures)
        repaired = 'method_6_scene_4_tick_276_attempt_0'
        original = json.loads((args.frozen/(repaired+'_result.json')).read_text())
        assert original['failure_reason'] == 'candidate contains raw negative support gap'
        assert (args.build/'cases'/(repaired+'_witness.json')).is_file()
        assert not any(row['file'] == repaired+'_result.json' for row in failures)
    result = dict(pass_=True, independent_full_tangent_events=count,
                  max_matrix_error=maximum, retained_original_failures=failures,
                  independently_excluded_original_failures=excluded,
                  solver_called=False, controller_unseen_test=False,
                  complete_offline_achieved=False)
    output.open('x').write(json.dumps(result, indent=2)+'\n')
    print('full tangent events', count, 'max error', maximum, 'retained failures', len(failures))


if __name__ == '__main__':
    main()
