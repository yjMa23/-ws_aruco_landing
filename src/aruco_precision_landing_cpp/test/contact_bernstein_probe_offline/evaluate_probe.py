"""Development GT regression and exact fixed-gate decision after full proof only."""
import argparse
import csv
from fractions import Fraction as F
import hashlib
import importlib.util
import json
import lzma
import os
from pathlib import Path
import sys
import numpy as np


def load(path):
    with (lzma.open(path, 'rt') if path.suffix == '.xz' else path.open()) as source:
        return json.load(source)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(path, value):
    with path.open('x') as target:
        json.dump(value, target, indent=2)
        target.write('\n')
        target.flush()
        os.fsync(target.fileno())


def runs(cells):
    """Exact unions of whole closed sufficient cells; no interpolation of the gate."""
    result = []
    for cell in cells:
        if not cell['ideal_cell_sufficient']:
            continue
        a, b = F(cell['start']), F(cell['end'])
        if result and result[-1][1] == a:
            result[-1][1] = b
        else:
            result.append([a, b])
    return result


def decision(cells, delay, tc):
    intervals = runs(cells)
    longest = max((b-a for a, b in intervals), default=F(0))
    remaining = max((max(F(0), b-max(a, delay)) for a, b in intervals), default=F(0))
    return dict(ideal_intervals_exact=[[str(x) for x in pair] for pair in intervals],
                longest_ideal_s=float(longest), longest_ideal_exact=str(longest),
                maximum_remaining_after_old_source_s=float(remaining),
                maximum_remaining_after_old_source_exact=str(remaining),
                old_source_delay_condition_retains_Tc=remaining >= tc,
                minimum_inside_gap_m=min(c['ideal_gap_budget_m'] for c in cells if c['inside_original_task']),
                not_actual_new_source_adoption=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    r = parser.parse_args().run.resolve()
    root = r.parents[1]
    assert load(r/'independent_math_report.json')['pass_math']
    assert load(r/'independent_math_actual.exit.json')['exit_code'] == 0
    protocol = load(r/'evaluation_protocol_before_execution.json')
    for path, digest in protocol['sha256'].items():
        assert sha(root/path) == digest, path
    old_test = root/'build/contact_lossless_proof_source_20261019/frozen_source/repo/src/aruco_precision_landing_cpp/test'
    sys.path.insert(0, str(old_test/'contact_joint_continuous_offline'))
    loader = importlib.util.spec_from_file_location('qualified_development_gt', old_test/'contact_joint_continuous_offline/evaluate_development.py')
    parent = importlib.util.module_from_spec(loader)
    loader.loader.exec_module(parent)
    from verify_continuous import scalar
    profiles = {row['episode']: row for row in csv.DictReader((r/'evaluation_inputs/canonical_profiles.csv').open())}
    names = load(r/'evaluation_inputs/prefixes.json')['episode_names']
    profile, job = profiles[names[0]], load(r/'evaluation_inputs/static_100.json')
    assert len(profiles) == 5 and all(p['split'] == 'development' for p in profiles.values())
    assert profile['scene'] == 'static'
    source = load(r/'protocol_before_implementation.json')
    delay = F(source['latency']['contact_lossless_proof_source_20261019']['whole_native_through_frame_flush_s'])
    tc = F(source['Tc_s'])
    result, exact_lengths = {}, {}
    with lzma.open(r/'geometry_native.jsonl.xz', 'rt') as raw:
        variants = [json.loads(line) for line in raw]
    out = r/'development_evaluation'
    out.mkdir()
    with lzma.open(out/'errors.csv.xz', 'xt', preset=1, newline='') as target:
        writer = csv.writer(target)
        writer.writerow(['variant', 'tau_exact', 'location', 'cell', 'inside_original_task', 'ideal_cell_sufficient']+
                        [key+str(a)+'_d'+str(d) for key in ['truth', 'mean', 'error', 'lower', 'upper'] for a in range(6) for d in range(3)]+
                        ['p_error_m', 'v_error_mps', 'SO3_error_rad', 'omega_error_radps', 'alpha_error_radps2']+
                        ['foot'+str(a)+'_gap_m' for a in range(4)]+['ideal_gap_budget_m'])
        for variant in variants:
            cells = variant['cells']
            counts = dict(points=0, error_interval_violations=0, four_ball_violations=0,
                          foot_budget_violations=0, ideal_false_safe=0)
            maximum, minimum = np.zeros((6, 3)), float('inf')
            queries = [(F(float(k/200)), 'node', min(k, 199)) for k in range(201)]
            queries += [((F(c['start'])+F(c['end']))/2, 'interior', k) for k, c in enumerate(cells)]
            for tau, location, k in queries:
                cell = cells[k]
                actual = parent.truth(profile, F(variant['origin'])+tau, job)
                mean = np.array([[float(v) for v in scalar(c, variant['origin'], tau)] for c in variant['curves']])
                error = actual-mean
                lower = np.array([[pair[0] for pair in axis] for axis in cell['axis_error']])
                upper = np.array([[pair[1] for pair in axis] for axis in cell['axis_error']])
                metrics, feet, alpha = parent.measure(mean, actual)
                foot = max(map(abs, feet))
                counts['points'] += 1
                counts['error_interval_violations'] += int(np.any(error < lower) or np.any(error > upper))
                counts['four_ball_violations'] += int(any(x > b for x, b in zip(metrics, cell['balls'])))
                counts['foot_budget_violations'] += int(foot > cell['ideal_gap_budget_m'])
                counts['ideal_false_safe'] += int(cell['ideal_cell_sufficient'] and foot >= .005)
                maximum = np.maximum(maximum, abs(error))
                minimum = min(minimum, float(np.minimum(error-lower, upper-error).min()))
                writer.writerow([variant['variant'], str(tau), location, k, cell['inside_original_task'], cell['ideal_cell_sufficient'],
                                 *actual.flat, *mean.flat, *error.flat, *lower.flat, *upper.flat,
                                 *metrics, alpha, *feet, cell['ideal_gap_budget_m']])
            assert counts['points'] == 401
            summary = decision(cells, delay, tc)
            exact_lengths[variant['variant']] = F(summary['longest_ideal_exact'])
            result[variant['variant']] = dict(counts=counts, maximum_abs_error=maximum.tolist(),
                minimum_error_slack_mixed_units=minimum, decision=summary)
        target.flush()
    with (out/'errors.csv.xz').open('rb') as target:
        os.fsync(target.fileno())
    improved = exact_lengths['certified_intersection'] > exact_lengths['original_taylor']
    report = dict(after_complete_math_pass=True, development_static_only=True, variants=result,
                  points=1203, strict_ideal_interval_improvement=improved,
                  stop_this_fixed_prototype_if_no_improvement=not improved,
                  old_source_delay_exact=str(delay), Tc_exact=str(tc), delay_plus_Tc_exact=str(delay+tc),
                  error_intervals_not_expanded=True, sampling_not_continuous_proof=True,
                  GT_evaluation_only=True, H_s=0, source_gate_pass=False,
                  not_actual_window_or_controller_or_contact_or_unseen_test=True)
    save(out/'report.json', report)
    print(json.dumps(report), flush=True)
    if any(value['counts'][key] for value in result.values() for key in value['counts'] if key != 'points'):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
