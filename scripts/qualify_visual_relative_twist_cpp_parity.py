#!/usr/bin/env python3
"""Replay frozen visual origins through the C++ camera-frame twist core."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np

import qualify_instantaneous_visual_relative_velocity as frozen

RESULTS = Path(__file__).resolve().parents[1] / 'docs/results'
PASS = 'VISUAL_RELATIVE_TWIST_CPP_STAGING_PARITY_PASS'


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def probe_input(origins):
    lines = []
    for rich in origins:
        origin = rich.origin
        values = [len(origin.current_points_camera), origin.current_time_s - origin.previous_time_s,
                  *origin.current_pose.tvec_camera_deck.reshape(3)]
        for point, previous, current in zip(origin.current_points_camera,
                                            origin.b0_previous_normalized, rich.current_normalized):
            values.extend([*point, *previous, *current])
        lines.append(' '.join(format(float(value), '.17g') for value in values))
    return '\n'.join(lines) + '\n'


def run_probe(probe, payload):
    return subprocess.run([str(probe.resolve())], input=payload, text=True,
                          capture_output=True, timeout=60, check=True).stdout.splitlines()


def self_test(probe):
    for payload in ('-1 .033 0 0 5\n', '4097 .033 0 0 5\n', '8 .033 0 0 5\n', 'bad\n'):
        result = subprocess.run([str(probe.resolve())], input=payload, text=True,
                                capture_output=True, timeout=10)
        assert result.returncode == 2, (payload, result)
    assert run_probe(probe, '0 .033 0 0 5\n') == ['INVALID']
    assert run_probe(probe, '') == []


def evaluate(episode, probe, held_out=False, design_result=None):
    # Held-out access is gated before opening its manifest or any sensor record.
    if held_out:
        if design_result is None:
            raise ValueError('held-out parity requires the successful design result')
        design = json.loads(design_result.read_text())
        if (design.get('conclusion') != PASS or design.get('held_out_accessed') is not False
                or design.get('probe_sha256') != digest(probe)
                or design.get('evaluator_sha256') != digest(__file__)):
            raise ValueError('design parity gate failed or executable/evaluator changed')
    expected_path = RESULTS / ('INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_QUALIFICATION.json'
                               if held_out else 'INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_QUALIFICATION.json')
    expected = json.loads(expected_path.read_text())
    if digest(episode / 'manifest.json') != expected['input_manifest_sha256']:
        raise ValueError('episode does not match the frozen manifest')
    original = frozen.evaluate(episode, held_out=held_out)
    expected_conclusion = frozen.HELDOUT_SUPPORTED if held_out else frozen.DESIGN_SUPPORTED
    if original['conclusion'] != expected_conclusion:
        raise ValueError('original source/provenance replay failed')
    for field in ('relative_velocity_rmse_mps', 'relative_velocity_p95_mps',
                  'worst_block_rmse_mps', 'best_lag_s'):
        if abs(original['relative_velocity_scores'][field] - expected['relative_velocity_scores'][field]) > 1e-9:
            raise ValueError('frozen source metric replay failed: ' + field)

    runtime = frozen.residual.generate_runtime_origins(episode)
    origins = runtime['origins']
    expected_count = 994 if held_out else 982
    if len(origins) != expected_count:
        raise ValueError('origin cohort mismatch')
    payload = probe_input(origins)
    output = run_probe(probe, payload)
    if len(output) != len(origins):
        raise ValueError('probe response count mismatch')
    motion = frozen.instant.load_motion_release_support(episode)
    differences, zero_differences, angular_differences, records = [], [], [], []
    failures = 0
    for rich, line in zip(origins, output):
        fields = line.split()
        if fields == ['INVALID']:
            failures += 1
            continue
        if len(fields) != 9 or fields[0] != 'OK':
            raise ValueError('malformed probe output')
        values = np.asarray([float(value) for value in fields[1:]])
        if not np.all(np.isfinite(values)) or values[6] != 6 or values[7] > 1e3:
            raise ValueError('invalid probe output')
        origin = rich.origin
        center = origin.current_pose.tvec_camera_deck.reshape(3)
        omega = rich.camera_twist.angular_velocity_camera_radps
        args = (origin.current_points_camera, center, origin.b0_previous_normalized,
                rich.current_normalized, origin.current_time_s - origin.previous_time_s)
        zero = frozen.instant.solve_relative_deck_twist(
            *frozen.instant.build_instantaneous_twist_system(*args, np.zeros(3)))
        compensated = frozen.instant.solve_relative_deck_twist(
            *frozen.instant.build_instantaneous_twist_system(*args, omega))
        if zero is None or compensated is None:
            raise ValueError('Python reference solve failed')
        zero_differences.append(float(np.linalg.norm(values[:3] - zero.relative_linear_velocity_camera_mps)))
        angular_differences.append(float(np.linalg.norm(values[3:6] + omega - compensated.angular_velocity_deck_camera_radps)))
        receipt = motion['image_receipts'][frozen.instant._time_key(origin.current_time_s)]
        latest = frozen.predecessor.select_causal_history(motion['samples'], origin.current_time_s, receipt, 1)[-1]
        recover_args = (rich.camera_twist.rotation_ned_camera, latest.rotation_ned_body,
                        latest.angular_velocity_body_frd_radps, runtime['camera_translation'],
                        origin.current_time_s - latest.sample_time_s)
        cpp = frozen.recover_relative_velocity(values[:3] + np.cross(omega, center), *recover_args)
        python = frozen.recover_relative_velocity(compensated.relative_linear_velocity_camera_mps, *recover_args)
        if cpp is None or python is None:
            raise ValueError('relative reconstruction failed')
        differences.append(float(np.linalg.norm((cpp - python)[:2])))
        records.append((origin.current_time_s, cpp))
    # Ground Truth is loaded only after every C++ candidate has been fixed.
    support = frozen.audit.load_gt_vlp_mapper_support(episode, gt_topic=frozen.physical.NATIVE_GT_TOPIC)
    deck = frozen.instant.baseline.load_deck_truth(episode)
    score = frozen.score_relative(records, deck, support['gt'], len(origins))
    summary = frozen.source_check.scoring._summary(differences)
    parity_pass = bool(summary['p95'] is not None and summary['p95'] <= 1e-6
                       and max(differences, default=float('inf')) <= 1e-5)
    source_pass = frozen.quality_pass(score, failures)
    lag_pass = score['best_lag_s'] == original['relative_velocity_scores']['best_lag_s']
    passed = parity_pass and source_pass and lag_pass
    return {'plan_commit': 'ffcbf12', 'held_out_accessed': held_out,
            'episode': str(episode), 'input_manifest_sha256': digest(episode / 'manifest.json'),
            'probe_sha256': digest(probe), 'evaluator_sha256': digest(__file__),
            'probe_input_sha256': hashlib.sha256(payload.encode()).hexdigest(),
            'design_result_sha256': digest(design_result) if held_out else None,
            'origin_count': len(origins), 'failure_count': failures,
            'original_qualification': original,
            'cpp_python_horizontal_difference_mps': summary,
            'cpp_python_horizontal_max_difference_mps': max(differences, default=None),
            'zero_gyro_linear_max_difference_mps': max(zero_differences, default=None),
            'compensated_angular_max_difference_radps': max(angular_differences, default=None),
            'relative_velocity_scores': score,
            'gates': {'parity': parity_pass, 'source': source_pass, 'lag': lag_pass},
            'conclusion': PASS if passed else 'VISUAL_RELATIVE_TWIST_CPP_STAGING_PARITY_FAIL'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', nargs='?', type=Path)
    parser.add_argument('--probe', required=True, type=Path)
    parser.add_argument('--held-out', action='store_true')
    parser.add_argument('--design-result', type=Path)
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args()
    if args.self_test:
        self_test(args.probe)
        return 0
    if args.episode is None:
        parser.error('episode required')
    result = evaluate(args.episode, args.probe, args.held_out, args.design_result)
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if result['conclusion'] == PASS else 2


if __name__ == '__main__':
    raise SystemExit(main())
