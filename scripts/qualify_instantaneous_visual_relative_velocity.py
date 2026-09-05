#!/usr/bin/env python3
"""Qualify direct deck-minus-body velocity from frozen instantaneous visual flow."""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_corrected_oracle_runtime_camera_twist_decomposition as twist
import diagnose_corrected_pose_camera_twist_reference_point_consistency as reference
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as physical
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import qualify_causal_camera_linear_velocity_smoothing_fusion as source_check
import qualify_causal_vehicle_odometry_linear_velocity_extrapolator as predecessor
import validate_raw_visual_sensor_input_contract as sensor_contract
import validate_simulator_gt_velocity_capture as gt_contract
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix

PROVENANCE_MISMATCH = 'INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_PROVENANCE_MISMATCH'
DESIGN_SUPPORTED = 'INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_DESIGN_SUPPORTED'
NOT_SUPPORTED = 'INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_NOT_SUPPORTED'
HELDOUT_SUPPORTED = 'INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_SUPPORTED'
HELDOUT_NOT_SUPPORTED = 'INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_NOT_SUPPORTED'
HELDOUT_CAPTURE_FAILED = 'INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_CAPTURE_CONTRACT_FAILED'
HELDOUT_SUPPORT_FAILED = 'INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_SUPPORT_FAILED'
HELDOUT_PROVENANCE_FAILED = 'INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_PROVENANCE_MISMATCH'


def heldout_manifest_gates(manifest):
    return {
        'scenario': manifest.get('scenario') == 'rigid_body_motion',
        'seed': type(manifest.get('seed')) is int and manifest['seed'] == 1,
        'environment': manifest.get('environment') == 'marine',
        'clean_commit': manifest.get('git_dirty') is False and bool(manifest.get('git_commit')),
        **{name: manifest.get(name) is True for name in (
            'record_camera_debug', 'record_uav_gt_velocity', 'safety_passed',
            'planar_board_passed', 'dynamic_landing_window_truth_gate_passed')},
    }


def heldout_support_gate(count, failures):
    valid = all(type(value) is int and value >= 0 for value in failures.values())
    total = count + sum(failures.values()) if valid else 0
    retention = count / total if total > 0 else 0.
    return {'accepted_origins': count, 'upstream_failure_counts': failures,
            'input_count': total, 'retention': retention,
            'passed': bool(valid and count >= 500 and retention >= .99)}


def recover_relative_velocity(relative_camera_velocity, rotation_ned_camera, rotation_ned_body,
                              angular_velocity_body, camera_translation, motion_age_s):
    """Recover NED deck-minus-body velocity without any absolute linear velocity."""
    if not math.isfinite(motion_age_s) or motion_age_s < -1e-12 or motion_age_s > .020 + 1e-12:
        return None
    if (not instant._valid_rotation(rotation_ned_camera) or not instant._valid_rotation(rotation_ned_body)
            or not all(instant._finite3(value) for value in
                       (relative_camera_velocity, angular_velocity_body, camera_translation))):
        return None
    value = (np.asarray(rotation_ned_camera) @ np.asarray(relative_camera_velocity)
             + np.asarray(rotation_ned_body) @ np.cross(angular_velocity_body, camera_translation))
    return value if instant._finite3(value) else None


def relative_truth(deck, native, time_s):
    deck_sample = tracked.interpolate_truth(deck, time_s)
    native_result = physical.interpolate_native_gt_sample_strict(native, time_s)
    if deck_sample is None or native_result is None:
        return None
    body = native_result[0]
    velocity = reference.shift_point_velocity(
        body.body_velocity_ned_mps, quaternion_to_rotation_matrix(body.orientation_ned_frd_wxyz),
        body.angular_velocity_body_frd_radps, reference.BODY_ORIGIN_SHIFT_FRD_M)
    return np.asarray(deck_sample.linear_velocity) - velocity


def score_relative(records, deck, native, origin_count):
    records = sorted(records, key=lambda item: item[0])
    errors = []
    for time_s, velocity in records:
        truth = relative_truth(deck, native, time_s)
        if truth is not None:
            errors.append(float(np.linalg.norm((velocity - truth)[:2])))
    summary = source_check.scoring._summary(errors)
    blocks = []
    if len(errors) >= 5:
        for index, values in enumerate(np.array_split(np.asarray(errors), 5)):
            blocks.append({'block': index, 'count': len(values),
                           'rmse_mps': float(np.sqrt(np.mean(values**2)))})
    lag_scores = {}
    for lag in instant.baseline.LAG_GRID_S:
        lag_errors = []
        for time_s, velocity in records:
            truth = relative_truth(deck, native, time_s + lag)
            if truth is not None:
                lag_errors.append(float(np.linalg.norm((velocity - truth)[:2])))
        lag_scores[f'{lag:+.2f}'] = source_check.scoring._summary(lag_errors)['rms']
    available = [key for key, value in lag_scores.items() if value is not None]
    best = min(available, key=lambda key: lag_scores[key]) if available else None
    return {'quantity': 'deck_minus_body_velocity_local_ned', 'candidate_count': len(records),
            'coverage': len(records) / origin_count if origin_count else 0.,
            'gt_missing_count': len(records) - len(errors),
            'relative_velocity_rmse_mps': summary['rms'], 'relative_velocity_p95_mps': summary['p95'],
            'chronological_blocks': blocks,
            'worst_block_rmse_mps': max((item['rmse_mps'] for item in blocks), default=None),
            'lag_rmse_mps': lag_scores, 'best_lag_s': float(best) if best is not None else None,
            'best_lag_rmse_mps': lag_scores[best] if best is not None else None}


def quality_pass(score, failure_count):
    limits = {'relative_velocity_rmse_mps': .10, 'relative_velocity_p95_mps': .20,
              'worst_block_rmse_mps': .12}
    lag = score.get('best_lag_s')
    return bool(score['coverage'] >= .99 and score['gt_missing_count'] == 0 and failure_count == 0
                and all(score.get(key) is not None and math.isfinite(score[key]) and score[key] <= limit
                        for key, limit in limits.items())
                and lag is not None and math.isfinite(lag) and abs(lag) <= .05 + 1e-12)


def classify(provenance_pass, source_pass):
    return PROVENANCE_MISMATCH if not provenance_pass else DESIGN_SUPPORTED if source_pass else NOT_SUPPORTED


def evaluate(episode, held_out=False):
    manifest = episode / 'manifest.json'
    capture = {}
    if held_out:
        capture['manifest_gates'] = heldout_manifest_gates(json.loads(manifest.read_text()))
        if all(capture['manifest_gates'].values()):
            capture['raw_sensor'] = sensor_contract.evaluate_episode(episode)
            capture['native_gt'] = gt_contract.evaluate_episode(episode)
            # This legacy validator has a fixed design-role label; role is owned by this caller.
            capture['native_gt'].pop('held_out_accessed', None)
        if (not all(capture['manifest_gates'].values())
                or capture['raw_sensor']['conclusion'] != sensor_contract.PASS
                or capture['native_gt']['conclusion'] != gt_contract.CONTRACT_SUPPORTED):
            return {'episode': str(episode), 'held_out_accessed': True, 'capture_contract': capture,
                    'relative_velocity_scores': {'status': 'NOT_RUN_CAPTURE_GATE'},
                    'conclusion': HELDOUT_CAPTURE_FAILED}
    runtime = residual.generate_runtime_origins(episode)
    motion = instant.load_motion_release_support(episode)
    origins = runtime['origins']
    count = len(origins)
    if held_out:
        capture['origin_support'] = heldout_support_gate(count, runtime['failure_counts'])
        if not capture['origin_support']['passed']:
            return {'episode': str(episode), 'held_out_accessed': True, 'capture_contract': capture,
                    'relative_velocity_scores': {'status': 'NOT_RUN_SUPPORT_GATE'},
                    'conclusion': HELDOUT_SUPPORT_FAILED}
    translation = np.asarray(runtime['camera_translation'])
    rotation_body_camera = quaternion_to_rotation_matrix(runtime['camera_orientation'])
    relative_records, constructed = [], []
    failures = Counter()
    ages, pair_dt = [], []
    cancellation_max = 0.
    absolute_replay_max = 0.
    future_use_count = 0
    for rich in origins:
        origin = rich.origin
        time_s = origin.current_time_s
        receipt = motion['image_receipts'].get(instant._time_key(time_s))
        if receipt is None:
            failures['MISSING_IMAGE_RECEIPT'] += 1
            continue
        history = predecessor.select_causal_history(motion['samples'], time_s, receipt, 1)
        if not history:
            failures['MISSING_MOTION'] += 1
            continue
        latest = history[-1]
        future_use_count += int(latest.sample_time_s > time_s + 1e-12 or latest.effective_release_ns > receipt)
        system = instant.build_instantaneous_twist_system(
            origin.current_points_camera, origin.current_pose.tvec_camera_deck.reshape(3),
            origin.b0_previous_normalized, rich.current_normalized,
            time_s - origin.previous_time_s, rich.camera_twist.angular_velocity_camera_radps)
        solve = instant.solve_relative_deck_twist(*system) if system is not None else None
        if solve is None:
            failures['TWIST_CONSTRUCTION_OR_SOLVE'] += 1
            continue
        age = time_s - latest.sample_time_s
        relative = recover_relative_velocity(solve.relative_linear_velocity_camera_mps,
                                             rich.camera_twist.rotation_ned_camera,
                                             latest.rotation_ned_body, latest.angular_velocity_body_frd_radps,
                                             translation, age)
        if relative is None:
            failures['INVALID_OR_STALE_RELATIVE_OUTPUT'] += 1
            continue
        # Absolute velocity is used only below for the independent replay identity.
        absolute = instant.recover_deck_velocity_ned(solve.relative_linear_velocity_camera_mps,
                                                     rich.camera_twist.rotation_ned_camera,
                                                     rich.camera_twist.camera_velocity_ned_mps)
        cancellation_max = max(cancellation_max, float(np.linalg.norm(
            relative - (absolute - np.asarray(latest.velocity_ned_mps)))))
        absolute_replay_max = max(absolute_replay_max, float(np.linalg.norm(
            absolute - np.asarray(rich.b0_candidate.velocity_ned_mps))))
        relative_records.append((time_s, relative))
        constructed.append((rich, absolute))
        ages.append(age)
        pair_dt.append(time_s - origin.previous_time_s)

    # Only frozen runtime candidates reach the scoring pass; GT cannot alter them.
    support = audit.load_gt_vlp_mapper_support(episode, gt_topic=physical.NATIVE_GT_TOPIC)
    deck = instant.baseline.load_deck_truth(episode)
    b0_records, l0_records = [], []
    missing_gt = 0
    for rich, absolute in constructed:
        gt = physical.interpolate_native_gt_sample_strict(support['gt'], rich.origin.current_time_s)
        if gt is None:
            missing_gt += 1
            continue
        b0_records.append((rich, rich.camera_twist.camera_velocity_ned_mps))
        l0_records.append((rich, twist._corrected_camera_twist(gt[0], rotation_body_camera).camera_velocity_ned_mps))
    absolute_scores = {name: source_check.score_deck(records, deck, count, True)
                       for name, records in [('B0', b0_records), ('L0', l0_records)]}
    expected = json.loads((Path(__file__).resolve().parents[1] / 'docs/results' /
                          'CAUSAL_VEHICLE_ODOMETRY_LINEAR_VELOCITY_EXTRAPOLATOR_QUALIFICATION.json').read_text())
    replay = {}
    for name, old in [('B0', 'H0'), ('L0', 'L0')]:
        previous = expected['deck_velocity_scores'][old]
        replay[name] = 'NOT_APPLICABLE_NEW_EPISODE' if held_out else predecessor._metric_replay(
            absolute_scores[name]['metrics'], previous['horizontal_velocity_rmse_mps'],
            previous['horizontal_velocity_p95_mps'], previous['worst_block_rmse_mps'], previous['best_lag_s'])
    frame = audit.validate_gt_twist_frame(support['gt'])
    point = reference.qualify_reference_point_velocity(support['gt'])
    provenance = {'origin_count': count, 'baseline_replay': replay,
                  'absolute_replay_max_error_mps': absolute_replay_max,
                  'relative_cancellation_max_error_mps': cancellation_max,
                  'native_gt_frame': frame, 'reference_point': point, 'missing_gt': missing_gt}
    provenance['passed'] = bool((held_out or (count == 982 and all(replay.values()))) and missing_gt == 0
                                and frame.get('passed', False) and point.get('passed', False)
                                and absolute_replay_max <= 1e-12 and cancellation_max <= 1e-12)
    relative_scores = (score_relative(relative_records, deck, support['gt'], count)
                       if not held_out or provenance['passed'] else {'status': 'NOT_RUN_PROVENANCE_GATE'})
    passed = ('coverage' in relative_scores
              and quality_pass(relative_scores, sum(failures.values()) + future_use_count))
    result = {'schema_version': 1, 'episode': str(episode), 'plan_commit': '1e8fc4b' if held_out else '5a5f9f9',
            'generation_commit': json.loads(manifest.read_text())['git_commit'],
            'input_manifest_sha256': hashlib.sha256(manifest.read_bytes()).hexdigest(),
            'held_out_accessed': held_out, 'ground_truth_offline_only': True,
            'provenance': provenance, 'failures': dict(failures), 'future_use_count': future_use_count,
            'motion_age_s': source_check.scoring._summary(ages),
            'frame_pair_dt_s': source_check.scoring._summary(pair_dt),
            'image_receipt_age_s': {
                'status': 'NOT_MEASURED',
                'reason': 'rosbag storage timestamps and image simulation timestamps have no qualified clock mapping',
            },
            'absolute_provenance_scores': absolute_scores,
            'relative_velocity_scores': relative_scores, 'relative_source_pass': passed,
            'conclusion': classify(provenance['passed'], passed)}
    if held_out:
        result['capture_contract'] = capture
        result['conclusion'] = (HELDOUT_PROVENANCE_FAILED if not provenance['passed']
                                else HELDOUT_SUPPORTED if passed else HELDOUT_NOT_SUPPORTED)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', type=Path)
    parser.add_argument('--held-out', action='store_true', help='qualify the pre-registered prospective rigid-body capture')
    args = parser.parse_args()
    result = evaluate(args.episode, held_out=args.held_out)
    print(json.dumps(result, indent=2, allow_nan=False))
    return 2 if result['conclusion'] in (PROVENANCE_MISMATCH, HELDOUT_CAPTURE_FAILED,
                                       HELDOUT_SUPPORT_FAILED, HELDOUT_PROVENANCE_FAILED) else 0


if __name__ == '__main__':
    raise SystemExit(main())
