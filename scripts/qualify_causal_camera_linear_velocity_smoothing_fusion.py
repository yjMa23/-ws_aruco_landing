#!/usr/bin/env python3
"""Offline qualification of frozen causal means and equal-weight PX4 velocity fusion."""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

import numpy as np

import audit_causal_current_camera_linear_velocity_sources as audit
import diagnose_corrected_oracle_runtime_camera_linear_velocity_source_requalification as scoring
import diagnose_corrected_oracle_runtime_camera_twist_decomposition as twist
import diagnose_corrected_pose_camera_twist_reference_point_consistency as reference
import diagnose_instantaneous_camera_twist_visual_velocity_residual_oracle as residual
import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as physical
import diagnose_tracked_board_optical_flow_velocity_error_source_oracle as tracked
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import qualify_causal_vehicle_odometry_linear_velocity_extrapolator as predecessor
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix

HISTORY_COUNTS = {'M3': 3, 'M5': 5, 'M9': 9}
CANDIDATES = (*HISTORY_COUNTS, 'F0')
PROVENANCE_MISMATCH = 'CAUSAL_CAMERA_LINEAR_SMOOTHING_FUSION_PROVENANCE_MISMATCH'
DESIGN_SUPPORTED = 'CAUSAL_CAMERA_LINEAR_SMOOTHING_FUSION_DESIGN_SUPPORTED'
NOT_SUPPORTED = 'CAUSAL_CAMERA_LINEAR_SMOOTHING_FUSION_NOT_SUPPORTED'


def construct_sources(samples, vlp_samples, time_s, receipt_ns, camera_translation):
    """Construct runtime-only camera-point velocities; no truth or scoring inputs."""
    if not math.isfinite(time_s):
        return {}, {name: 'INVALID_IMAGE_TIME' for name in CANDIDATES}
    history = predecessor.select_causal_history(samples, time_s, receipt_ns, 1)
    if not history or time_s - history[-1].sample_time_s > .020 + 1e-12:
        return {}, {name: 'VO_UNAVAILABLE_OR_STALE' for name in CANDIDATES}
    latest = history[-1]
    lever = latest.rotation_ned_body @ np.cross(latest.angular_velocity_body_frd_radps, camera_translation)
    age = time_s - latest.sample_time_s
    sources = {'H0': {'velocity': np.asarray(latest.velocity_ned_mps) + lever,
                      'latest_age_s': age, 'mean_age_s': age}}
    failures = {}
    for name, count in HISTORY_COUNTS.items():
        history = predecessor.select_causal_history(samples, time_s, receipt_ns, count)
        if not history:
            failures[name] = 'HISTORY_UNAVAILABLE'
        elif history[-1].sample_time_s - history[0].sample_time_s > .10 + 1e-12:
            failures[name] = 'HISTORY_SPAN_EXCEEDED'
        else:
            sources[name] = {
                'velocity': np.mean([item.velocity_ned_mps for item in history], axis=0) + lever,
                'latest_age_s': age,
                'mean_age_s': float(np.mean([time_s - item.sample_time_s for item in history])),
            }
    vlp = audit.select_latest_vlp(vlp_samples, time_s, receipt_ns)
    if (vlp is None or not math.isfinite(vlp.sample_time_s)
            or time_s - vlp.sample_time_s > .030 + 1e-12
            or not instant._finite3(vlp.velocity_ned_mps)):
        failures['F0'] = 'VLP_UNAVAILABLE_INVALID_OR_STALE'
    else:
        vlp_age = time_s - vlp.sample_time_s
        sources['VLP0'] = {'velocity': np.asarray(vlp.velocity_ned_mps) + lever,
                           'latest_age_s': vlp_age, 'mean_age_s': vlp_age}
        sources['F0'] = {'velocity': (sources['H0']['velocity'] + sources['VLP0']['velocity']) / 2,
                         'latest_age_s': max(age, vlp_age), 'mean_age_s': (age + vlp_age) / 2}
    return sources, failures


def error_correlation(vo_errors, vlp_errors):
    vo = np.asarray(vo_errors, dtype=float).reshape(-1, 2)
    vlp = np.asarray(vlp_errors, dtype=float).reshape(-1, 2)
    if vo.shape != vlp.shape:
        raise ValueError('paired error shape mismatch')
    correlations = [
        float(np.corrcoef(vo[:, axis], vlp[:, axis])[0, 1])
        if len(vo) >= 2 and np.std(vo[:, axis]) > 0 and np.std(vlp[:, axis]) > 0 else None
        for axis in range(2)
    ]
    return {'count': len(vo), 'pearson_xy': correlations,
            'vo_bias_xy_mps': np.mean(vo, axis=0).tolist() if len(vo) else None,
            'vlp_bias_xy_mps': np.mean(vlp, axis=0).tolist() if len(vo) else None,
            'difference_rms_mps': float(np.sqrt(np.mean(np.sum((vo - vlp)**2, axis=1)))) if len(vo) else None}


def score_deck(records, truth, origin_count, source_pass):
    if not source_pass:
        return {'status': 'NOT_RUN_SOURCE_GATE', 'passed': False}
    candidates = []
    solve_failures = 0
    for rich, velocity in records:
        candidate = residual._branch_candidate(
            rich.origin, velocity, rich.camera_twist.angular_velocity_camera_radps,
            rich.origin.b0_previous_normalized, rich.current_normalized,
            rich.camera_twist.rotation_ned_camera)
        if candidate is None:
            solve_failures += 1
        else:
            candidates.append(candidate)
    score = tracked.score_branch(candidates, truth, origin_count)
    failures = origin_count - len(records) + solve_failures
    return {'status': 'SCORED', 'metrics': score, 'failure_count': failures,
            'passed': scoring.deck_eligibility_pass(score, len(candidates) / origin_count if origin_count else 0., 0, failures)}


def select_candidate(qualified, source_rmse):
    names = [name for name in CANDIDATES if qualified.get(name, False)
             and source_rmse.get(name) is not None and math.isfinite(source_rmse[name])]
    if not names:
        return None
    minimum = min(source_rmse[name] for name in names)
    return next(name for name in names if source_rmse[name] <= minimum + 1e-6)


def classify(provenance_ok, selected):
    return PROVENANCE_MISMATCH if not provenance_ok else DESIGN_SUPPORTED if selected else NOT_SUPPORTED


def evaluate(episode):
    runtime = residual.generate_runtime_origins(episode)
    origins = runtime['origins']
    count = len(origins)
    motion = instant.load_motion_release_support(episode)
    support = audit.load_gt_vlp_mapper_support(episode, gt_topic=physical.NATIVE_GT_TOPIC)
    translation = np.asarray(runtime['camera_translation'], dtype=float)
    rotation_body_camera = quaternion_to_rotation_matrix(runtime['camera_orientation'])
    failures = {name: Counter() for name in CANDIDATES}
    constructed = []
    missing_receipt = 0
    # Freeze every runtime candidate before consulting any physical oracle value.
    for rich in origins:
        receipt = motion['image_receipts'].get(instant._time_key(rich.origin.current_time_s))
        if receipt is None:
            missing_receipt += 1
            continue
        sources, reasons = construct_sources(motion['samples'], support['vlp'],
                                            rich.origin.current_time_s, receipt, translation)
        for name, reason in reasons.items():
            failures[name][reason] += 1
        constructed.append((rich, sources))

    names = ('H0', *CANDIDATES, 'VLP0', 'L0')
    records = {name: [] for name in names}
    velocities = {name: [] for name in names}
    references = {name: [] for name in names}
    ages = {name: [] for name in names}
    mean_ages = {name: [] for name in names}
    vo_errors, vlp_errors = [], []
    missing_gt = 0
    h0_max_error = 0.
    for rich, sources in constructed:
        gt = physical.interpolate_native_gt_sample_strict(support['gt'], rich.origin.current_time_s)
        if gt is None:
            missing_gt += 1
            continue
        camera_gt = twist._corrected_camera_twist(gt[0], rotation_body_camera).camera_velocity_ned_mps
        sources['L0'] = {'velocity': camera_gt, 'latest_age_s': 0., 'mean_age_s': 0.}
        if 'H0' in sources:
            h0_max_error = max(h0_max_error, float(np.linalg.norm(
                sources['H0']['velocity'] - rich.camera_twist.camera_velocity_ned_mps)))
        if 'VLP0' in sources and 'H0' in sources:
            vo_errors.append((sources['H0']['velocity'] - camera_gt)[:2])
            vlp_errors.append((sources['VLP0']['velocity'] - camera_gt)[:2])
        for name, source in sources.items():
            velocity = np.asarray(source['velocity'], dtype=float)
            if not instant._finite3(velocity):
                if name in failures:
                    failures[name]['NONFINITE_OUTPUT'] += 1
                continue
            records[name].append((rich, velocity))
            velocities[name].append(velocity)
            references[name].append(camera_gt)
            ages[name].append(source['latest_age_s'])
            mean_ages[name].append(source['mean_age_s'])

    scores = {name: scoring._source_score(velocities[name], references[name], ages[name], count, 0)
              for name in names}
    truth = instant.baseline.load_deck_truth(episode)
    deck = {name: score_deck(records[name], truth, count, True) for name in ('H0', 'L0')}
    frame = audit.validate_gt_twist_frame(support['gt'])
    point = reference.qualify_reference_point_velocity(support['gt'])
    expected = json.loads((Path(__file__).resolve().parents[1] / 'docs/results' /
                          'CAUSAL_VEHICLE_ODOMETRY_LINEAR_VELOCITY_EXTRAPOLATOR_QUALIFICATION.json').read_text())
    replay = {}
    for name in ('H0', 'L0'):
        score = expected['deck_velocity_scores'][name]
        replay[name] = predecessor._metric_replay(
            deck[name]['metrics'], score['horizontal_velocity_rmse_mps'], score['horizontal_velocity_p95_mps'],
            score['worst_block_rmse_mps'], score['best_lag_s'])
    for key in ('horizontal_rmse_mps', 'horizontal_p95_mps'):
        replay['source_' + key] = (scores['H0'][key] is not None and
                                  abs(scores['H0'][key] - expected['source_scores']['H0'][key]) <= 1e-9)
    provenance = {'origin_count': count, 'missing_image_receipt': missing_receipt,
                  'missing_gt': missing_gt, 'frame': frame, 'reference_point': point,
                  'baseline_replay': replay, 'h0_runtime_max_error_mps': h0_max_error}
    provenance['passed'] = bool(count == 982 and missing_receipt == missing_gt == 0
                                and frame.get('passed', False) and point.get('passed', False)
                                and h0_max_error <= 1e-12 and all(replay.values())
                                and all(deck[name]['failure_count'] == 0 for name in ('H0', 'L0')))
    source_pass, qualified = {}, {}
    for name in CANDIDATES:
        score = scores[name]
        source_pass[name] = bool(scoring.source_quality_pass(score['coverage'], score['horizontal_rmse_mps'],
                                                          score['horizontal_p95_mps'], score['future_use_count'])
                                 and failures[name]['NONFINITE_OUTPUT'] == 0)
        if not provenance['passed']:
            deck[name] = {'status': 'NOT_RUN_PROVENANCE_GATE', 'passed': False}
        else:
            deck[name] = score_deck(records[name], truth, count, source_pass[name])
        qualified[name] = bool(source_pass[name] and deck[name]['passed'])
    selected = select_candidate(qualified, {name: scores[name]['horizontal_rmse_mps'] for name in CANDIDATES})
    manifest = episode / 'manifest.json'
    return {'schema_version': 1, 'episode': str(episode), 'plan_commit': '34cd261',
            'held_out_accessed': False, 'ground_truth_offline_only': True,
            'input_manifest_sha256': hashlib.sha256(manifest.read_bytes()).hexdigest(),
            'generation_commit': json.loads(manifest.read_text())['git_commit'],
            'provenance': provenance, 'source_scores': scores,
            'mean_history_age_s': {name: scoring._summary(mean_ages[name]) for name in names},
            'construction_failures': {name: dict(value) for name, value in failures.items()},
            'paired_source_errors': error_correlation(vo_errors, vlp_errors),
            'source_quality_pass': source_pass, 'deck_scores': deck, 'qualified': qualified,
            'selected_candidate': selected, 'conclusion': classify(provenance['passed'], selected)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', type=Path)
    result = evaluate(parser.parse_args().episode)
    print(json.dumps(result, indent=2, allow_nan=False))
    return 2 if result['conclusion'] == PROVENANCE_MISMATCH else 0


if __name__ == '__main__':
    raise SystemExit(main())
