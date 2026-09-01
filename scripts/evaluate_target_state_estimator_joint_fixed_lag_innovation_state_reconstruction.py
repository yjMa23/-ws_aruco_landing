#!/usr/bin/env python3
"""Offline qualification of joint fixed-lag TargetStateEstimator state reconstruction.

Position coefficients are fitted only on the two frozen design episodes from accepted
production Kalman-filter position innovations. Velocity coefficients are inherited
unchanged from the previously frozen fixed-lag reconstruction. Ground Truth is used
only for offline fitting targets/scoring and never for candidate runtime features.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from analyze_causal_fixed_lag_innovation_reconstruction import (
    FROZEN_W_OLD,
    FROZEN_W_RECENT,
    FixedLagFit,
    build_causal_history_index,
    fit_fixed_lag_coefficients,
    load_episode_context,
    two_bin_feature,
)
from analyze_causal_relative_velocity_innovation_lead import (
    STATUS_UPDATED,
    finite,
    load_replay_events,
    summary,
)
from analyze_readiness_break_local_dynamics import interpolate_physical
from analyze_readiness_relative_mpc_oracle_decomposition import SampleInput
from analyze_target_state_estimator_process_noise import (
    TargetEstimatorReplay,
    load_bag as load_estimator_replay_bag,
)
from diagnose_landing_window_multi_channel_false_safe import (
    load_source_states,
    nearest_by_time,
    physical_local_xy,
)
from evaluate_dynamic_landing_window_truth_gate import (
    ENTER_HORIZONTAL_ERROR_M,
    ENTER_RELATIVE_SPEED_MPS,
    REQUIRED_DWELL_S,
    evaluate_episode as evaluate_original_truth_gate,
)
from evaluate_fixed_lag_landing_window_relative_speed_veto import score_transition_truth

EXIT_HORIZONTAL_ERROR_M = 0.25
EXIT_RELATIVE_SPEED_MPS = 0.25
HORIZONTAL_ERROR_BIT = 1 << 4
RELATIVE_SPEED_BIT = 1 << 5
TARGET_BITS = HORIZONTAL_ERROR_BIT | RELATIVE_SPEED_BIT
MAX_CONTROL_GAP_S = 0.10
TIME_TOLERANCE_S = 1.0e-9
EXACT_REPLAY_TOLERANCE = 1.0e-9
TRANSITION_MATCH_TOLERANCE_S = 0.15
MIN_AVAILABILITY = 0.95
MAX_POSITION_P95_RATIO = 0.90
MAX_AGGREGATE_POSITION_RMSE_RATIO = 0.90
MAX_VELOCITY_P95_RATIO = 1.10
MAX_AGGREGATE_FALSE_REJECT = 0.15
MAX_EPISODE_FALSE_REJECT = 0.25

DESIGN_EPISODES = frozenset({"combined_s1", "rigid_body_motion_s1"})
HELD_OUT_EPISODES = frozenset(
    {"combined_s2", "combined_s3", "rigid_body_motion_s2", "rigid_body_motion_s3"}
)

SUPPORTED = (
    "TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_"
    "SUPPORTED_FOR_SHADOW_DESIGN"
)
NOT_SUPPORTED = (
    "TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED"
)


@dataclass(frozen=True)
class PositionInnovationEvent:
    sequence: int
    bag_time_s: float
    receipt_time_s: float
    sample_time_s: float
    status: int
    estimate_valid: bool
    correction_x: float | None
    correction_y: float | None
    correction_valid: bool


@dataclass(frozen=True)
class CandidateSample:
    source: SampleInput
    position_valid: bool
    velocity_valid: bool
    joint_valid: bool
    position_correction_n_m: float
    position_correction_e_m: float
    velocity_correction_n_mps: float
    velocity_correction_e_mps: float
    baseline_deck_position_error_m: float | None
    candidate_deck_position_error_m: float | None
    baseline_deck_velocity_error_mps: float | None
    candidate_deck_velocity_error_mps: float | None
    candidate_relative_error_m: float
    candidate_relative_speed_mps: float


@dataclass(frozen=True)
class ReplayResult:
    open_transition_times_s: tuple[float, ...]
    longest_satisfied_dwell_s: float


def fraction(numerator: int, denominator: int) -> float | None:
    return numerator / denominator if denominator else None


def rmse(values: Sequence[float]) -> float | None:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    if not clean:
        return None
    return math.sqrt(sum(value * value for value in clean) / len(clean))


def percentile(values: Sequence[float], probability: float) -> float | None:
    clean = sorted(float(value) for value in values if math.isfinite(float(value)))
    if not clean:
        return None
    return float(np.percentile(np.asarray(clean, dtype=float), 100.0 * probability))


def episode_name(path: Path) -> str:
    return path.parent.name if path.name == "bag" else path.name


def position_fit_json(fit: FixedLagFit) -> dict[str, Any]:
    return {
        "identifiable": fit.identifiable,
        "row_count": fit.row_count,
        "rank": fit.rank,
        "singular_values": list(fit.singular_values),
        "condition_number": fit.condition_number,
        "w_p_recent": fit.w_recent,
        "w_p_old": fit.w_old,
        "design_residual_rmse_m": fit.residual_rmse_mps,
        "design_residual_p95_abs_m": fit.residual_p95_mps,
    }


def extract_position_innovation_events(
    bag: Path,
) -> tuple[list[PositionInnovationEvent], dict[str, Any]]:
    records, _truth = load_estimator_replay_bag(bag)
    timing_events = load_replay_events(bag)
    if len(records) != len(timing_events):
        raise RuntimeError(f"{bag}: replay record/timing event count mismatch")

    estimator = TargetEstimatorReplay(1.0)
    output: list[PositionInnovationEvent] = []
    status_mismatch = 0
    position_max_error = 0.0
    velocity_max_error = 0.0

    for record, timing in zip(records, timing_events):
        if record.sequence != timing.sequence:
            raise RuntimeError(f"{bag}: replay sequence mismatch")
        if abs(record.receipt_time_s - timing.receipt_time_s) > 1.0e-9:
            raise RuntimeError(f"{bag}: replay receipt-time mismatch")
        if abs(record.sample_time_s - timing.sample_time_s) > 1.0e-9:
            raise RuntimeError(f"{bag}: replay sample-time mismatch")

        predicted_xy: np.ndarray | None = None
        if estimator.initialized:
            dt_s = record.sample_time_s - estimator.state_time
            if (
                math.isfinite(dt_s)
                and dt_s >= estimator.minimum_sample_dt
                and dt_s <= estimator.reinitialize_gap
            ):
                predicted_xy = estimator.state[:2] + dt_s * estimator.state[3:5]

        status, position, velocity = estimator.update(record.measurement, record.sample_time_s)
        status_mismatch += int(status != record.recorded_status)
        if record.recorded_estimate_valid:
            position_max_error = max(
                position_max_error,
                float(np.max(np.abs(position - record.recorded_position))),
            )
            velocity_max_error = max(
                velocity_max_error,
                float(np.max(np.abs(velocity - record.recorded_velocity))),
            )

        correction_x: float | None = None
        correction_y: float | None = None
        correction_valid = False
        if status == STATUS_UPDATED and predicted_xy is not None:
            innovation = record.measurement[:2] - predicted_xy
            if np.isfinite(innovation).all():
                correction_x = float(innovation[0])
                correction_y = float(innovation[1])
                correction_valid = True

        output.append(
            PositionInnovationEvent(
                sequence=record.sequence,
                bag_time_s=timing.bag_time_s,
                receipt_time_s=record.receipt_time_s,
                sample_time_s=record.sample_time_s,
                status=status,
                estimate_valid=record.recorded_estimate_valid,
                correction_x=correction_x,
                correction_y=correction_y,
                correction_valid=correction_valid,
            )
        )

    exact = {
        "record_count": len(records),
        "status_mismatch_count": status_mismatch,
        "recorded_position_max_abs_error": position_max_error,
        "recorded_velocity_max_abs_error": velocity_max_error,
    }
    exact["pass"] = bool(
        status_mismatch == 0
        and position_max_error <= EXACT_REPLAY_TOLERANCE
        and velocity_max_error <= EXACT_REPLAY_TOLERANCE
    )
    return output, exact


def build_context(bag: Path) -> dict[str, Any]:
    velocity_context = load_episode_context(bag, event_time_source="receipt")
    position_events, exact = extract_position_innovation_events(bag)
    position_index = build_causal_history_index(position_events, "receipt")
    position_features = {
        sample.row_index: two_bin_feature(
            sample,
            position_index,
            velocity_context["query_times"][sample.row_index],
            availability_time_s=sample.time_s,
        )
        for sample in velocity_context["samples"]
    }
    deck_states, _uav_states, local_origin = load_source_states(bag)
    return {
        **velocity_context,
        "position_events": position_events,
        "position_features": position_features,
        "exact_replay": exact,
        "deck_states": deck_states,
        "local_origin": local_origin,
    }


def deck_truth_and_estimate(
    context: dict[str, Any], sample: SampleInput
) -> tuple[Any, Any, float, float] | None:
    deck_estimate = nearest_by_time(context["deck_states"], sample.time_s)
    deck_truth = interpolate_physical(context["physical_deck"], sample.time_s)
    if deck_estimate is None or deck_truth is None:
        return None
    truth_n, truth_e = physical_local_xy(deck_truth, context["local_origin"])
    values = (
        deck_estimate.position_n,
        deck_estimate.position_e,
        truth_n,
        truth_e,
        deck_truth.velocity_north_mps,
        deck_truth.velocity_east_mps,
    )
    if not finite(values):
        return None
    return deck_estimate, deck_truth, truth_n, truth_e


def build_position_design(
    contexts: Sequence[dict[str, Any]],
) -> tuple[list[list[float]], list[float], dict[str, int]]:
    matrix: list[list[float]] = []
    targets: list[float] = []
    counts: dict[str, int] = {}
    for context in contexts:
        name = str(context["episode"])
        if name not in DESIGN_EPISODES:
            raise ValueError(f"non-design episode entered position fit: {name}")
        count = 0
        for sample in context["samples"]:
            feature = context["position_features"][sample.row_index]
            if not feature.valid:
                continue
            paired = deck_truth_and_estimate(context, sample)
            if paired is None:
                continue
            deck_estimate, _deck_truth, truth_n, truth_e = paired
            residual_n = truth_n - deck_estimate.position_n
            residual_e = truth_e - deck_estimate.position_e
            values = (
                feature.recent_x,
                feature.old_x,
                feature.recent_y,
                feature.old_y,
                residual_n,
                residual_e,
            )
            if not finite(values):
                continue
            matrix.extend(
                [[feature.recent_x, feature.old_x], [feature.recent_y, feature.old_y]]
            )
            targets.extend([residual_n, residual_e])
            count += 2
        counts[name] = count
    return matrix, targets, counts


def position_correction(feature: Any, fit: FixedLagFit) -> tuple[bool, float, float]:
    if not feature.valid or not fit.identifiable or fit.w_recent is None or fit.w_old is None:
        return False, 0.0, 0.0
    north = fit.w_recent * feature.recent_x + fit.w_old * feature.old_x
    east = fit.w_recent * feature.recent_y + fit.w_old * feature.old_y
    if not finite((north, east)):
        raise ValueError("nonfinite position fixed-lag correction")
    return True, north, east


def velocity_correction(feature: Any) -> tuple[bool, float, float]:
    if not feature.valid:
        return False, 0.0, 0.0
    north = FROZEN_W_RECENT * feature.recent_x + FROZEN_W_OLD * feature.old_x
    east = FROZEN_W_RECENT * feature.recent_y + FROZEN_W_OLD * feature.old_y
    if not finite((north, east)):
        raise ValueError("nonfinite velocity fixed-lag correction")
    return True, north, east


def build_candidate_samples(context: dict[str, Any], fit: FixedLagFit) -> list[CandidateSample]:
    output: list[CandidateSample] = []
    for sample in context["samples"]:
        p_feature = context["position_features"][sample.row_index]
        v_feature = context["features"][sample.row_index]
        p_valid, p_n, p_e = position_correction(p_feature, fit)
        v_valid, v_n, v_e = velocity_correction(v_feature)
        joint_valid = bool(p_valid and v_valid)

        baseline_position_error: float | None = None
        candidate_position_error: float | None = None
        baseline_velocity_error: float | None = None
        candidate_velocity_error: float | None = None
        paired = deck_truth_and_estimate(context, sample)
        if paired is not None:
            deck_estimate, deck_truth, truth_n, truth_e = paired
            baseline_position_error = math.hypot(
                deck_estimate.position_n - truth_n,
                deck_estimate.position_e - truth_e,
            )
            candidate_position_error = math.hypot(
                deck_estimate.position_n + (p_n if p_valid else 0.0) - truth_n,
                deck_estimate.position_e + (p_e if p_valid else 0.0) - truth_e,
            )
            baseline_velocity_error = math.hypot(
                sample.estimated_deck_vx - deck_truth.velocity_north_mps,
                sample.estimated_deck_vy - deck_truth.velocity_east_mps,
            )
            candidate_velocity_error = math.hypot(
                sample.estimated_deck_vx + (v_n if v_valid else 0.0)
                - deck_truth.velocity_north_mps,
                sample.estimated_deck_vy + (v_e if v_valid else 0.0)
                - deck_truth.velocity_east_mps,
            )

        candidate_ex = sample.estimated_ex + (p_n if joint_valid else 0.0)
        candidate_ey = sample.estimated_ey + (p_e if joint_valid else 0.0)
        candidate_rvx = sample.estimated_rvx + (v_n if joint_valid else 0.0)
        candidate_rvy = sample.estimated_rvy + (v_e if joint_valid else 0.0)
        output.append(
            CandidateSample(
                source=sample,
                position_valid=p_valid,
                velocity_valid=v_valid,
                joint_valid=joint_valid,
                position_correction_n_m=p_n,
                position_correction_e_m=p_e,
                velocity_correction_n_mps=v_n,
                velocity_correction_e_mps=v_e,
                baseline_deck_position_error_m=baseline_position_error,
                candidate_deck_position_error_m=candidate_position_error,
                baseline_deck_velocity_error_mps=baseline_velocity_error,
                candidate_deck_velocity_error_mps=candidate_velocity_error,
                candidate_relative_error_m=math.hypot(candidate_ex, candidate_ey),
                candidate_relative_speed_mps=math.hypot(candidate_rvx, candidate_rvy),
            )
        )
    return output


def replay_window(samples: Sequence[CandidateSample], use_candidate: bool) -> ReplayResult:
    window_open = False
    satisfied_since: float | None = None
    previous_time: float | None = None
    longest = 0.0
    transitions: list[float] = []
    for item in samples:
        sample = item.source
        if previous_time is not None:
            if sample.time_s < previous_time - TIME_TOLERANCE_S:
                raise ValueError("candidate samples must be monotonic")
            if sample.time_s - previous_time > MAX_CONTROL_GAP_S + TIME_TOLERANCE_S:
                window_open = False
                satisfied_since = None
        previous_time = sample.time_s

        error_m = math.hypot(sample.estimated_ex, sample.estimated_ey)
        speed_mps = math.hypot(sample.estimated_rvx, sample.estimated_rvy)
        if use_candidate and item.joint_valid:
            error_m = item.candidate_relative_error_m
            speed_mps = item.candidate_relative_speed_mps

        error_limit = EXIT_HORIZONTAL_ERROR_M if window_open else ENTER_HORIZONTAL_ERROR_M
        speed_limit = EXIT_RELATIVE_SPEED_MPS if window_open else ENTER_RELATIVE_SPEED_MPS
        non_target_reject = bool(sample.reject_mask & ~TARGET_BITS)
        rejected = bool(
            non_target_reject or error_m > error_limit or speed_mps > speed_limit
        )
        if rejected:
            window_open = False
            satisfied_since = None
            continue
        if satisfied_since is None:
            satisfied_since = sample.time_s
        dwell = max(0.0, sample.time_s - satisfied_since)
        longest = max(longest, dwell)
        if not window_open and dwell + TIME_TOLERANCE_S >= REQUIRED_DWELL_S:
            window_open = True
            transitions.append(sample.time_s)
    return ReplayResult(tuple(transitions), longest)


def transition_match(recorded: Sequence[float], replayed: Sequence[float]) -> bool:
    if len(recorded) != len(replayed):
        return False
    return all(
        abs(float(left) - float(right)) <= TRANSITION_MATCH_TOLERANCE_S
        for left, right in zip(recorded, replayed)
    )


def score_episode(context: dict[str, Any], fit: FixedLagFit) -> dict[str, Any]:
    bag = Path(context["bag"])
    candidates = build_candidate_samples(context, fit)
    availability = sum(int(item.joint_valid) for item in candidates)

    baseline_position = [
        float(item.baseline_deck_position_error_m)
        for item in candidates
        if item.joint_valid and item.baseline_deck_position_error_m is not None
    ]
    candidate_position = [
        float(item.candidate_deck_position_error_m)
        for item in candidates
        if item.joint_valid and item.candidate_deck_position_error_m is not None
    ]
    baseline_velocity = [
        float(item.baseline_deck_velocity_error_mps)
        for item in candidates
        if item.joint_valid and item.baseline_deck_velocity_error_mps is not None
    ]
    candidate_velocity = [
        float(item.candidate_deck_velocity_error_mps)
        for item in candidates
        if item.joint_valid and item.candidate_deck_velocity_error_mps is not None
    ]

    baseline_p95 = percentile(baseline_position, 0.95)
    candidate_p95 = percentile(candidate_position, 0.95)
    baseline_velocity_p95 = percentile(baseline_velocity, 0.95)
    candidate_velocity_p95 = percentile(candidate_velocity, 0.95)
    position_p95_ratio = None
    if baseline_p95 is not None and candidate_p95 is not None and baseline_p95 > 0.0:
        position_p95_ratio = candidate_p95 / baseline_p95
    velocity_p95_ratio = None
    if (
        baseline_velocity_p95 is not None
        and candidate_velocity_p95 is not None
        and baseline_velocity_p95 > 0.0
    ):
        velocity_p95_ratio = candidate_velocity_p95 / baseline_velocity_p95

    baseline_replay = replay_window(candidates, False)
    candidate_replay = replay_window(candidates, True)
    original = evaluate_original_truth_gate(bag)
    recorded_times = [float(item["open_time_s"]) for item in original["transitions"]]
    baseline_contract = transition_match(recorded_times, baseline_replay.open_transition_times_s)
    true_count, false_count, transition_details = score_transition_truth(
        bag, candidate_replay.open_transition_times_s
    )
    original_true = int(original["online_open_transition_count"]) - int(
        original["false_open_transition_count"]
    )
    retention = None
    if original_true > 0:
        retention = min(true_count, original_true) / original_true

    true_safe_evaluable = 0
    false_reject = 0
    position_false_reject = 0
    velocity_false_reject = 0
    joint_false_reject = 0
    for item in candidates:
        sample = item.source
        if not item.joint_valid:
            continue
        non_target_clear = (sample.reject_mask & ~TARGET_BITS) == 0
        truth_safe = bool(
            math.hypot(sample.truth_ex, sample.truth_ey) <= ENTER_HORIZONTAL_ERROR_M
            and math.hypot(sample.truth_rvx, sample.truth_rvy) <= ENTER_RELATIVE_SPEED_MPS
        )
        if non_target_clear and truth_safe:
            true_safe_evaluable += 1
            position_bad = item.candidate_relative_error_m > ENTER_HORIZONTAL_ERROR_M
            velocity_bad = item.candidate_relative_speed_mps > ENTER_RELATIVE_SPEED_MPS
            false_reject += int(position_bad or velocity_bad)
            position_false_reject += int(position_bad)
            velocity_false_reject += int(velocity_bad)
            joint_false_reject += int(position_bad and velocity_bad)

    return {
        "bag": str(bag),
        "episode": str(context["episode"]),
        "sample_count": len(candidates),
        "exact_baseline_estimator_replay": context["exact_replay"],
        "candidate_valid_count": availability,
        "candidate_availability_fraction": fraction(availability, len(candidates)),
        "baseline_position_error_m": {
            "mean": (sum(baseline_position) / len(baseline_position)) if baseline_position else None,
            "rmse": rmse(baseline_position),
            "p95": baseline_p95,
        },
        "candidate_position_error_m": {
            "mean": (sum(candidate_position) / len(candidate_position)) if candidate_position else None,
            "rmse": rmse(candidate_position),
            "p95": candidate_p95,
        },
        "position_p95_ratio": position_p95_ratio,
        "baseline_velocity_error_mps": {
            "mean": (sum(baseline_velocity) / len(baseline_velocity)) if baseline_velocity else None,
            "rmse": rmse(baseline_velocity),
            "p95": baseline_velocity_p95,
        },
        "candidate_velocity_error_mps": {
            "mean": (sum(candidate_velocity) / len(candidate_velocity)) if candidate_velocity else None,
            "rmse": rmse(candidate_velocity),
            "p95": candidate_velocity_p95,
        },
        "velocity_p95_ratio": velocity_p95_ratio,
        "baseline_landing_window_replay_contract": {
            "recorded_open_transition_times_s": recorded_times,
            "replayed_open_transition_times_s": list(baseline_replay.open_transition_times_s),
            "pass": baseline_contract,
        },
        "candidate_landing_window": {
            "open_transition_times_s": list(candidate_replay.open_transition_times_s),
            "longest_satisfied_dwell_s": candidate_replay.longest_satisfied_dwell_s,
            "GT_true_open_transition_count": true_count,
            "GT_false_open_transition_count": false_count,
            "GT_valid_production_open_retention_fraction": retention,
            "transitions": transition_details,
        },
        "true_safe_false_reject": {
            "evaluable_count": true_safe_evaluable,
            "count": false_reject,
            "fraction": fraction(false_reject, true_safe_evaluable),
            "position_channel_count": position_false_reject,
            "velocity_channel_count": velocity_false_reject,
            "both_channels_count": joint_false_reject,
        },
    }


def validate_exact_replay(contexts: Sequence[dict[str, Any]]) -> bool:
    return all(bool(context["exact_replay"]["pass"]) for context in contexts)


def held_out_state_gate(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    availability_pass = all(
        item["candidate_availability_fraction"] is not None
        and float(item["candidate_availability_fraction"]) >= MIN_AVAILABILITY
        for item in episodes
    )
    p95_pass = all(
        item["position_p95_ratio"] is not None
        and float(item["position_p95_ratio"]) <= MAX_POSITION_P95_RATIO
        for item in episodes
    )
    mean_improves = all(
        item["candidate_position_error_m"]["mean"] is not None
        and item["baseline_position_error_m"]["mean"] is not None
        and float(item["candidate_position_error_m"]["mean"])
        < float(item["baseline_position_error_m"]["mean"])
        for item in episodes
    )
    velocity_pass = all(
        item["velocity_p95_ratio"] is not None
        and float(item["velocity_p95_ratio"]) <= MAX_VELOCITY_P95_RATIO
        for item in episodes
    )

    baseline_sq: list[float] = []
    candidate_sq: list[float] = []
    for item in episodes:
        count = int(item["candidate_valid_count"])
        baseline_rmse = item["baseline_position_error_m"]["rmse"]
        candidate_rmse = item["candidate_position_error_m"]["rmse"]
        if count > 0 and baseline_rmse is not None and candidate_rmse is not None:
            baseline_sq.extend([float(baseline_rmse) ** 2] * count)
            candidate_sq.extend([float(candidate_rmse) ** 2] * count)
    aggregate_ratio = None
    if baseline_sq and candidate_sq:
        aggregate_baseline = math.sqrt(sum(baseline_sq) / len(baseline_sq))
        aggregate_candidate = math.sqrt(sum(candidate_sq) / len(candidate_sq))
        if aggregate_baseline > 0.0:
            aggregate_ratio = aggregate_candidate / aggregate_baseline
    aggregate_pass = bool(
        aggregate_ratio is not None and aggregate_ratio <= MAX_AGGREGATE_POSITION_RMSE_RATIO
    )
    passed = bool(
        availability_pass and p95_pass and aggregate_pass and mean_improves and velocity_pass
    )
    return {
        "candidate_availability_gate_pass": availability_pass,
        "position_p95_gate_pass": p95_pass,
        "aggregate_position_rmse_ratio": aggregate_ratio,
        "aggregate_position_rmse_gate_pass": aggregate_pass,
        "position_mean_improves_4_of_4": mean_improves,
        "velocity_no_material_regression_gate_pass": velocity_pass,
        "pass": passed,
    }


def held_out_safety_gate(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    false_open_pass = all(
        int(item["candidate_landing_window"]["GT_false_open_transition_count"]) == 0
        for item in episodes
    )
    baseline_contract_pass = all(
        bool(item["baseline_landing_window_replay_contract"]["pass"])
        for item in episodes
    )
    false_reject_count = sum(int(item["true_safe_false_reject"]["count"]) for item in episodes)
    evaluable_count = sum(
        int(item["true_safe_false_reject"]["evaluable_count"]) for item in episodes
    )
    aggregate = fraction(false_reject_count, evaluable_count)
    aggregate_pass = bool(
        aggregate is not None and aggregate <= MAX_AGGREGATE_FALSE_REJECT
    )
    episode_pass = all(
        item["true_safe_false_reject"]["fraction"] is None
        or float(item["true_safe_false_reject"]["fraction"]) <= MAX_EPISODE_FALSE_REJECT
        for item in episodes
    )
    return {
        "GT_false_open_gate_pass": false_open_pass,
        "baseline_landing_window_replay_contract_gate_pass": baseline_contract_pass,
        "true_safe_false_reject_count": false_reject_count,
        "true_safe_evaluable_count": evaluable_count,
        "true_safe_false_reject_fraction": aggregate,
        "aggregate_false_reject_gate_pass": aggregate_pass,
        "per_episode_false_reject_gate_pass": episode_pass,
        "pass": bool(
            false_open_pass and baseline_contract_pass and aggregate_pass and episode_pass
        ),
    }


def challenge_gate(primary: dict[str, Any], static: dict[str, Any], rollpitch: dict[str, Any]) -> dict[str, Any]:
    rows = [primary, static, rollpitch]
    availability_pass = all(
        item["candidate_availability_fraction"] is not None
        and float(item["candidate_availability_fraction"]) >= MIN_AVAILABILITY
        for item in rows
    )
    false_open_pass = all(
        int(item["candidate_landing_window"]["GT_false_open_transition_count"]) == 0
        for item in rows
    )
    baseline_contract_pass = all(
        bool(item["baseline_landing_window_replay_contract"]["pass"])
        for item in rows
    )
    rollpitch_retention = rollpitch["candidate_landing_window"][
        "GT_valid_production_open_retention_fraction"
    ]
    rollpitch_retention_pass = bool(
        rollpitch_retention is None or float(rollpitch_retention) >= 1.0
    )
    return {
        "candidate_availability_gate_pass": availability_pass,
        "GT_false_open_gate_pass": false_open_pass,
        "baseline_landing_window_replay_contract_gate_pass": baseline_contract_pass,
        "rollpitch_GT_valid_production_open_retention": rollpitch_retention,
        "rollpitch_retention_gate_pass": rollpitch_retention_pass,
        "pass": bool(
            availability_pass
            and false_open_pass
            and baseline_contract_pass
            and rollpitch_retention_pass
        ),
    }


def validate_paths(
    design: Sequence[Path], held_out: Sequence[Path], primary: Path, static: Path, rollpitch: Path
) -> None:
    if len(design) != 2:
        raise ValueError("exactly two --design-bag values are required")
    if len(held_out) != 4:
        raise ValueError("exactly four --held-out-bag values are required")
    design_names = {episode_name(path) for path in design}
    held_names = {episode_name(path) for path in held_out}
    if design_names != DESIGN_EPISODES:
        raise ValueError(f"design episodes must be {sorted(DESIGN_EPISODES)}")
    if held_names != HELD_OUT_EPISODES:
        raise ValueError(f"held-out episodes must be {sorted(HELD_OUT_EPISODES)}")
    all_paths = [*design, *held_out, primary, static, rollpitch]
    resolved = [str(path.resolve()) for path in all_paths]
    if len(resolved) != len(set(resolved)):
        raise ValueError("design/held-out/challenge bags must be unique")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design-bag", action="append", type=Path, default=[])
    parser.add_argument("--held-out-bag", action="append", type=Path, default=[])
    parser.add_argument("--primary-new-rigid", type=Path, required=True)
    parser.add_argument("--static-challenge", type=Path, required=True)
    parser.add_argument("--rollpitch-challenge", type=Path, required=True)
    args = parser.parse_args()
    validate_paths(
        args.design_bag,
        args.held_out_bag,
        args.primary_new_rigid,
        args.static_challenge,
        args.rollpitch_challenge,
    )

    ordered_paths = [
        *args.design_bag,
        *args.held_out_bag,
        args.primary_new_rigid,
        args.static_challenge,
        args.rollpitch_challenge,
    ]
    contexts = {str(path.resolve()): build_context(path) for path in ordered_paths}
    all_contexts = list(contexts.values())
    exact_replay_pass = validate_exact_replay(all_contexts)
    if not exact_replay_pass:
        result = {
            "schema_version": 1,
            "ground_truth_usage": "offline fitting target/scoring only",
            "exact_baseline_replay_gate_pass": False,
            "exact_baseline_replay": {
                str(context["episode"]): context["exact_replay"] for context in all_contexts
            },
            "conclusion": NOT_SUPPORTED,
        }
        print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
        return 2

    design_contexts = [contexts[str(path.resolve())] for path in args.design_bag]
    matrix, targets, design_counts = build_position_design(design_contexts)
    fit = fit_fixed_lag_coefficients(matrix, targets)
    fit_gate = bool(fit.identifiable)
    if not fit_gate:
        result = {
            "schema_version": 1,
            "ground_truth_usage": "offline fitting target/scoring only",
            "exact_baseline_replay_gate_pass": True,
            "exact_baseline_replay": {
                str(context["episode"]): context["exact_replay"] for context in all_contexts
            },
            "design": {
                "episode_row_counts": design_counts,
                "fit": position_fit_json(fit),
                "excluded_from_fit": [
                    episode_name(path)
                    for path in [
                        *args.held_out_bag,
                        args.primary_new_rigid,
                        args.static_challenge,
                        args.rollpitch_challenge,
                    ]
                ],
            },
            "conclusion": NOT_SUPPORTED,
        }
        print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
        return 2

    scored = {
        str(path.resolve()): score_episode(contexts[str(path.resolve())], fit)
        for path in ordered_paths
    }
    held = [scored[str(path.resolve())] for path in args.held_out_bag]
    primary = scored[str(args.primary_new_rigid.resolve())]
    static = scored[str(args.static_challenge.resolve())]
    rollpitch = scored[str(args.rollpitch_challenge.resolve())]
    state_gate = held_out_state_gate(held)
    safety_gate = held_out_safety_gate(held)
    independent_gate = challenge_gate(primary, static, rollpitch)
    supported = bool(state_gate["pass"] and safety_gate["pass"] and independent_gate["pass"])

    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline fitting target/scoring only",
        "runtime_candidate_inputs": (
            "accepted TargetStateEstimator position-innovation history + frozen accepted "
            "velocity-correction history + production relative state"
        ),
        "future_horizontal_twist_usage": "none",
        "frozen": {
            "history_window_s": 0.40,
            "recent_boundary_s": 0.20,
            "latest_event_max_age_s": 0.20,
            "w_v_recent": FROZEN_W_RECENT,
            "w_v_old": FROZEN_W_OLD,
            "enter_horizontal_error_m": ENTER_HORIZONTAL_ERROR_M,
            "exit_horizontal_error_m": EXIT_HORIZONTAL_ERROR_M,
            "enter_relative_speed_mps": ENTER_RELATIVE_SPEED_MPS,
            "exit_relative_speed_mps": EXIT_RELATIVE_SPEED_MPS,
            "landing_window_dwell_s": REQUIRED_DWELL_S,
        },
        "exact_baseline_replay_gate_pass": exact_replay_pass,
        "exact_baseline_replay": {
            str(context["episode"]): context["exact_replay"] for context in all_contexts
        },
        "design": {
            "episode_row_counts": design_counts,
            "fit": position_fit_json(fit),
            "excluded_from_fit": [
                episode_name(path)
                for path in [
                    *args.held_out_bag,
                    args.primary_new_rigid,
                    args.static_challenge,
                    args.rollpitch_challenge,
                ]
            ],
        },
        "historical_held_out": held,
        "historical_held_out_state_gate": state_gate,
        "historical_held_out_safety_gate": safety_gate,
        "independent_challenge": {
            "primary_new_rigid": primary,
            "static": static,
            "rollpitch": rollpitch,
            "gate": independent_gate,
        },
        "conclusion": SUPPORTED if supported else NOT_SUPPORTED,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 2


if __name__ == "__main__":
    raise SystemExit(main())
