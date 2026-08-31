#!/usr/bin/env python3
"""Evaluate a causal MPC-only innovation-lead relative-velocity shadow.

The candidate uses the existing TargetStateEstimator replay-provenance stream.  For a
normal accepted update of the current constant-velocity KF, the posterior velocity
change equals the Kalman velocity innovation correction because CV prediction does not
change velocity.  C1 therefore adds one extra copy of that latest accepted horizontal
velocity correction to the production estimated relative velocity.

This is frozen-bag offline evidence only.  Ground Truth is used only for scoring and the
O1 oracle upper bound.  No production estimator/controller state is modified.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Sequence

from analyze_readiness_acceleration_direction_governor import (
    MAX_ACCELERATION_MPS2,
    MAX_INCREMENT_MPS2,
    ControlRow,
    episode_name,
    load_rows,
    percentile,
    scenario_name,
)
from analyze_readiness_break_local_dynamics import interpolate_physical
from analyze_readiness_relative_mpc_oracle_decomposition import (
    DT_S,
    IMPROVEMENT_THRESHOLD_MPS,
    SampleInput,
    load_samples,
    one_step_true_speed,
    projection_along_true_vrel,
)
from analyze_readiness_sequential_oracle_command_history import (
    SpeedBreakEvent,
    event_window_samples,
    single_helper_solver,
    speed_break_events,
)
from dynamic_physical_truth import load_physical_truth
from evaluate_deck_motion_shadow import load_ros_modules

REPLAY_TOPIC = "/landing/target_state_estimator/replay_provenance/update"
REPLAY_FIELD_COUNT = 14
STATUS_INITIALIZED = 0
STATUS_UPDATED = 1
STATUS_REINITIALIZED = 2
STATUS_REJECTED_INVALID_INPUT = 3
STATUS_REJECTED_NON_MONOTONIC_TIME = 4
STATUS_REJECTED_OUTLIER = 5
VALID_STATUSES = {
    STATUS_INITIALIZED,
    STATUS_UPDATED,
    STATUS_REINITIALIZED,
    STATUS_REJECTED_INVALID_INPUT,
    STATUS_REJECTED_NON_MONOTONIC_TIME,
    STATUS_REJECTED_OUTLIER,
}
CORRECTION_MAX_AGE_S = 0.20
SEQUENTIAL_WINDOW_S = 0.40
LEAD_MULTIPLIER = 1.0
PROVENANCE_P95_LIMIT_MPS = 1.0e-6
MIN_IMPROVING_FRACTION = 0.70
MAX_WORSENING_FRACTION = 0.15
MIN_MEAN_REDUCTION_MPS = 0.005
MIN_POSITIVE_EPISODE_COUNT = 4
MAX_RELATIVE_VELOCITY_P95_RATIO = 1.10
LIMIT_TOLERANCE = 1.0e-6
TIME_TOLERANCE_S = 1.0e-9

B0 = "B0_ESTIMATED_RELATIVE_VELOCITY"
C1 = "C1_INNOVATION_LEAD_RELATIVE_VELOCITY"
O1 = "O1_ORACLE_RELATIVE_VELOCITY"
VARIANTS = (B0, C1, O1)


@dataclass(frozen=True)
class EstimatorReplayEvent:
    sequence: int
    bag_time_s: float
    receipt_time_s: float
    sample_time_s: float
    status: int
    estimate_valid: bool
    velocity_x: float
    velocity_y: float
    correction_x: float | None
    correction_y: float | None
    correction_valid: bool


@dataclass(frozen=True)
class CandidateVelocity:
    valid: bool
    correction_x: float
    correction_y: float
    correction_age_s: float | None
    relative_velocity_x: float
    relative_velocity_y: float
    deck_velocity_x: float
    deck_velocity_y: float


@dataclass(frozen=True)
class SequencePoint:
    sample: SampleInput
    solved: bool
    control_x: float
    control_y: float
    previous_x: float
    previous_y: float
    contract_valid: bool
    reduction_mps: float
    projection_mps2: float | None


def finite(values: Sequence[float]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def fraction(numerator: int, denominator: int) -> float | None:
    return numerator / denominator if denominator else None


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    if not clean:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "min": None, "max": None}
    return {
        "count": len(clean),
        "mean": sum(clean) / len(clean),
        "p50": percentile(clean, 0.50),
        "p95": percentile(clean, 0.95),
        "min": min(clean),
        "max": max(clean),
    }


def integer_field(value: float, name: str) -> int:
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    result = int(round(value))
    if abs(value - result) > 1.0e-9:
        raise ValueError(f"{name} must be integer-valued")
    return result


def parse_replay_values(
    values: Sequence[float],
    bag_time_s: float,
    previous_event: EstimatorReplayEvent | None,
    previous_internal_velocity: tuple[float, float] | None,
) -> EstimatorReplayEvent:
    if len(values) != REPLAY_FIELD_COUNT:
        raise ValueError(f"expected {REPLAY_FIELD_COUNT} replay fields, got {len(values)}")
    data = [float(value) for value in values]
    if not finite(data):
        raise ValueError("replay fields must be finite")
    sequence = integer_field(data[0], "sequence")
    status = integer_field(data[6], "status")
    estimate_flag = integer_field(data[7], "estimate_valid")
    if status not in VALID_STATUSES:
        raise ValueError(f"unknown TargetStateUpdateStatus value: {status}")
    if estimate_flag not in (0, 1):
        raise ValueError("estimate_valid must be 0 or 1")
    if previous_event is not None and sequence != previous_event.sequence + 1:
        raise ValueError("replay sequence must increase by exactly one")

    if not math.isfinite(bag_time_s):
        raise ValueError("bag_time_s must be finite")
    receipt_time_s = data[1]
    sample_time_s = data[2]
    estimate_valid = bool(estimate_flag)
    velocity_x = data[11]
    velocity_y = data[12]
    correction_x: float | None = None
    correction_y: float | None = None
    correction_valid = False
    sample_monotonic = (
        previous_event is None
        or sample_time_s > previous_event.sample_time_s + TIME_TOLERANCE_S
    )
    if (
        status == STATUS_UPDATED
        and estimate_valid
        and sample_monotonic
        and previous_internal_velocity is not None
    ):
        correction_x = velocity_x - previous_internal_velocity[0]
        correction_y = velocity_y - previous_internal_velocity[1]
        correction_valid = finite((correction_x, correction_y))

    return EstimatorReplayEvent(
        sequence=sequence,
        bag_time_s=bag_time_s,
        receipt_time_s=receipt_time_s,
        sample_time_s=sample_time_s,
        status=status,
        estimate_valid=estimate_valid,
        velocity_x=velocity_x,
        velocity_y=velocity_y,
        correction_x=correction_x,
        correction_y=correction_y,
        correction_valid=correction_valid,
    )


def load_replay_events(bag: Path) -> list[EstimatorReplayEvent]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if REPLAY_TOPIC not in topic_types:
        raise RuntimeError(f"{bag}: missing {REPLAY_TOPIC}")
    message_type = get_message(topic_types[REPLAY_TOPIC])

    events: list[EstimatorReplayEvent] = []
    previous_internal_velocity: tuple[float, float] | None = None
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != REPLAY_TOPIC:
            continue
        message = deserialize_message(serialized, message_type)
        event = parse_replay_values(
            message.data,
            timestamp_ns * 1.0e-9,
            events[-1] if events else None,
            previous_internal_velocity,
        )
        events.append(event)
        if event.estimate_valid:
            previous_internal_velocity = (event.velocity_x, event.velocity_y)
    if not events:
        raise RuntimeError(f"{bag}: no estimator replay events")
    return events


def latest_event(events: Sequence[EstimatorReplayEvent], bag_times: Sequence[float], time_s: float) -> EstimatorReplayEvent | None:
    index = bisect.bisect_right(bag_times, time_s + TIME_TOLERANCE_S) - 1
    return events[index] if index >= 0 else None


def candidate_velocity(sample: SampleInput, event: EstimatorReplayEvent | None) -> CandidateVelocity:
    baseline_deck_x = sample.estimated_deck_vx
    baseline_deck_y = sample.estimated_deck_vy
    baseline_rel_x = sample.estimated_rvx
    baseline_rel_y = sample.estimated_rvy
    if event is None:
        return CandidateVelocity(False, 0.0, 0.0, None, baseline_rel_x, baseline_rel_y, baseline_deck_x, baseline_deck_y)
    age_s = sample.time_s - event.bag_time_s
    valid = bool(
        event.status == STATUS_UPDATED
        and event.estimate_valid
        and event.correction_valid
        and event.correction_x is not None
        and event.correction_y is not None
        and math.isfinite(age_s)
        and -TIME_TOLERANCE_S <= age_s <= CORRECTION_MAX_AGE_S + TIME_TOLERANCE_S
    )
    if not valid:
        return CandidateVelocity(False, 0.0, 0.0, age_s if math.isfinite(age_s) else None, baseline_rel_x, baseline_rel_y, baseline_deck_x, baseline_deck_y)
    correction_x = LEAD_MULTIPLIER * float(event.correction_x)
    correction_y = LEAD_MULTIPLIER * float(event.correction_y)
    return CandidateVelocity(
        True,
        correction_x,
        correction_y,
        age_s,
        baseline_rel_x + correction_x,
        baseline_rel_y + correction_y,
        baseline_deck_x + correction_x,
        baseline_deck_y + correction_y,
    )


def cosine(ax: float, ay: float, bx: float, by: float) -> float | None:
    a_norm = math.hypot(ax, ay)
    b_norm = math.hypot(bx, by)
    if a_norm <= 1.0e-9 or b_norm <= 1.0e-9:
        return None
    return (ax * bx + ay * by) / (a_norm * b_norm)


def helper_row_with_relative_velocity(
    sample: SampleInput,
    relative_velocity_x: float,
    relative_velocity_y: float,
    previous_x: float,
    previous_y: float,
) -> tuple[float, ...]:
    values = (
        sample.time_s,
        sample.estimated_ex,
        sample.estimated_ey,
        relative_velocity_x,
        relative_velocity_y,
        sample.estimated_deck_vx,
        sample.estimated_deck_vy,
        1.0,
        sample.estimated_deck_ax,
        sample.estimated_deck_ay,
        previous_x,
        previous_y,
        0.0,
        0.0,
    )
    if not finite(values):
        raise ValueError("Relative-MPC helper input must be finite")
    return values


def sequence_relative_velocity(
    sample: SampleInput,
    variant: str,
    candidates: dict[int, CandidateVelocity],
) -> tuple[float, float]:
    if variant == B0:
        return sample.estimated_rvx, sample.estimated_rvy
    if variant == C1:
        candidate = candidates[sample.row_index]
        return candidate.relative_velocity_x, candidate.relative_velocity_y
    if variant == O1:
        return sample.truth_rvx, sample.truth_rvy
    raise ValueError(f"unknown variant: {variant}")


def run_sequence(
    samples: Sequence[SampleInput],
    variant: str,
    candidates: dict[int, CandidateVelocity],
    initial_previous_x: float,
    initial_previous_y: float,
    solver: Callable[[tuple[float, ...]], tuple[bool, float, float]],
) -> list[SequencePoint]:
    previous_x = float(initial_previous_x)
    previous_y = float(initial_previous_y)
    points: list[SequencePoint] = []
    for sample in samples:
        rvx, rvy = sequence_relative_velocity(sample, variant, candidates)
        solved, control_x, control_y = solver(
            helper_row_with_relative_velocity(sample, rvx, rvy, previous_x, previous_y)
        )
        contract_valid = bool(
            solved
            and finite((control_x, control_y))
            and abs(control_x) <= MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE
            and abs(control_y) <= MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE
            and abs(control_x - previous_x) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
            and abs(control_y - previous_y) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
        )
        if solved and finite((control_x, control_y)):
            baseline_next = one_step_true_speed(sample, sample.baseline_x, sample.baseline_y)
            candidate_next = one_step_true_speed(sample, control_x, control_y)
            reduction = baseline_next - candidate_next
            projection = projection_along_true_vrel(
                control_x - sample.baseline_x,
                control_y - sample.baseline_y,
                sample.truth_rvx,
                sample.truth_rvy,
            )
        else:
            reduction = math.nan
            projection = None
        points.append(SequencePoint(
            sample,
            bool(solved),
            float(control_x),
            float(control_y),
            previous_x,
            previous_y,
            contract_valid,
            reduction,
            projection,
        ))
        if not solved or not finite((control_x, control_y)):
            break
        previous_x = float(control_x)
        previous_y = float(control_y)
    return points


def point_outcome(point: SequencePoint) -> str:
    if not point.solved or not math.isfinite(point.reduction_mps):
        return "invalid"
    if point.reduction_mps > IMPROVEMENT_THRESHOLD_MPS:
        return "improving"
    if point.reduction_mps < -IMPROVEMENT_THRESHOLD_MPS:
        return "worsening"
    return "neutral"


def summarize_sequence_points(points: Sequence[SequencePoint]) -> dict[str, Any]:
    scored = [point for point in points if point.solved and math.isfinite(point.reduction_mps)]
    improving = sum(point_outcome(point) == "improving" for point in scored)
    worsening = sum(point_outcome(point) == "worsening" for point in scored)
    neutral = sum(point_outcome(point) == "neutral" for point in scored)
    return {
        "sample_count": len(points),
        "scored_sample_count": len(scored),
        "solve_failure_count": sum(not point.solved for point in points),
        "command_contract_violation_count": sum(point.solved and not point.contract_valid for point in points),
        "one_step_true_speed_reduction_mps": summary([point.reduction_mps for point in scored]),
        "delta_projection_along_true_vrel_mps2": summary([
            point.projection_mps2 for point in scored if point.projection_mps2 is not None
        ]),
        "improving_fraction_gt_0p005": fraction(improving, len(scored)),
        "worsening_fraction_gt_0p005": fraction(worsening, len(scored)),
        "neutral_fraction": fraction(neutral, len(scored)),
    }


def estimator_metrics(
    samples: Sequence[SampleInput],
    candidates: dict[int, CandidateVelocity],
    physical_deck: Sequence[Any],
) -> dict[str, Any]:
    baseline_deck_errors: list[float] = []
    candidate_deck_errors: list[float] = []
    baseline_relative_errors: list[float] = []
    candidate_relative_errors: list[float] = []
    baseline_tail_cosines: list[float] = []
    candidate_tail_cosines: list[float] = []
    baseline_tail_vector_errors: list[float] = []
    candidate_tail_vector_errors: list[float] = []
    correction_norms: list[float] = []
    correction_ages: list[float] = []
    provenance_errors: list[float] = []
    available = 0
    tail_available = 0
    tail_total = 0

    for sample in samples:
        candidate = candidates[sample.row_index]
        deck_truth = interpolate_physical(physical_deck, sample.time_s)
        if deck_truth is None:
            continue
        baseline_deck_errors.append(math.hypot(
            sample.estimated_deck_vx - deck_truth.velocity_north_mps,
            sample.estimated_deck_vy - deck_truth.velocity_east_mps,
        ))
        candidate_deck_errors.append(math.hypot(
            candidate.deck_velocity_x - deck_truth.velocity_north_mps,
            candidate.deck_velocity_y - deck_truth.velocity_east_mps,
        ))
        baseline_relative_errors.append(math.hypot(
            sample.estimated_rvx - sample.truth_rvx,
            sample.estimated_rvy - sample.truth_rvy,
        ))
        candidate_relative_errors.append(math.hypot(
            candidate.relative_velocity_x - sample.truth_rvx,
            candidate.relative_velocity_y - sample.truth_rvy,
        ))
        if candidate.valid:
            available += 1
            correction_norms.append(math.hypot(candidate.correction_x, candidate.correction_y))
            if candidate.correction_age_s is not None:
                correction_ages.append(candidate.correction_age_s)
        if sample.in_long_speed_break_tail:
            tail_total += 1
            tail_available += int(candidate.valid)
            baseline_cos = cosine(sample.estimated_rvx, sample.estimated_rvy, sample.truth_rvx, sample.truth_rvy)
            candidate_cos = cosine(candidate.relative_velocity_x, candidate.relative_velocity_y, sample.truth_rvx, sample.truth_rvy)
            if baseline_cos is not None:
                baseline_tail_cosines.append(baseline_cos)
            if candidate_cos is not None:
                candidate_tail_cosines.append(candidate_cos)
            baseline_tail_vector_errors.append(math.hypot(
                sample.estimated_rvx - sample.truth_rvx,
                sample.estimated_rvy - sample.truth_rvy,
            ))
            candidate_tail_vector_errors.append(math.hypot(
                candidate.relative_velocity_x - sample.truth_rvx,
                candidate.relative_velocity_y - sample.truth_rvy,
            ))

    return {
        "sample_count": len(samples),
        "candidate_available_count": available,
        "candidate_available_fraction": fraction(available, len(samples)),
        "candidate_fallback_count": len(samples) - available,
        "long_speed_break_tail_candidate_available_fraction": fraction(tail_available, tail_total),
        "baseline_deck_velocity_error_mps": summary(baseline_deck_errors),
        "candidate_deck_velocity_error_mps": summary(candidate_deck_errors),
        "baseline_relative_velocity_error_mps": summary(baseline_relative_errors),
        "candidate_relative_velocity_error_mps": summary(candidate_relative_errors),
        "baseline_long_break_tail_direction_cosine": summary(baseline_tail_cosines),
        "candidate_long_break_tail_direction_cosine": summary(candidate_tail_cosines),
        "baseline_long_break_tail_vector_error_mps": summary(baseline_tail_vector_errors),
        "candidate_long_break_tail_vector_error_mps": summary(candidate_tail_vector_errors),
        "accepted_correction_norm_mps": summary(correction_norms),
        "accepted_correction_age_s": summary(correction_ages),
        "provenance_velocity_error_mps": summary(provenance_errors),
    }


def evaluate_episode(bag: Path, helper: Path) -> dict[str, Any]:
    rows = load_rows(bag)
    samples = load_samples(bag)
    sample_map = {sample.row_index: sample for sample in samples}
    events = load_replay_events(bag)
    bag_times = [event.bag_time_s for event in events]
    candidates: dict[int, CandidateVelocity] = {}
    provenance_errors: list[float] = []
    for sample in samples:
        event = latest_event(events, bag_times, sample.time_s)
        candidates[sample.row_index] = candidate_velocity(sample, event)
        if event is not None and event.estimate_valid:
            provenance_errors.append(math.hypot(
                sample.estimated_deck_vx - event.velocity_x,
                sample.estimated_deck_vy - event.velocity_y,
            ))

    physical_deck, _physical_uav = load_physical_truth(bag)
    metrics = estimator_metrics(samples, candidates, physical_deck)
    metrics["provenance_velocity_error_mps"] = summary(provenance_errors)
    provenance_p95 = metrics["provenance_velocity_error_mps"]["p95"]
    provenance_pass = provenance_p95 is not None and float(provenance_p95) <= PROVENANCE_P95_LIMIT_MPS

    solve = single_helper_solver(helper)
    event_results: list[dict[str, Any]] = []
    for event_index, event in enumerate(speed_break_events(rows)):
        selected = event_window_samples(rows, sample_map, event, SEQUENTIAL_WINDOW_S)
        if selected is None:
            event_results.append({"event_index": event_index, "available": False})
            continue
        sequence_samples, start_index = selected
        initial_previous = rows[start_index - 1]
        variants: dict[str, Any] = {}
        for variant in VARIANTS:
            points = run_sequence(
                sequence_samples,
                variant,
                candidates,
                initial_previous.baseline_x,
                initial_previous.baseline_y,
                solve,
            )
            tail = [
                point for point in points
                if point.sample.time_s >= event.endpoint_time_s - 0.20 - TIME_TOLERANCE_S
            ]
            variants[variant] = {
                "sequence": summarize_sequence_points(points),
                "last_0p20s": summarize_sequence_points(tail),
            }
        event_results.append({
            "event_index": event_index,
            "available": True,
            "endpoint_time_s": event.endpoint_time_s,
            "variants": variants,
        })

    return {
        "bag": str(bag),
        "scenario": scenario_name(bag),
        "episode": episode_name(bag),
        "estimator_replay_event_count": len(events),
        "estimator_replay_provenance_pass": provenance_pass,
        "metrics": metrics,
        "long_speed_break_event_count": len(event_results),
        "sequential_events": event_results,
    }


def aggregate_estimator_metrics(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    baseline_p95_values: list[tuple[int, float]] = []
    candidate_p95_values: list[tuple[int, float]] = []
    total_samples = 0
    available = 0
    tail_available_weighted = 0.0
    tail_counts = 0
    for episode in episodes:
        metrics = episode["metrics"]
        count = int(metrics["sample_count"])
        total_samples += count
        available += int(metrics["candidate_available_count"])
        baseline_p95 = metrics["baseline_relative_velocity_error_mps"]["p95"]
        candidate_p95 = metrics["candidate_relative_velocity_error_mps"]["p95"]
        if baseline_p95 is not None:
            baseline_p95_values.append((count, float(baseline_p95)))
        if candidate_p95 is not None:
            candidate_p95_values.append((count, float(candidate_p95)))
        tail_fraction = metrics["long_speed_break_tail_candidate_available_fraction"]
        tail_count = int(metrics["baseline_long_break_tail_vector_error_mps"]["count"])
        if tail_fraction is not None and tail_count:
            tail_available_weighted += tail_count * float(tail_fraction)
            tail_counts += tail_count

    # The frozen material-regression gate is conservative: compare worst episode P95.
    baseline_worst_p95 = max((value for _, value in baseline_p95_values), default=None)
    candidate_worst_p95 = max((value for _, value in candidate_p95_values), default=None)
    p95_ratio = (
        candidate_worst_p95 / baseline_worst_p95
        if baseline_worst_p95 is not None and baseline_worst_p95 > 0.0 and candidate_worst_p95 is not None
        else None
    )
    return {
        "sample_count": total_samples,
        "candidate_available_fraction": fraction(available, total_samples),
        "long_speed_break_tail_candidate_available_fraction": fraction(round(tail_available_weighted), tail_counts),
        "baseline_worst_episode_relative_velocity_p95_mps": baseline_worst_p95,
        "candidate_worst_episode_relative_velocity_p95_mps": candidate_worst_p95,
        "candidate_to_baseline_worst_p95_ratio": p95_ratio,
        "material_regression_guard_pass": p95_ratio is not None and p95_ratio <= MAX_RELATIVE_VELOCITY_P95_RATIO,
    }


def aggregate_sequential(episodes: Sequence[dict[str, Any]], variant: str) -> dict[str, Any]:
    reductions: list[float] = []
    projections: list[float] = []
    improving = worsening = neutral = 0
    solve_failures = contract_violations = 0
    event_count = available_event_count = 0
    episode_effects: dict[str, list[float]] = defaultdict(list)
    for episode in episodes:
        for event in episode["sequential_events"]:
            event_count += 1
            if not event["available"]:
                continue
            available_event_count += 1
            sequence = event["variants"][variant]["sequence"]
            tail = event["variants"][variant]["last_0p20s"]
            solve_failures += int(sequence["solve_failure_count"])
            contract_violations += int(sequence["command_contract_violation_count"])
            count = int(tail["scored_sample_count"])
            improve_fraction = tail["improving_fraction_gt_0p005"]
            worsen_fraction = tail["worsening_fraction_gt_0p005"]
            neutral_fraction = tail["neutral_fraction"]
            mean_reduction = tail["one_step_true_speed_reduction_mps"]["mean"]
            mean_projection = tail["delta_projection_along_true_vrel_mps2"]["mean"]
            if count and improve_fraction is not None:
                improving += round(count * float(improve_fraction))
            if count and worsen_fraction is not None:
                worsening += round(count * float(worsen_fraction))
            if count and neutral_fraction is not None:
                neutral += round(count * float(neutral_fraction))
            if count and mean_reduction is not None:
                reductions.extend([float(mean_reduction)] * count)
                episode_effects[episode["episode"]].append(float(mean_reduction))
            if count and mean_projection is not None:
                projections.extend([float(mean_projection)] * count)
    scored = improving + worsening + neutral
    positive_episode_count = sum(
        values and sum(values) / len(values) > 0.0 for values in episode_effects.values()
    )
    return {
        "event_count": event_count,
        "available_event_count": available_event_count,
        "scored_sample_count": scored,
        "solve_failure_count": solve_failures,
        "command_contract_violation_count": contract_violations,
        "improving_fraction_gt_0p005": fraction(improving, scored),
        "worsening_fraction_gt_0p005": fraction(worsening, scored),
        "neutral_fraction": fraction(neutral, scored),
        "mean_one_step_true_speed_reduction_mps": sum(reductions) / len(reductions) if reductions else None,
        "mean_delta_projection_along_true_vrel_mps2": sum(projections) / len(projections) if projections else None,
        "positive_effect_episode_count": positive_episode_count,
        "episode_mean_effects_mps": {
            key: sum(values) / len(values) for key, values in episode_effects.items()
        },
    }


def candidate_gate(
    provenance_pass: bool,
    estimator: dict[str, Any],
    sequential: dict[str, Any],
) -> bool:
    improving = sequential["improving_fraction_gt_0p005"]
    worsening = sequential["worsening_fraction_gt_0p005"]
    mean_reduction = sequential["mean_one_step_true_speed_reduction_mps"]
    return bool(
        provenance_pass
        and sequential["available_event_count"] == sequential["event_count"]
        and sequential["solve_failure_count"] == 0
        and sequential["command_contract_violation_count"] == 0
        and improving is not None and float(improving) >= MIN_IMPROVING_FRACTION
        and worsening is not None and float(worsening) <= MAX_WORSENING_FRACTION
        and mean_reduction is not None and float(mean_reduction) >= MIN_MEAN_REDUCTION_MPS
        and int(sequential["positive_effect_episode_count"]) >= MIN_POSITIVE_EPISODE_COUNT
        and bool(estimator["material_regression_guard_pass"])
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument(
        "--helper",
        type=Path,
        default=Path("build/aruco_precision_landing_cpp/relative_mpc_reference_counterfactual"),
    )
    args = parser.parse_args()
    helper = args.helper.resolve()
    if not helper.exists():
        parser.error(f"counterfactual helper not found: {helper}")

    episodes = [evaluate_episode(bag, helper) for bag in args.bags]
    provenance_pass = all(bool(episode["estimator_replay_provenance_pass"]) for episode in episodes)
    estimator = aggregate_estimator_metrics(episodes)
    sequential = {variant: aggregate_sequential(episodes, variant) for variant in VARIANTS}
    supported = candidate_gate(provenance_pass, estimator, sequential[C1])
    result = {
        "schema_version": 1,
        "candidate": "MPC-only extra copy of latest accepted TargetStateEstimator velocity innovation correction",
        "lead_multiplier": LEAD_MULTIPLIER,
        "correction_max_age_s": CORRECTION_MAX_AGE_S,
        "sequential_scoring_window_s": SEQUENTIAL_WINDOW_S,
        "ground_truth_usage": "offline scoring and O1 oracle only; never candidate input",
        "future_horizontal_twist_usage": "none",
        "production_change": "none",
        "pre_registered_gate": {
            "provenance_p95_limit_mps": PROVENANCE_P95_LIMIT_MPS,
            "improving_fraction_minimum": MIN_IMPROVING_FRACTION,
            "worsening_fraction_maximum": MAX_WORSENING_FRACTION,
            "mean_one_step_reduction_mps_minimum": MIN_MEAN_REDUCTION_MPS,
            "positive_episode_count_minimum": MIN_POSITIVE_EPISODE_COUNT,
            "candidate_to_baseline_worst_relative_velocity_p95_ratio_maximum": MAX_RELATIVE_VELOCITY_P95_RATIO,
            "strict_solve_and_command_contract_required": True,
        },
        "episodes": episodes,
        "estimator_replay_provenance_pass": provenance_pass,
        "aggregate_estimator": estimator,
        "aggregate_sequential": sequential,
        "supported": supported,
        "conclusion": (
            "INNOVATION_LEAD_RELATIVE_VELOCITY_SUPPORTED_FOR_PRODUCTION_SHADOW"
            if supported else "INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if provenance_pass else 2


if __name__ == "__main__":
    raise SystemExit(main())
