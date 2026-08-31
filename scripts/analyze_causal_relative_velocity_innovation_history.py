#!/usr/bin/env python3
"""Evaluate a fixed causal accepted-innovation history relative-velocity shadow.

The candidate sums the TargetStateEstimator's accepted horizontal velocity innovation
corrections over the independently frozen 0.40 s history window and adds that unit-weight
sum to the production current deck/relative velocity.  History is valid only across one
uninterrupted sequence of normal kUpdated events and fails closed after any reset/reject.

This is frozen-bag offline evidence only. Ground Truth is used only for physical scoring
and the oracle upper bound. No production estimator/controller state is modified.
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

from analyze_causal_relative_velocity_innovation_lead import (
    O1,
    PROVENANCE_P95_LIMIT_MPS,
    STATUS_UPDATED,
    EstimatorReplayEvent,
    SequencePoint,
    cosine,
    finite,
    fraction,
    helper_row_with_relative_velocity,
    load_replay_events,
    summarize_sequence_points,
    summary,
)
from analyze_readiness_acceleration_direction_governor import (
    MAX_ACCELERATION_MPS2,
    MAX_INCREMENT_MPS2,
    episode_name,
    load_rows,
    scenario_name,
)
from analyze_readiness_break_local_dynamics import interpolate_physical
from analyze_readiness_relative_mpc_oracle_decomposition import (
    IMPROVEMENT_THRESHOLD_MPS,
    SampleInput,
    load_samples,
    one_step_true_speed,
    projection_along_true_vrel,
)
from analyze_readiness_sequential_oracle_command_history import (
    event_window_samples,
    single_helper_solver,
    speed_break_events,
)
from dynamic_physical_truth import load_physical_truth

HISTORY_WINDOW_S = 0.40
LATEST_EVENT_MAX_AGE_S = 0.20
SEQUENTIAL_WINDOW_S = 0.40
TAIL_S = 0.20
MIN_IMPROVING_FRACTION = 0.70
MAX_WORSENING_FRACTION = 0.15
MIN_MEAN_REDUCTION_MPS = 0.005
MIN_POSITIVE_EPISODE_COUNT = 4
MAX_RELATIVE_VELOCITY_P95_RATIO = 1.10
LIMIT_TOLERANCE = 1.0e-6
TIME_TOLERANCE_S = 1.0e-9

BASELINE = "BASELINE_ESTIMATED_RELATIVE_VELOCITY"
HISTORY = "INNOVATION_HISTORY_RELATIVE_VELOCITY"
ORACLE = "ORACLE_RELATIVE_VELOCITY_UPPER_BOUND"
VARIANTS = (BASELINE, HISTORY, ORACLE)


@dataclass(frozen=True)
class HistoryIndex:
    events: tuple[EstimatorReplayEvent, ...]
    bag_times: tuple[float, ...]
    prefix_correction_x: tuple[float, ...]
    prefix_correction_y: tuple[float, ...]
    prefix_valid_count: tuple[int, ...]
    segment_start_time_s: tuple[float | None, ...]


@dataclass(frozen=True)
class HistoryCandidate:
    valid: bool
    correction_x: float
    correction_y: float
    latest_age_s: float | None
    accepted_update_count: int
    relative_velocity_x: float
    relative_velocity_y: float
    deck_velocity_x: float
    deck_velocity_y: float


def event_is_continuous_update(event: EstimatorReplayEvent) -> bool:
    return bool(
        event.status == STATUS_UPDATED
        and event.estimate_valid
        and event.correction_valid
        and event.correction_x is not None
        and event.correction_y is not None
        and finite((event.correction_x, event.correction_y, event.bag_time_s, event.sample_time_s))
    )


def build_history_index(events: Sequence[EstimatorReplayEvent]) -> HistoryIndex:
    if not events:
        raise ValueError("history index requires at least one replay event")
    prefix_x = [0.0]
    prefix_y = [0.0]
    prefix_count = [0]
    segment_starts: list[float | None] = []
    active_start: float | None = None
    previous: EstimatorReplayEvent | None = None
    for event in events:
        if previous is not None:
            if event.sequence != previous.sequence + 1:
                raise ValueError("replay sequence must remain contiguous")
            if event.sample_time_s <= previous.sample_time_s + TIME_TOLERANCE_S:
                active_start = None
        valid = event_is_continuous_update(event)
        if valid:
            if active_start is None:
                active_start = event.bag_time_s
            correction_x = float(event.correction_x)
            correction_y = float(event.correction_y)
            prefix_x.append(prefix_x[-1] + correction_x)
            prefix_y.append(prefix_y[-1] + correction_y)
            prefix_count.append(prefix_count[-1] + 1)
            segment_starts.append(active_start)
        else:
            active_start = None
            prefix_x.append(prefix_x[-1])
            prefix_y.append(prefix_y[-1])
            prefix_count.append(prefix_count[-1])
            segment_starts.append(None)
        previous = event
    return HistoryIndex(
        events=tuple(events),
        bag_times=tuple(event.bag_time_s for event in events),
        prefix_correction_x=tuple(prefix_x),
        prefix_correction_y=tuple(prefix_y),
        prefix_valid_count=tuple(prefix_count),
        segment_start_time_s=tuple(segment_starts),
    )


def baseline_candidate(sample: SampleInput, age_s: float | None = None) -> HistoryCandidate:
    return HistoryCandidate(
        valid=False,
        correction_x=0.0,
        correction_y=0.0,
        latest_age_s=age_s,
        accepted_update_count=0,
        relative_velocity_x=sample.estimated_rvx,
        relative_velocity_y=sample.estimated_rvy,
        deck_velocity_x=sample.estimated_deck_vx,
        deck_velocity_y=sample.estimated_deck_vy,
    )


def history_candidate(sample: SampleInput, index: HistoryIndex) -> HistoryCandidate:
    latest_index = bisect.bisect_right(
        index.bag_times, sample.time_s + TIME_TOLERANCE_S
    ) - 1
    if latest_index < 0:
        return baseline_candidate(sample)
    latest = index.events[latest_index]
    age_s = sample.time_s - latest.bag_time_s
    latest_valid = bool(
        event_is_continuous_update(latest)
        and math.isfinite(age_s)
        and -TIME_TOLERANCE_S <= age_s <= LATEST_EVENT_MAX_AGE_S + TIME_TOLERANCE_S
    )
    if not latest_valid:
        return baseline_candidate(sample, age_s if math.isfinite(age_s) else None)

    boundary_s = sample.time_s - HISTORY_WINDOW_S
    segment_start = index.segment_start_time_s[latest_index]
    if segment_start is None or segment_start > boundary_s + TIME_TOLERANCE_S:
        return baseline_candidate(sample, age_s)

    # Open-left / closed-right history: t-W < t_j <= t.
    left = bisect.bisect_right(index.bag_times, boundary_s + TIME_TOLERANCE_S)
    right_exclusive = latest_index + 1
    correction_x = (
        index.prefix_correction_x[right_exclusive] - index.prefix_correction_x[left]
    )
    correction_y = (
        index.prefix_correction_y[right_exclusive] - index.prefix_correction_y[left]
    )
    update_count = (
        index.prefix_valid_count[right_exclusive] - index.prefix_valid_count[left]
    )
    if update_count <= 0 or not finite((correction_x, correction_y)):
        return baseline_candidate(sample, age_s)

    return HistoryCandidate(
        valid=True,
        correction_x=correction_x,
        correction_y=correction_y,
        latest_age_s=age_s,
        accepted_update_count=update_count,
        relative_velocity_x=sample.estimated_rvx + correction_x,
        relative_velocity_y=sample.estimated_rvy + correction_y,
        deck_velocity_x=sample.estimated_deck_vx + correction_x,
        deck_velocity_y=sample.estimated_deck_vy + correction_y,
    )


def sequence_relative_velocity(
    sample: SampleInput,
    variant: str,
    candidates: dict[int, HistoryCandidate],
) -> tuple[float, float]:
    if variant == BASELINE:
        return sample.estimated_rvx, sample.estimated_rvy
    if variant == HISTORY:
        candidate = candidates[sample.row_index]
        return candidate.relative_velocity_x, candidate.relative_velocity_y
    if variant == ORACLE:
        return sample.truth_rvx, sample.truth_rvy
    raise ValueError(f"unknown variant: {variant}")


def run_sequence(
    samples: Sequence[SampleInput],
    variant: str,
    candidates: dict[int, HistoryCandidate],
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
            reduction = one_step_true_speed(
                sample, sample.baseline_x, sample.baseline_y
            ) - one_step_true_speed(sample, control_x, control_y)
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
            sample=sample,
            solved=bool(solved),
            control_x=float(control_x),
            control_y=float(control_y),
            previous_x=previous_x,
            previous_y=previous_y,
            contract_valid=contract_valid,
            reduction_mps=reduction,
            projection_mps2=projection,
        ))
        if not solved or not finite((control_x, control_y)):
            break
        previous_x = float(control_x)
        previous_y = float(control_y)
    return points


def estimator_metrics(
    samples: Sequence[SampleInput],
    candidates: dict[int, HistoryCandidate],
) -> dict[str, Any]:
    baseline_relative_errors: list[float] = []
    candidate_relative_errors: list[float] = []
    baseline_tail_cosines: list[float] = []
    candidate_tail_cosines: list[float] = []
    baseline_tail_vector_errors: list[float] = []
    candidate_tail_vector_errors: list[float] = []
    correction_norms: list[float] = []
    update_counts: list[float] = []
    latest_ages: list[float] = []
    available = 0
    tail_available = 0
    tail_total = 0

    for sample in samples:
        candidate = candidates[sample.row_index]
        baseline_error = math.hypot(
            sample.estimated_rvx - sample.truth_rvx,
            sample.estimated_rvy - sample.truth_rvy,
        )
        candidate_error = math.hypot(
            candidate.relative_velocity_x - sample.truth_rvx,
            candidate.relative_velocity_y - sample.truth_rvy,
        )
        baseline_relative_errors.append(baseline_error)
        candidate_relative_errors.append(candidate_error)
        if candidate.valid:
            available += 1
            correction_norms.append(math.hypot(candidate.correction_x, candidate.correction_y))
            update_counts.append(float(candidate.accepted_update_count))
            if candidate.latest_age_s is not None:
                latest_ages.append(candidate.latest_age_s)
        if sample.in_long_speed_break_tail:
            tail_total += 1
            tail_available += int(candidate.valid)
            baseline_cos = cosine(
                sample.estimated_rvx,
                sample.estimated_rvy,
                sample.truth_rvx,
                sample.truth_rvy,
            )
            candidate_cos = cosine(
                candidate.relative_velocity_x,
                candidate.relative_velocity_y,
                sample.truth_rvx,
                sample.truth_rvy,
            )
            if baseline_cos is not None:
                baseline_tail_cosines.append(baseline_cos)
            if candidate_cos is not None:
                candidate_tail_cosines.append(candidate_cos)
            baseline_tail_vector_errors.append(baseline_error)
            candidate_tail_vector_errors.append(candidate_error)

    return {
        "sample_count": len(samples),
        "candidate_available_count": available,
        "candidate_available_fraction": fraction(available, len(samples)),
        "candidate_fallback_count": len(samples) - available,
        "long_speed_break_tail_candidate_available_fraction": fraction(
            tail_available, tail_total
        ),
        "history_correction_norm_mps": summary(correction_norms),
        "history_accepted_update_count": summary(update_counts),
        "latest_correction_age_s": summary(latest_ages),
        "baseline_relative_velocity_error_mps": summary(baseline_relative_errors),
        "candidate_relative_velocity_error_mps": summary(candidate_relative_errors),
        "baseline_long_break_tail_direction_cosine": summary(baseline_tail_cosines),
        "candidate_long_break_tail_direction_cosine": summary(candidate_tail_cosines),
        "baseline_long_break_tail_vector_error_mps": summary(
            baseline_tail_vector_errors
        ),
        "candidate_long_break_tail_vector_error_mps": summary(
            candidate_tail_vector_errors
        ),
    }


def evaluate_episode(bag: Path, helper: Path) -> dict[str, Any]:
    rows = load_rows(bag)
    samples = load_samples(bag)
    sample_map = {sample.row_index: sample for sample in samples}
    events = load_replay_events(bag)
    history_index = build_history_index(events)
    candidates = {
        sample.row_index: history_candidate(sample, history_index)
        for sample in samples
    }

    # Reuse the same provenance check as C1: production estimated deck velocity must
    # match the latest causal replay posterior velocity exactly on the frozen bags.
    provenance_errors: list[float] = []
    for sample in samples:
        latest_index = bisect.bisect_right(
            history_index.bag_times, sample.time_s + TIME_TOLERANCE_S
        ) - 1
        if latest_index < 0:
            continue
        event = history_index.events[latest_index]
        if event.estimate_valid:
            provenance_errors.append(math.hypot(
                sample.estimated_deck_vx - event.velocity_x,
                sample.estimated_deck_vy - event.velocity_y,
            ))
    provenance = summary(provenance_errors)
    provenance_p95 = provenance["p95"]
    provenance_pass = bool(
        provenance_p95 is not None
        and float(provenance_p95) <= PROVENANCE_P95_LIMIT_MPS
    )

    metrics = estimator_metrics(samples, candidates)
    metrics["provenance_velocity_error_mps"] = provenance

    solve = single_helper_solver(helper)
    sequential_events: list[dict[str, Any]] = []
    for event_index, event in enumerate(speed_break_events(rows)):
        selected = event_window_samples(rows, sample_map, event, SEQUENTIAL_WINDOW_S)
        if selected is None:
            sequential_events.append({
                "event_index": event_index,
                "available": False,
                "history_candidate_available": False,
            })
            continue
        sequence_samples, start_index = selected
        history_available = all(
            candidates[sample.row_index].valid for sample in sequence_samples
        )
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
            tail_points = [
                point for point in points
                if point.sample.time_s >= event.endpoint_time_s - TAIL_S - TIME_TOLERANCE_S
            ]
            variants[variant] = {
                "sequence": summarize_sequence_points(points),
                "last_0p20s": summarize_sequence_points(tail_points),
            }
        sequential_events.append({
            "event_index": event_index,
            "available": True,
            "history_candidate_available": history_available,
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
        "long_speed_break_event_count": len(sequential_events),
        "sequential_events": sequential_events,
    }


def aggregate_estimator(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    sample_count = 0
    available = 0
    tail_total = 0
    tail_available = 0
    baseline_worst: float | None = None
    candidate_worst: float | None = None
    for episode in episodes:
        metrics = episode["metrics"]
        count = int(metrics["sample_count"])
        sample_count += count
        available += int(metrics["candidate_available_count"])
        tail_count = int(metrics["baseline_long_break_tail_vector_error_mps"]["count"])
        tail_fraction = metrics["long_speed_break_tail_candidate_available_fraction"]
        if tail_fraction is not None:
            tail_total += tail_count
            tail_available += round(tail_count * float(tail_fraction))
        b0_p95 = metrics["baseline_relative_velocity_error_mps"]["p95"]
        candidate_p95 = metrics["candidate_relative_velocity_error_mps"]["p95"]
        if b0_p95 is not None:
            baseline_worst = max(
                baseline_worst if baseline_worst is not None else float(b0_p95),
                float(b0_p95),
            )
        if candidate_p95 is not None:
            candidate_worst = max(
                candidate_worst if candidate_worst is not None else float(candidate_p95),
                float(candidate_p95),
            )
    ratio = (
        candidate_worst / baseline_worst
        if candidate_worst is not None and baseline_worst is not None and baseline_worst > 0.0
        else None
    )
    return {
        "sample_count": sample_count,
        "candidate_available_fraction": fraction(available, sample_count),
        "long_speed_break_tail_candidate_available_fraction": fraction(
            tail_available, tail_total
        ),
        "baseline_worst_episode_relative_velocity_p95_mps": baseline_worst,
        "candidate_worst_episode_relative_velocity_p95_mps": candidate_worst,
        "candidate_to_baseline_worst_p95_ratio": ratio,
        "material_regression_guard_pass": bool(
            ratio is not None and ratio <= MAX_RELATIVE_VELOCITY_P95_RATIO
        ),
    }


def aggregate_sequential(
    episodes: Sequence[dict[str, Any]], variant: str
) -> dict[str, Any]:
    reductions: list[float] = []
    projections: list[float] = []
    improving = worsening = neutral = 0
    solve_failures = contract_violations = 0
    event_count = available_event_count = 0
    history_available_event_count = 0
    episode_effects: dict[str, list[float]] = defaultdict(list)

    for episode in episodes:
        for event in episode["sequential_events"]:
            event_count += 1
            if not event["available"]:
                continue
            available_event_count += 1
            history_available_event_count += int(event["history_candidate_available"])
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
    episode_means = {
        name: sum(values) / len(values) for name, values in episode_effects.items()
    }
    positive_episode_count = sum(value > 0.0 for value in episode_means.values())
    return {
        "event_count": event_count,
        "available_event_count": available_event_count,
        "history_candidate_available_event_count": history_available_event_count,
        "scored_sample_count": scored,
        "solve_failure_count": solve_failures,
        "command_contract_violation_count": contract_violations,
        "improving_fraction_gt_0p005": fraction(improving, scored),
        "worsening_fraction_gt_0p005": fraction(worsening, scored),
        "neutral_fraction": fraction(neutral, scored),
        "mean_one_step_true_speed_reduction_mps": (
            sum(reductions) / len(reductions) if reductions else None
        ),
        "mean_delta_projection_along_true_vrel_mps2": (
            sum(projections) / len(projections) if projections else None
        ),
        "positive_effect_episode_count": positive_episode_count,
        "episode_mean_effects_mps": episode_means,
    }


def history_gate(
    provenance_pass: bool,
    estimator: dict[str, Any],
    sequential: dict[str, Any],
) -> bool:
    return bool(
        provenance_pass
        and estimator["material_regression_guard_pass"]
        and sequential["available_event_count"] == sequential["event_count"]
        and sequential["history_candidate_available_event_count"] == sequential["event_count"]
        and sequential["solve_failure_count"] == 0
        and sequential["command_contract_violation_count"] == 0
        and sequential["improving_fraction_gt_0p005"] is not None
        and sequential["improving_fraction_gt_0p005"] >= MIN_IMPROVING_FRACTION
        and sequential["worsening_fraction_gt_0p005"] is not None
        and sequential["worsening_fraction_gt_0p005"] <= MAX_WORSENING_FRACTION
        and sequential["mean_one_step_true_speed_reduction_mps"] is not None
        and sequential["mean_one_step_true_speed_reduction_mps"] >= MIN_MEAN_REDUCTION_MPS
        and sequential["positive_effect_episode_count"] >= MIN_POSITIVE_EPISODE_COUNT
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
    provenance_pass = all(
        bool(episode["estimator_replay_provenance_pass"]) for episode in episodes
    )
    estimator = aggregate_estimator(episodes)
    sequential = {
        variant: aggregate_sequential(episodes, variant) for variant in VARIANTS
    }
    supported = history_gate(provenance_pass, estimator, sequential[HISTORY])
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline physical scoring and oracle upper bound only",
        "future_horizontal_twist_usage": "none",
        "production_change": False,
        "history_window_s": HISTORY_WINDOW_S,
        "latest_event_max_age_s": LATEST_EVENT_MAX_AGE_S,
        "history_event_weight": 1.0,
        "sequential_window_s": SEQUENTIAL_WINDOW_S,
        "variants": list(VARIANTS),
        "pre_registered_gate": {
            "all_qualifying_events_history_available": True,
            "strict_solve_and_command_contract_required": True,
            "tail_improving_fraction_minimum": MIN_IMPROVING_FRACTION,
            "tail_worsening_fraction_maximum": MAX_WORSENING_FRACTION,
            "tail_mean_one_step_reduction_mps_minimum": MIN_MEAN_REDUCTION_MPS,
            "positive_effect_episode_count_minimum": MIN_POSITIVE_EPISODE_COUNT,
            "candidate_to_baseline_worst_p95_maximum": MAX_RELATIVE_VELOCITY_P95_RATIO,
        },
        "episodes": episodes,
        "estimator_replay_provenance_pass": provenance_pass,
        "aggregate_estimator": estimator,
        "aggregate_sequential": sequential,
        "supported": supported,
        "conclusion": (
            "INNOVATION_HISTORY_RELATIVE_VELOCITY_SUPPORTED_FOR_PRODUCTION_SHADOW"
            if supported
            else "INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if provenance_pass else 2


if __name__ == "__main__":
    raise SystemExit(main())
