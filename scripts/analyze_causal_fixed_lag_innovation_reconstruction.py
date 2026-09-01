#!/usr/bin/env python3
"""Frozen two-bin causal fixed-lag innovation reconstruction evaluator.

Coefficients are identified only on combined_s1 + rigid_body_motion_s1 from offline
physical deck-velocity residuals, then frozen before four held-out episodes are scored.
Candidate features use only causal accepted TargetStateEstimator velocity innovations.
This script never modifies production state and never runs SITL.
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

import numpy as np

from analyze_causal_relative_velocity_innovation_history import (
    HISTORY_WINDOW_S, LATEST_EVENT_MAX_AGE_S, SEQUENTIAL_WINDOW_S, TAIL_S,
    TIME_TOLERANCE_S, event_is_continuous_update,
)
from analyze_causal_relative_velocity_innovation_lead import (
    PROVENANCE_P95_LIMIT_MPS, SequencePoint, cosine, finite,
    helper_row_with_relative_velocity, load_replay_events, summarize_sequence_points,
    summary,
)
from analyze_readiness_acceleration_direction_governor import (
    MAX_ACCELERATION_MPS2, MAX_INCREMENT_MPS2, episode_name, load_rows, scenario_name,
)
from analyze_readiness_break_local_dynamics import interpolate_physical
from analyze_prediction_informed_mpc_reference_counterfactual import nearest_index
from analyze_readiness_relative_mpc_oracle_decomposition import (
    SampleInput, load_samples, one_step_true_speed, projection_along_true_vrel,
)
from analyze_readiness_sequential_oracle_command_history import (
    event_window_samples, single_helper_solver, speed_break_events,
)
from dynamic_physical_truth import load_physical_truth
from evaluate_deck_motion_shadow import load_ros_modules

RECENT_BOUNDARY_S = 0.20
MAX_DESIGN_CONDITION = 1.0e4
MIN_IMPROVING_FRACTION = 0.70
MAX_WORSENING_FRACTION = 0.15
MIN_MEAN_REDUCTION_MPS = 0.005
MAX_RELATIVE_VELOCITY_P95_RATIO = 1.10
LIMIT_TOLERANCE = 1.0e-6
FROZEN_W_RECENT = 1.0841008128249028
FROZEN_W_OLD = -0.24123558180605872
EVENT_TIME_SOURCES = ("bag", "receipt")
MPC_STATE_TOPIC = "/landing/relative_mpc/current_state"
CONTROL_QUERY_PAIR_TOLERANCE_S = 0.03

DESIGN_EPISODES = frozenset({"combined_s1", "rigid_body_motion_s1"})
HELD_OUT_EPISODES = frozenset({
    "combined_s2", "combined_s3", "rigid_body_motion_s2", "rigid_body_motion_s3"
})
ALL_EPISODES = DESIGN_EPISODES | HELD_OUT_EPISODES

BASELINE = "BASELINE_ESTIMATED_RELATIVE_VELOCITY"
RECONSTRUCTION = "FIXED_LAG_INNOVATION_RECONSTRUCTION"
ORACLE = "ORACLE_RELATIVE_VELOCITY_UPPER_BOUND"
VARIANTS = (BASELINE, RECONSTRUCTION, ORACLE)

NOT_IDENTIFIABLE = "FIXED_LAG_INNOVATION_RECONSTRUCTION_NOT_IDENTIFIABLE"
SUPPORTED = "FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN"
NOT_SUPPORTED = "FIXED_LAG_INNOVATION_RECONSTRUCTION_NOT_SUPPORTED"


@dataclass(frozen=True)
class TwoBinFeature:
    valid: bool
    latest_age_s: float | None
    recent_x: float
    recent_y: float
    old_x: float
    old_y: float
    recent_count: int
    old_count: int


@dataclass(frozen=True)
class FixedLagFit:
    identifiable: bool
    row_count: int
    rank: int
    singular_values: tuple[float, ...]
    condition_number: float | None
    w_recent: float | None
    w_old: float | None
    residual_rmse_mps: float | None
    residual_p95_mps: float | None


@dataclass(frozen=True)
class ReconstructionCandidate:
    valid: bool
    correction_x: float
    correction_y: float
    latest_age_s: float | None
    recent_x: float
    recent_y: float
    old_x: float
    old_y: float
    recent_count: int
    old_count: int
    relative_velocity_x: float
    relative_velocity_y: float
    deck_velocity_x: float
    deck_velocity_y: float


@dataclass(frozen=True)
class CausalHistoryIndex:
    events: tuple[Any, ...]
    availability_times: tuple[float, ...]
    event_times: tuple[float, ...]
    prefix_correction_x: tuple[float, ...]
    prefix_correction_y: tuple[float, ...]
    prefix_valid_count: tuple[int, ...]
    segment_start_time_s: tuple[float | None, ...]


def build_causal_history_index(
    events: Sequence[Any], event_time_source: str,
) -> CausalHistoryIndex:
    if not events:
        raise ValueError("history index requires at least one replay event")
    if event_time_source not in EVENT_TIME_SOURCES:
        raise ValueError(f"unknown event time source: {event_time_source}")
    event_times = [
        event.bag_time_s if event_time_source == "bag" else event.receipt_time_s
        for event in events
    ]
    availability_times = [event.bag_time_s for event in events]
    if not finite(event_times) or not finite(availability_times):
        raise ValueError("history event times must be finite")
    if any(event_times[i] < event_times[i - 1] - TIME_TOLERANCE_S for i in range(1, len(event_times))):
        raise ValueError("selected history event time must be monotonic")
    if any(availability_times[i] < availability_times[i - 1] - TIME_TOLERANCE_S for i in range(1, len(availability_times))):
        raise ValueError("history availability time must be monotonic")

    prefix_x = [0.0]
    prefix_y = [0.0]
    prefix_count = [0]
    segment_starts: list[float | None] = []
    active_start: float | None = None
    previous: Any | None = None
    for event, event_time_s in zip(events, event_times):
        if previous is not None:
            if event.sequence != previous.sequence + 1:
                raise ValueError("replay sequence must remain contiguous")
            if event.sample_time_s <= previous.sample_time_s + TIME_TOLERANCE_S:
                active_start = None
        valid = event_is_continuous_update(event)
        if valid:
            if active_start is None:
                active_start = event_time_s
            prefix_x.append(prefix_x[-1] + float(event.correction_x))
            prefix_y.append(prefix_y[-1] + float(event.correction_y))
            prefix_count.append(prefix_count[-1] + 1)
            segment_starts.append(active_start)
        else:
            active_start = None
            prefix_x.append(prefix_x[-1])
            prefix_y.append(prefix_y[-1])
            prefix_count.append(prefix_count[-1])
            segment_starts.append(None)
        previous = event
    return CausalHistoryIndex(
        events=tuple(events),
        availability_times=tuple(availability_times),
        event_times=tuple(event_times),
        prefix_correction_x=tuple(prefix_x),
        prefix_correction_y=tuple(prefix_y),
        prefix_valid_count=tuple(prefix_count),
        segment_start_time_s=tuple(segment_starts),
    )


def _pd(prefix: Sequence[float | int], left: int, right: int) -> float:
    return float(prefix[right] - prefix[left])


def two_bin_feature(
    sample: SampleInput, index: Any, query_time_s: float | None = None,
    availability_time_s: float | None = None,
) -> TwoBinFeature:
    query_time_s = sample.time_s if query_time_s is None else float(query_time_s)
    availability_time_s = sample.time_s if availability_time_s is None else float(availability_time_s)
    event_times = index.event_times if hasattr(index, "event_times") else index.bag_times
    availability_times = (
        index.availability_times if hasattr(index, "availability_times") else index.bag_times
    )
    latest_index = bisect.bisect_right(
        availability_times, availability_time_s + TIME_TOLERANCE_S
    ) - 1
    if latest_index < 0:
        return TwoBinFeature(False, None, 0.0, 0.0, 0.0, 0.0, 0, 0)
    latest = index.events[latest_index]
    age_s = query_time_s - event_times[latest_index]
    if not (
        event_is_continuous_update(latest)
        and math.isfinite(age_s)
        and -TIME_TOLERANCE_S <= age_s <= LATEST_EVENT_MAX_AGE_S + TIME_TOLERANCE_S
    ):
        return TwoBinFeature(False, age_s if math.isfinite(age_s) else None, 0.0, 0.0, 0.0, 0.0, 0, 0)

    oldest_boundary = query_time_s - HISTORY_WINDOW_S
    segment_start = index.segment_start_time_s[latest_index]
    if segment_start is None or segment_start > oldest_boundary + TIME_TOLERANCE_S:
        return TwoBinFeature(False, age_s, 0.0, 0.0, 0.0, 0.0, 0, 0)

    # Inherited history: t-0.40 < event <= t. Exact age 0.20 belongs to recent.
    oldest_left = bisect.bisect_right(
        event_times, oldest_boundary + TIME_TOLERANCE_S, 0, latest_index + 1
    )
    recent_boundary = query_time_s - RECENT_BOUNDARY_S
    recent_left = bisect.bisect_left(
        event_times, recent_boundary - TIME_TOLERANCE_S, 0, latest_index + 1
    )
    recent_left = max(oldest_left, min(recent_left, latest_index + 1))
    right = latest_index + 1

    old_x = _pd(index.prefix_correction_x, oldest_left, recent_left)
    old_y = _pd(index.prefix_correction_y, oldest_left, recent_left)
    recent_x = _pd(index.prefix_correction_x, recent_left, right)
    recent_y = _pd(index.prefix_correction_y, recent_left, right)
    old_count = int(_pd(index.prefix_valid_count, oldest_left, recent_left))
    recent_count = int(_pd(index.prefix_valid_count, recent_left, right))
    if recent_count <= 0 or not finite((recent_x, recent_y, old_x, old_y)):
        return TwoBinFeature(False, age_s, 0.0, 0.0, 0.0, 0.0, 0, 0)
    return TwoBinFeature(True, age_s, recent_x, recent_y, old_x, old_y, recent_count, old_count)


def fit_fixed_lag_coefficients(matrix: Sequence[Sequence[float]], targets: Sequence[float]) -> FixedLagFit:
    x = np.asarray(matrix, dtype=float)
    y = np.asarray(targets, dtype=float)
    if x.ndim != 2 or x.shape[1:] != (2,) or y.ndim != 1 or x.shape[0] != y.shape[0]:
        raise ValueError("design matrix must be N x 2 with one target per row")
    rows = int(x.shape[0])
    if rows <= 2 or not np.isfinite(x).all() or not np.isfinite(y).all():
        return FixedLagFit(False, rows, 0, (), None, None, None, None, None)
    coeff, _residuals, rank, singular_values = np.linalg.lstsq(x, y, rcond=None)
    singular = tuple(float(v) for v in singular_values)
    condition = None
    if len(singular) == 2 and finite(singular) and singular[-1] > 0.0:
        condition = singular[0] / singular[-1]
    identifiable = bool(
        int(rank) == 2 and condition is not None and math.isfinite(condition)
        and condition <= MAX_DESIGN_CONDITION and np.isfinite(coeff).all()
    )
    if not identifiable:
        return FixedLagFit(False, rows, int(rank), singular, condition, None, None, None, None)
    residual = x @ coeff - y
    return FixedLagFit(
        True, rows, int(rank), singular, condition, float(coeff[0]), float(coeff[1]),
        float(math.sqrt(float(np.mean(residual * residual)))),
        float(np.percentile(np.abs(residual), 95.0)),
    )


def reconstruction_candidate(sample: SampleInput, feature: TwoBinFeature, fit: FixedLagFit) -> ReconstructionCandidate:
    if not feature.valid or not fit.identifiable or fit.w_recent is None or fit.w_old is None:
        return ReconstructionCandidate(
            False, 0.0, 0.0, feature.latest_age_s,
            feature.recent_x, feature.recent_y, feature.old_x, feature.old_y,
            feature.recent_count, feature.old_count,
            sample.estimated_rvx, sample.estimated_rvy,
            sample.estimated_deck_vx, sample.estimated_deck_vy,
        )
    cx = fit.w_recent * feature.recent_x + fit.w_old * feature.old_x
    cy = fit.w_recent * feature.recent_y + fit.w_old * feature.old_y
    if not finite((cx, cy)):
        raise ValueError("fixed-lag reconstruction produced nonfinite correction")
    return ReconstructionCandidate(
        True, cx, cy, feature.latest_age_s,
        feature.recent_x, feature.recent_y, feature.old_x, feature.old_y,
        feature.recent_count, feature.old_count,
        sample.estimated_rvx + cx, sample.estimated_rvy + cy,
        sample.estimated_deck_vx + cx, sample.estimated_deck_vy + cy,
    )


def validate_episode_roles(bags: Sequence[Path]) -> dict[str, Path]:
    mapping: dict[str, Path] = {}
    for bag in bags:
        name = episode_name(bag)
        if name not in ALL_EPISODES:
            raise ValueError(f"unknown frozen episode: {name}")
        if name in mapping:
            raise ValueError(f"duplicate frozen episode: {name}")
        mapping[name] = bag
    missing = sorted(ALL_EPISODES - mapping.keys())
    if missing:
        raise ValueError(f"missing frozen episodes: {missing}")
    return mapping


def load_control_query_clock(bag: Path) -> list[tuple[float, float]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    if MPC_STATE_TOPIC not in topic_types:
        raise RuntimeError(f"{bag}: missing {MPC_STATE_TOPIC}")
    message_type = get_message(topic_types[MPC_STATE_TOPIC])
    pairs: list[tuple[float, float]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != MPC_STATE_TOPIC:
            continue
        message = deserialize_message(serialized, message_type)
        query_time_s = float(message.header.stamp.sec) + 1.0e-9 * float(message.header.stamp.nanosec)
        bag_time_s = timestamp_ns * 1.0e-9
        if not finite((bag_time_s, query_time_s)):
            raise ValueError("control query clock fields must be finite")
        pairs.append((bag_time_s, query_time_s))
    if not pairs:
        raise RuntimeError(f"{bag}: no {MPC_STATE_TOPIC} query clock samples")
    return pairs


def query_time_map(
    samples: Sequence[SampleInput], bag: Path, event_time_source: str,
) -> dict[int, float]:
    if event_time_source == "bag":
        return {sample.row_index: sample.time_s for sample in samples}
    pairs = load_control_query_clock(bag)
    bag_times = [pair[0] for pair in pairs]
    output: dict[int, float] = {}
    for sample in samples:
        index = nearest_index(bag_times, sample.time_s)
        if index is None or abs(bag_times[index] - sample.time_s) > CONTROL_QUERY_PAIR_TOLERANCE_S:
            raise RuntimeError(f"{bag}: no control query clock near sample {sample.row_index}")
        output[sample.row_index] = pairs[index][1]
    return output


def load_episode_context(bag: Path, event_time_source: str = "bag") -> dict[str, Any]:
    rows = load_rows(bag)
    samples = load_samples(bag)
    events = load_replay_events(bag)
    index = build_causal_history_index(events, event_time_source)
    query_times = query_time_map(samples, bag, event_time_source)
    features = {
        s.row_index: two_bin_feature(
            s, index, query_times[s.row_index], availability_time_s=s.time_s
        )
        for s in samples
    }
    physical_deck, _physical_uav = load_physical_truth(bag)
    provenance_errors: list[float] = []
    for sample in samples:
        i = bisect.bisect_right(
            index.availability_times, sample.time_s + TIME_TOLERANCE_S
        ) - 1
        if i >= 0 and index.events[i].estimate_valid:
            event = index.events[i]
            provenance_errors.append(math.hypot(
                sample.estimated_deck_vx - event.velocity_x,
                sample.estimated_deck_vy - event.velocity_y,
            ))
    provenance = summary(provenance_errors)
    p95 = provenance["p95"]
    return {
        "bag": bag, "episode": episode_name(bag), "scenario": scenario_name(bag),
        "rows": rows, "samples": samples,
        "sample_map": {s.row_index: s for s in samples},
        "features": features, "query_times": query_times, "physical_deck": physical_deck,
        "event_count": len(events), "event_time_source": event_time_source,
        "provenance": provenance,
        "provenance_pass": bool(p95 is not None and float(p95) <= PROVENANCE_P95_LIMIT_MPS),
    }


def frozen_applied_fit(
    matrix: Sequence[Sequence[float]], targets: Sequence[float], design_fit: FixedLagFit,
) -> FixedLagFit:
    if not design_fit.identifiable:
        return design_fit
    x = np.asarray(matrix, dtype=float)
    y = np.asarray(targets, dtype=float)
    coeff = np.asarray([FROZEN_W_RECENT, FROZEN_W_OLD], dtype=float)
    residual = x @ coeff - y
    return FixedLagFit(
        True, design_fit.row_count, design_fit.rank, design_fit.singular_values,
        design_fit.condition_number, FROZEN_W_RECENT, FROZEN_W_OLD,
        float(math.sqrt(float(np.mean(residual * residual)))),
        float(np.percentile(np.abs(residual), 95.0)),
    )


def build_design_matrix(contexts: Sequence[dict[str, Any]]) -> tuple[list[list[float]], list[float], dict[str, int]]:
    matrix: list[list[float]] = []
    targets: list[float] = []
    counts: dict[str, int] = {}
    for context in contexts:
        name = str(context["episode"])
        if name not in DESIGN_EPISODES:
            raise ValueError(f"held-out episode cannot enter design fit: {name}")
        count = 0
        for sample in context["samples"]:
            feature = context["features"][sample.row_index]
            if not feature.valid:
                continue
            truth = interpolate_physical(context["physical_deck"], sample.time_s)
            if truth is None:
                continue
            rx = truth.velocity_north_mps - sample.estimated_deck_vx
            ry = truth.velocity_east_mps - sample.estimated_deck_vy
            values = (feature.recent_x, feature.old_x, rx, feature.recent_y, feature.old_y, ry)
            if not finite(values):
                continue
            matrix += [[feature.recent_x, feature.old_x], [feature.recent_y, feature.old_y]]
            targets += [rx, ry]
            count += 2
        counts[name] = count
    return matrix, targets, counts


def sequence_relative_velocity(sample: SampleInput, variant: str, candidates: dict[int, ReconstructionCandidate]) -> tuple[float, float]:
    if variant == BASELINE:
        return sample.estimated_rvx, sample.estimated_rvy
    if variant == RECONSTRUCTION:
        c = candidates[sample.row_index]
        return c.relative_velocity_x, c.relative_velocity_y
    if variant == ORACLE:
        return sample.truth_rvx, sample.truth_rvy
    raise ValueError(f"unknown variant: {variant}")


def run_sequence(
    samples: Sequence[SampleInput], variant: str,
    candidates: dict[int, ReconstructionCandidate],
    initial_previous_x: float, initial_previous_y: float,
    solver: Callable[[tuple[float, ...]], tuple[bool, float, float]],
) -> list[SequencePoint]:
    px, py = float(initial_previous_x), float(initial_previous_y)
    points: list[SequencePoint] = []
    for sample in samples:
        rvx, rvy = sequence_relative_velocity(sample, variant, candidates)
        solved, cx, cy = solver(helper_row_with_relative_velocity(sample, rvx, rvy, px, py))
        contract = bool(
            solved and finite((cx, cy))
            and abs(cx) <= MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE
            and abs(cy) <= MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE
            and abs(cx - px) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
            and abs(cy - py) <= MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE
        )
        if solved and finite((cx, cy)):
            reduction = one_step_true_speed(sample, sample.baseline_x, sample.baseline_y) - one_step_true_speed(sample, cx, cy)
            projection = projection_along_true_vrel(cx - sample.baseline_x, cy - sample.baseline_y, sample.truth_rvx, sample.truth_rvy)
        else:
            reduction, projection = math.nan, None
        points.append(SequencePoint(sample, bool(solved), float(cx), float(cy), px, py, contract, reduction, projection))
        if not solved or not finite((cx, cy)):
            break
        px, py = float(cx), float(cy)
    return points


def estimator_metrics(samples: Sequence[SampleInput], candidates: dict[int, ReconstructionCandidate], physical_deck: Sequence[Any]) -> dict[str, Any]:
    values: dict[str, list[float]] = defaultdict(list)
    available = tail_available = tail_total = 0
    for sample in samples:
        c = candidates[sample.row_index]
        truth = interpolate_physical(physical_deck, sample.time_s)
        if truth is not None:
            values["baseline_deck"].append(math.hypot(sample.estimated_deck_vx - truth.velocity_north_mps, sample.estimated_deck_vy - truth.velocity_east_mps))
            values["candidate_deck"].append(math.hypot(c.deck_velocity_x - truth.velocity_north_mps, c.deck_velocity_y - truth.velocity_east_mps))
        b_err = math.hypot(sample.estimated_rvx - sample.truth_rvx, sample.estimated_rvy - sample.truth_rvy)
        c_err = math.hypot(c.relative_velocity_x - sample.truth_rvx, c.relative_velocity_y - sample.truth_rvy)
        values["baseline_rel"].append(b_err)
        values["candidate_rel"].append(c_err)
        if c.valid:
            available += 1
            values["correction"].append(math.hypot(c.correction_x, c.correction_y))
            values["recent_norm"].append(math.hypot(c.recent_x, c.recent_y))
            values["old_norm"].append(math.hypot(c.old_x, c.old_y))
            values["recent_count"].append(float(c.recent_count))
            values["old_count"].append(float(c.old_count))
            if c.latest_age_s is not None:
                values["age"].append(c.latest_age_s)
        if sample.in_long_speed_break_tail:
            tail_total += 1
            tail_available += int(c.valid)
            b_cos = cosine(sample.estimated_rvx, sample.estimated_rvy, sample.truth_rvx, sample.truth_rvy)
            c_cos = cosine(c.relative_velocity_x, c.relative_velocity_y, sample.truth_rvx, sample.truth_rvy)
            if b_cos is not None:
                values["baseline_cos"].append(b_cos)
            if c_cos is not None:
                values["candidate_cos"].append(c_cos)
            values["baseline_tail"].append(b_err)
            values["candidate_tail"].append(c_err)
    return {
        "sample_count": len(samples),
        "candidate_available_count": available,
        "candidate_available_fraction": available / len(samples) if samples else None,
        "candidate_fallback_count": len(samples) - available,
        "long_speed_break_tail_candidate_available_fraction": tail_available / tail_total if tail_total else None,
        "recent_bin_accepted_update_count": summary(values["recent_count"]),
        "old_bin_accepted_update_count": summary(values["old_count"]),
        "recent_bin_sum_norm_mps": summary(values["recent_norm"]),
        "old_bin_sum_norm_mps": summary(values["old_norm"]),
        "reconstruction_correction_norm_mps": summary(values["correction"]),
        "latest_correction_age_s": summary(values["age"]),
        "baseline_deck_velocity_error_mps": summary(values["baseline_deck"]),
        "candidate_deck_velocity_error_mps": summary(values["candidate_deck"]),
        "baseline_relative_velocity_error_mps": summary(values["baseline_rel"]),
        "candidate_relative_velocity_error_mps": summary(values["candidate_rel"]),
        "baseline_long_break_tail_direction_cosine": summary(values["baseline_cos"]),
        "candidate_long_break_tail_direction_cosine": summary(values["candidate_cos"]),
        "baseline_long_break_tail_vector_error_mps": summary(values["baseline_tail"]),
        "candidate_long_break_tail_vector_error_mps": summary(values["candidate_tail"]),
    }


def evaluate_context(context: dict[str, Any], fit: FixedLagFit, helper: Path) -> dict[str, Any]:
    samples = context["samples"]
    candidates = {s.row_index: reconstruction_candidate(s, context["features"][s.row_index], fit) for s in samples}
    metrics = estimator_metrics(samples, candidates, context["physical_deck"])
    metrics["provenance_velocity_error_mps"] = context["provenance"]
    solve = single_helper_solver(helper)
    event_results: list[dict[str, Any]] = []
    for event_index, event in enumerate(speed_break_events(context["rows"])):
        selected = event_window_samples(context["rows"], context["sample_map"], event, SEQUENTIAL_WINDOW_S)
        if selected is None:
            event_results.append({"event_index": event_index, "available": False, "candidate_available": False})
            continue
        sequence_samples, start_index = selected
        initial = context["rows"][start_index - 1]
        variants: dict[str, Any] = {}
        for variant in VARIANTS:
            points = run_sequence(sequence_samples, variant, candidates, initial.baseline_x, initial.baseline_y, solve)
            tail = [p for p in points if p.sample.time_s >= event.endpoint_time_s - TAIL_S - TIME_TOLERANCE_S]
            variants[variant] = {"sequence": summarize_sequence_points(points), "last_0p20s": summarize_sequence_points(tail)}
        event_results.append({
            "event_index": event_index, "available": True,
            "candidate_available": all(candidates[s.row_index].valid for s in sequence_samples),
            "endpoint_time_s": event.endpoint_time_s, "variants": variants,
        })
    return {
        "bag": str(context["bag"]), "scenario": context["scenario"], "episode": context["episode"],
        "role": "design" if context["episode"] in DESIGN_EPISODES else "held_out",
        "estimator_replay_event_count": context["event_count"],
        "estimator_replay_provenance_pass": context["provenance_pass"],
        "metrics": metrics, "long_speed_break_event_count": len(event_results),
        "sequential_events": event_results,
    }


def aggregate_estimator(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    samples = available = tail_total = tail_available = 0
    bworst = cworst = None
    for episode in episodes:
        m = episode["metrics"]
        count = int(m["sample_count"]); samples += count; available += int(m["candidate_available_count"])
        tail_count = int(m["baseline_long_break_tail_vector_error_mps"]["count"])
        if m["long_speed_break_tail_candidate_available_fraction"] is not None:
            tail_total += tail_count
            tail_available += round(tail_count * float(m["long_speed_break_tail_candidate_available_fraction"]))
        bp95 = m["baseline_relative_velocity_error_mps"]["p95"]
        cp95 = m["candidate_relative_velocity_error_mps"]["p95"]
        if bp95 is not None: bworst = max(float(bp95), bworst if bworst is not None else float(bp95))
        if cp95 is not None: cworst = max(float(cp95), cworst if cworst is not None else float(cp95))
    ratio = cworst / bworst if cworst is not None and bworst is not None and bworst > 0.0 else None
    return {
        "sample_count": samples,
        "candidate_available_fraction": available / samples if samples else None,
        "long_speed_break_tail_candidate_available_fraction": tail_available / tail_total if tail_total else None,
        "baseline_worst_episode_relative_velocity_p95_mps": bworst,
        "candidate_worst_episode_relative_velocity_p95_mps": cworst,
        "candidate_to_baseline_worst_p95_ratio": ratio,
        "material_regression_guard_pass": bool(ratio is not None and ratio <= MAX_RELATIVE_VELOCITY_P95_RATIO),
    }


def aggregate_sequential(episodes: Sequence[dict[str, Any]], variant: str) -> dict[str, Any]:
    reductions: list[float] = []; projections: list[float] = []
    improving = worsening = neutral = solve_failures = violations = 0
    event_count = available_events = candidate_events = 0
    effects: dict[str, list[float]] = defaultdict(list)
    for episode in episodes:
        for event in episode["sequential_events"]:
            event_count += 1
            if not event["available"]: continue
            available_events += 1; candidate_events += int(event["candidate_available"])
            seq = event["variants"][variant]["sequence"]; tail = event["variants"][variant]["last_0p20s"]
            solve_failures += int(seq["solve_failure_count"]); violations += int(seq["command_contract_violation_count"])
            count = int(tail["scored_sample_count"])
            if count:
                if tail["improving_fraction_gt_0p005"] is not None: improving += round(count * float(tail["improving_fraction_gt_0p005"]))
                if tail["worsening_fraction_gt_0p005"] is not None: worsening += round(count * float(tail["worsening_fraction_gt_0p005"]))
                if tail["neutral_fraction"] is not None: neutral += round(count * float(tail["neutral_fraction"]))
                mean = tail["one_step_true_speed_reduction_mps"]["mean"]
                proj = tail["delta_projection_along_true_vrel_mps2"]["mean"]
                if mean is not None: reductions += [float(mean)] * count; effects[episode["episode"]].append(float(mean))
                if proj is not None: projections += [float(proj)] * count
    scored = improving + worsening + neutral
    means = {name: sum(v) / len(v) for name, v in effects.items()}
    return {
        "event_count": event_count, "available_event_count": available_events,
        "candidate_available_event_count": candidate_events, "scored_sample_count": scored,
        "solve_failure_count": solve_failures, "command_contract_violation_count": violations,
        "improving_fraction_gt_0p005": improving / scored if scored else None,
        "worsening_fraction_gt_0p005": worsening / scored if scored else None,
        "neutral_fraction": neutral / scored if scored else None,
        "mean_one_step_true_speed_reduction_mps": sum(reductions) / len(reductions) if reductions else None,
        "mean_delta_projection_along_true_vrel_mps2": sum(projections) / len(projections) if projections else None,
        "positive_effect_episode_count": sum(v > 0.0 for v in means.values()),
        "episode_mean_effects_mps": means,
    }


def held_out_gate(provenance_pass: bool, fit: FixedLagFit, estimator: dict[str, Any], sequential: dict[str, Any]) -> bool:
    return bool(
        provenance_pass and fit.identifiable and estimator["material_regression_guard_pass"]
        and sequential["available_event_count"] == sequential["event_count"]
        and sequential["candidate_available_event_count"] == sequential["event_count"]
        and sequential["solve_failure_count"] == 0 and sequential["command_contract_violation_count"] == 0
        and sequential["improving_fraction_gt_0p005"] is not None and sequential["improving_fraction_gt_0p005"] >= MIN_IMPROVING_FRACTION
        and sequential["worsening_fraction_gt_0p005"] is not None and sequential["worsening_fraction_gt_0p005"] <= MAX_WORSENING_FRACTION
        and sequential["mean_one_step_true_speed_reduction_mps"] is not None and sequential["mean_one_step_true_speed_reduction_mps"] >= MIN_MEAN_REDUCTION_MPS
        and sequential["positive_effect_episode_count"] == len(HELD_OUT_EPISODES)
        and set(sequential["episode_mean_effects_mps"]) == HELD_OUT_EPISODES
    )


def conclusion_for(fit: FixedLagFit, supported: bool) -> str:
    if not fit.identifiable:
        return NOT_IDENTIFIABLE
    return SUPPORTED if supported else NOT_SUPPORTED


def fit_dict(fit: FixedLagFit, counts: dict[str, int]) -> dict[str, Any]:
    return {
        "identifiable": fit.identifiable, "fit_row_count": fit.row_count,
        "fit_row_count_by_episode": counts, "rank": fit.rank,
        "singular_values": list(fit.singular_values), "condition_number": fit.condition_number,
        "condition_number_maximum": MAX_DESIGN_CONDITION,
        "w_recent": fit.w_recent, "w_old": fit.w_old,
        "design_residual_rmse_mps": fit.residual_rmse_mps,
        "design_residual_p95_mps": fit.residual_p95_mps,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--event-time-source", choices=EVENT_TIME_SOURCES, default="bag")
    parser.add_argument("--helper", type=Path, default=Path("build/aruco_precision_landing_cpp/relative_mpc_reference_counterfactual"))
    args = parser.parse_args()
    helper = args.helper.resolve()
    if not helper.exists(): parser.error(f"counterfactual helper not found: {helper}")
    try: mapping = validate_episode_roles(args.bags)
    except ValueError as error: parser.error(str(error))
    contexts = {
        name: load_episode_context(path, args.event_time_source)
        for name, path in mapping.items()
    }
    matrix, targets, counts = build_design_matrix([contexts[name] for name in sorted(DESIGN_EPISODES)])
    fit = fit_fixed_lag_coefficients(matrix, targets)
    applied_fit = fit if args.event_time_source == "bag" else frozen_applied_fit(matrix, targets, fit)
    result: dict[str, Any] = {
        "schema_version": 2,
        "model": "two-bin shared-axis zero-intercept causal fixed-lag innovation reconstruction",
        "event_time_source": args.event_time_source,
        "history_window_s": HISTORY_WINDOW_S, "recent_boundary_s": RECENT_BOUNDARY_S,
        "oldest_boundary_inclusive": False, "latest_event_max_age_s": LATEST_EVENT_MAX_AGE_S,
        "design_episodes": sorted(DESIGN_EPISODES), "held_out_episodes": sorted(HELD_OUT_EPISODES),
        "ground_truth_usage": "design-only deck-velocity residual identification plus offline scoring/oracle; never candidate feature/runtime input",
        "future_horizontal_twist_usage": "none", "production_change": False,
        "design_fit": fit_dict(fit, counts),
        "applied_coefficients": {
            "source": "design_fit" if args.event_time_source == "bag" else "frozen_bag_time_design",
            "w_recent": applied_fit.w_recent,
            "w_old": applied_fit.w_old,
            "residual_rmse_mps_on_selected_timebase": applied_fit.residual_rmse_mps,
            "residual_p95_mps_on_selected_timebase": applied_fit.residual_p95_mps,
        },
    }
    if not fit.identifiable:
        result.update({"held_out_evaluated": False, "supported": False, "conclusion": conclusion_for(fit, False)})
        print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)); return 0
    episodes = [evaluate_context(contexts[name], applied_fit, helper) for name in sorted(ALL_EPISODES)]
    design = [e for e in episodes if e["role"] == "design"]
    held = [e for e in episodes if e["role"] == "held_out"]
    held_est = aggregate_estimator(held)
    held_seq = {variant: aggregate_sequential(held, variant) for variant in VARIANTS}
    provenance_pass = all(bool(e["estimator_replay_provenance_pass"]) for e in episodes)
    supported = held_out_gate(provenance_pass, fit, held_est, held_seq[RECONSTRUCTION])
    result.update({
        "held_out_evaluated": True, "variants": list(VARIANTS),
        "pre_registered_held_out_gate": {
            "all_qualifying_events_candidate_available": True,
            "strict_solve_and_command_contract_required": True,
            "tail_improving_fraction_minimum": MIN_IMPROVING_FRACTION,
            "tail_worsening_fraction_maximum": MAX_WORSENING_FRACTION,
            "tail_mean_one_step_reduction_mps_minimum": MIN_MEAN_REDUCTION_MPS,
            "positive_effect_episode_count_required": len(HELD_OUT_EPISODES),
            "candidate_to_baseline_worst_p95_maximum": MAX_RELATIVE_VELOCITY_P95_RATIO,
        },
        "episodes": episodes, "estimator_replay_provenance_pass": provenance_pass,
        "aggregate_design_estimator": aggregate_estimator(design),
        "aggregate_held_out_estimator": held_est,
        "aggregate_held_out_sequential": held_seq,
        "supported": supported, "conclusion": conclusion_for(fit, supported),
    })
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if provenance_pass else 2


if __name__ == "__main__":
    raise SystemExit(main())
