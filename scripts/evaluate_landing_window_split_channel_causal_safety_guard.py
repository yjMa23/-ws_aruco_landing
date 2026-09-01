#!/usr/bin/env python3
"""Offline qualification of split-channel causal Landing Window safety guards.

The guards are veto-only. Ground Truth is used only for offline scoring and never for
candidate construction. Dwell selection uses design bags only; held-out bags are scored
after selection and can never change the selected dwell.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Sequence

from analyze_causal_fixed_lag_innovation_reconstruction import (
    load_episode_context,
    reconstruction_candidate,
)
from analyze_readiness_relative_mpc_oracle_decomposition import SampleInput
from evaluate_deck_motion_shadow import load_ros_modules
from evaluate_dynamic_landing_window_truth_gate import (
    ENTER_HORIZONTAL_ERROR_M,
    ENTER_RELATIVE_SPEED_MPS,
    REQUIRED_DWELL_S,
    evaluate_episode as evaluate_original_truth_gate,
)
from evaluate_fixed_lag_landing_window_relative_speed_veto import (
    frozen_fit,
    score_transition_truth,
    evaluate_bag as evaluate_direct_speed_veto_bag,
)

HORIZONTAL_ERROR_BIT = 1 << 4
RELATIVE_SPEED_BIT = 1 << 5
TARGET_BITS = HORIZONTAL_ERROR_BIT | RELATIVE_SPEED_BIT
EXIT_HORIZONTAL_ERROR_M = 0.25
EXIT_RELATIVE_SPEED_MPS = 0.25
RAW_MARKER_MAX_AGE_S = 0.20
PERSISTENCE_GAP_RESET_S = 0.10
TIME_TOLERANCE_S = 1.0e-9
DWELL_GRID_S = (0.10, 0.15, 0.20, 0.25, 0.30)
MIN_AVAILABILITY = 0.95
MAX_CHANNEL_AGG_FALSE_VETO = 0.15
MAX_CHANNEL_EPISODE_FALSE_VETO = 0.25
MAX_COMBINED_AGG_FALSE_VETO = 0.20
MAX_COMBINED_EPISODE_FALSE_VETO = 0.30
TRANSITION_MATCH_TOLERANCE_S = 0.15
MARKER_TOPIC = "/landing/marker_pose_ned"
LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"

SUPPORTED = "LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD_SUPPORTED_FOR_SHADOW_DESIGN"
VELOCITY_NOT_SUPPORTED = "LANDING_WINDOW_VELOCITY_CAUSAL_GUARD_NOT_SUPPORTED"
POSITION_NOT_SUPPORTED = "LANDING_WINDOW_POSITION_CAUSAL_GUARD_NOT_SUPPORTED"
SPLIT_NOT_SUPPORTED = "LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD_NOT_SUPPORTED"


@dataclass(frozen=True)
class TimedPosition:
    time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class GuardSample:
    row_index: int
    time_s: float
    original_reject_mask: int
    baseline_error_m: float
    baseline_speed_mps: float
    velocity_candidate_valid: bool
    velocity_candidate_speed_mps: float
    position_candidate_valid: bool
    position_candidate_error_m: float
    marker_age_s: float | None
    truth_error_m: float
    truth_speed_mps: float


@dataclass(frozen=True)
class WindowReplay:
    open_transition_times_s: tuple[float, ...]
    longest_satisfied_dwell_s: float


def fraction(numerator: int, denominator: int) -> float | None:
    return numerator / denominator if denominator else None


def latest_before(samples: Sequence[TimedPosition], time_s: float) -> TimedPosition | None:
    """Return latest causal sample at or before query time; never pair future data."""
    if not samples:
        return None
    times = [sample.time_s for sample in samples]
    index = bisect.bisect_right(times, time_s + TIME_TOLERANCE_S) - 1
    return samples[index] if index >= 0 else None


def load_marker_and_local_positions(bag: Path) -> tuple[list[TimedPosition], list[TimedPosition]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {MARKER_TOPIC, LOCAL_POSITION_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}
    marker: list[TimedPosition] = []
    local: list[TimedPosition] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, message_types[topic])
        if topic == MARKER_TOPIC:
            values = (float(message.pose.position.x), float(message.pose.position.y))
            if all(math.isfinite(value) for value in values):
                marker.append(TimedPosition(time_s, *values))
        else:
            values = (float(message.x), float(message.y))
            if bool(message.xy_valid) and all(math.isfinite(value) for value in values):
                local.append(TimedPosition(time_s, *values))
    marker.sort(key=lambda sample: sample.time_s)
    local.sort(key=lambda sample: sample.time_s)
    if not marker or not local:
        raise RuntimeError(f"{bag}: missing usable marker/local position samples")
    return marker, local


def build_guard_samples(bag: Path) -> list[GuardSample]:
    context = load_episode_context(bag, event_time_source="receipt")
    marker, local = load_marker_and_local_positions(bag)
    fit = frozen_fit()
    output: list[GuardSample] = []
    for sample in context["samples"]:
        assert isinstance(sample, SampleInput)
        velocity_candidate = reconstruction_candidate(
            sample, context["features"][sample.row_index], fit
        )
        velocity_speed = math.hypot(
            velocity_candidate.relative_velocity_x,
            velocity_candidate.relative_velocity_y,
        )
        baseline_error = math.hypot(sample.estimated_ex, sample.estimated_ey)
        baseline_speed = math.hypot(sample.estimated_rvx, sample.estimated_rvy)
        truth_error = math.hypot(sample.truth_ex, sample.truth_ey)
        truth_speed = math.hypot(sample.truth_rvx, sample.truth_rvy)

        marker_sample = latest_before(marker, sample.time_s)
        local_sample = latest_before(local, sample.time_s)
        marker_age: float | None = None
        position_valid = False
        raw_error = 0.0
        if marker_sample is not None and local_sample is not None:
            marker_age = sample.time_s - marker_sample.time_s
            if (
                math.isfinite(marker_age)
                and -TIME_TOLERANCE_S <= marker_age <= RAW_MARKER_MAX_AGE_S + TIME_TOLERANCE_S
            ):
                raw_error = math.hypot(
                    marker_sample.x - local_sample.x,
                    marker_sample.y - local_sample.y,
                )
                position_valid = math.isfinite(raw_error)

        values = (
            sample.time_s,
            baseline_error,
            baseline_speed,
            velocity_speed,
            truth_error,
            truth_speed,
            raw_error,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"{bag}: nonfinite split-channel sample")
        output.append(
            GuardSample(
                row_index=sample.row_index,
                time_s=sample.time_s,
                original_reject_mask=sample.reject_mask,
                baseline_error_m=baseline_error,
                baseline_speed_mps=baseline_speed,
                velocity_candidate_valid=velocity_candidate.valid,
                velocity_candidate_speed_mps=velocity_speed,
                position_candidate_valid=position_valid,
                position_candidate_error_m=raw_error,
                marker_age_s=marker_age,
                truth_error_m=truth_error,
                truth_speed_mps=truth_speed,
            )
        )
    if not output:
        raise RuntimeError(f"{bag}: no split-channel samples")
    return output


def velocity_evidence(sample: GuardSample) -> bool:
    return bool(
        sample.velocity_candidate_valid
        and sample.baseline_speed_mps <= ENTER_RELATIVE_SPEED_MPS
        and sample.velocity_candidate_speed_mps > ENTER_RELATIVE_SPEED_MPS
    )


def position_evidence(sample: GuardSample) -> bool:
    return bool(
        sample.position_candidate_valid
        and sample.baseline_error_m <= ENTER_HORIZONTAL_ERROR_M
        and sample.position_candidate_error_m > ENTER_HORIZONTAL_ERROR_M
    )


def persistent_flags(
    samples: Sequence[GuardSample],
    evidence: Callable[[GuardSample], bool],
    dwell_s: float,
) -> list[bool]:
    """Return veto flags after causal evidence persists for the frozen dwell."""
    if not math.isfinite(dwell_s) or dwell_s < 0.0:
        raise ValueError("dwell_s must be finite and nonnegative")
    flags: list[bool] = []
    start_s: float | None = None
    previous_s: float | None = None
    for sample in samples:
        if previous_s is not None:
            if sample.time_s < previous_s - TIME_TOLERANCE_S:
                raise ValueError("samples must be monotonic")
            if sample.time_s - previous_s > PERSISTENCE_GAP_RESET_S + TIME_TOLERANCE_S:
                start_s = None
        active = evidence(sample)
        if not active:
            start_s = None
            flags.append(False)
        else:
            if start_s is None:
                start_s = sample.time_s
            flags.append(sample.time_s - start_s + TIME_TOLERANCE_S >= dwell_s)
        previous_s = sample.time_s
    return flags


def replay_window(
    samples: Sequence[GuardSample],
    velocity_flags: Sequence[bool] | None = None,
    position_flags: Sequence[bool] | None = None,
) -> WindowReplay:
    """Replay target thresholds plus recorded non-target rejects and optional veto flags."""
    if velocity_flags is None:
        velocity_flags = [False] * len(samples)
    if position_flags is None:
        position_flags = [False] * len(samples)
    if len(velocity_flags) != len(samples) or len(position_flags) != len(samples):
        raise ValueError("flag lengths must match samples")

    window_open = False
    satisfied_since_s: float | None = None
    previous_s: float | None = None
    longest = 0.0
    transitions: list[float] = []
    for sample, velocity_veto, position_veto in zip(samples, velocity_flags, position_flags):
        if previous_s is not None and sample.time_s < previous_s - TIME_TOLERANCE_S:
            raise ValueError("samples must be monotonic")
        if previous_s is not None and sample.time_s - previous_s > PERSISTENCE_GAP_RESET_S + TIME_TOLERANCE_S:
            window_open = False
            satisfied_since_s = None
        previous_s = sample.time_s

        position_limit = EXIT_HORIZONTAL_ERROR_M if window_open else ENTER_HORIZONTAL_ERROR_M
        speed_limit = EXIT_RELATIVE_SPEED_MPS if window_open else ENTER_RELATIVE_SPEED_MPS
        non_target_reject = bool(sample.original_reject_mask & ~TARGET_BITS)
        rejected = bool(
            non_target_reject
            or sample.baseline_error_m > position_limit
            or sample.baseline_speed_mps > speed_limit
            or velocity_veto
            or position_veto
        )
        if rejected:
            window_open = False
            satisfied_since_s = None
            continue
        if satisfied_since_s is None:
            satisfied_since_s = sample.time_s
        dwell = max(0.0, sample.time_s - satisfied_since_s)
        longest = max(longest, dwell)
        if not window_open and dwell + TIME_TOLERANCE_S >= REQUIRED_DWELL_S:
            window_open = True
            transitions.append(sample.time_s)
    return WindowReplay(tuple(transitions), longest)


def transition_match(recorded: Sequence[float], replayed: Sequence[float]) -> bool:
    if len(recorded) != len(replayed):
        return False
    return all(
        abs(float(a) - float(b)) <= TRANSITION_MATCH_TOLERANCE_S
        for a, b in zip(recorded, replayed)
    )


def baseline_replay_contract(bag: Path, samples: Sequence[GuardSample]) -> dict[str, Any]:
    recorded = evaluate_original_truth_gate(bag)
    recorded_times = [float(item["open_time_s"]) for item in recorded["transitions"]]
    replayed = replay_window(samples)
    return {
        "recorded_open_transition_times_s": recorded_times,
        "replayed_open_transition_times_s": list(replayed.open_transition_times_s),
        "exact_count": len(recorded_times) == len(replayed.open_transition_times_s),
        "time_match_within_s": TRANSITION_MATCH_TOLERANCE_S,
        "pass": transition_match(recorded_times, replayed.open_transition_times_s),
    }


def true_safe_mask(sample: GuardSample) -> bool:
    return bool(
        sample.original_reject_mask == 0
        and sample.truth_error_m <= ENTER_HORIZONTAL_ERROR_M
        and sample.truth_speed_mps <= ENTER_RELATIVE_SPEED_MPS
    )


def score_flags(
    samples: Sequence[GuardSample],
    flags: Sequence[bool],
    availability: Callable[[GuardSample], bool],
) -> dict[str, Any]:
    if len(flags) != len(samples):
        raise ValueError("flags must match samples")
    available = sum(int(availability(sample)) for sample in samples)
    safe_indices = [index for index, sample in enumerate(samples) if true_safe_mask(sample)]
    false_veto = sum(int(flags[index]) for index in safe_indices)
    return {
        "sample_count": len(samples),
        "candidate_available_count": available,
        "candidate_availability_fraction": fraction(available, len(samples)),
        "true_safe_evaluable_count": len(safe_indices),
        "true_safe_false_veto_count": false_veto,
        "true_safe_false_veto_fraction": fraction(false_veto, len(safe_indices)),
    }


def guard_hits_window(
    samples: Sequence[GuardSample], flags: Sequence[bool], open_time_s: float
) -> bool:
    return any(
        flag
        and open_time_s - REQUIRED_DWELL_S - TIME_TOLERANCE_S
        <= sample.time_s
        <= open_time_s + TIME_TOLERANCE_S
        for sample, flag in zip(samples, flags)
    )


def evaluate_replay(
    bag: Path,
    samples: Sequence[GuardSample],
    velocity_flags: Sequence[bool] | None,
    position_flags: Sequence[bool] | None,
) -> dict[str, Any]:
    replay = replay_window(samples, velocity_flags, position_flags)
    true_count, false_count, details = score_transition_truth(
        bag, replay.open_transition_times_s
    )
    original = evaluate_original_truth_gate(bag)
    original_open = int(original["online_open_transition_count"])
    original_false = int(original["false_open_transition_count"])
    original_true = original_open - original_false
    retained = None
    if original_true > 0:
        retained = min(true_count, original_true) / original_true
    return {
        "original_open_transition_count": original_open,
        "original_false_open_transition_count": original_false,
        "original_true_open_transition_count": original_true,
        "augmented_open_transition_count": len(replay.open_transition_times_s),
        "augmented_false_open_transition_count": false_count,
        "augmented_true_open_transition_count": true_count,
        "true_open_transition_retention_fraction": retained,
        "longest_augmented_satisfied_dwell_s": replay.longest_satisfied_dwell_s,
        "augmented_transitions": details,
    }


def selection_candidate(
    label: str,
    dwell_s: float,
    per_bag: Sequence[dict[str, Any]],
    mandatory_hit: bool,
) -> dict[str, Any]:
    false_veto_count = sum(int(item["score"]["true_safe_false_veto_count"]) for item in per_bag)
    evaluable_count = sum(int(item["score"]["true_safe_evaluable_count"]) for item in per_bag)
    aggregate = fraction(false_veto_count, evaluable_count)
    availability_pass = all(
        item["score"]["candidate_availability_fraction"] is not None
        and float(item["score"]["candidate_availability_fraction"]) >= MIN_AVAILABILITY
        for item in per_bag
    )
    episode_pass = all(
        item["score"]["true_safe_false_veto_fraction"] is None
        or float(item["score"]["true_safe_false_veto_fraction"])
        <= MAX_CHANNEL_EPISODE_FALSE_VETO
        for item in per_bag
    )
    aggregate_pass = bool(
        aggregate is not None and aggregate <= MAX_CHANNEL_AGG_FALSE_VETO
    )
    passed = bool(mandatory_hit and availability_pass and episode_pass and aggregate_pass)
    return {
        "channel": label,
        "dwell_s": dwell_s,
        "mandatory_false_open_dwell_hit": mandatory_hit,
        "candidate_availability_gate_pass": availability_pass,
        "true_safe_false_veto_count": false_veto_count,
        "true_safe_evaluable_count": evaluable_count,
        "true_safe_false_veto_fraction": aggregate,
        "aggregate_false_veto_gate_pass": aggregate_pass,
        "per_episode_false_veto_gate_pass": episode_pass,
        "pass": passed,
        "episodes": list(per_bag),
    }


def select_largest_passing(candidates: Sequence[dict[str, Any]]) -> float | None:
    passing = [float(item["dwell_s"]) for item in candidates if bool(item["pass"])]
    return max(passing) if passing else None


def evaluate_design_selection(
    primary_bag: Path,
    design_bags: Sequence[Path],
) -> dict[str, Any]:
    primary_samples = build_guard_samples(primary_bag)
    original = evaluate_original_truth_gate(primary_bag)
    if not original["transitions"]:
        raise RuntimeError("primary bag has no recorded open transition")
    velocity_open_time = float(original["transitions"][0]["open_time_s"])
    direct_speed_veto = evaluate_direct_speed_veto_bag(primary_bag)
    position_false = [
        item for item in direct_speed_veto["augmented_transitions"]
        if not bool(item["truth_dwell_passed"])
        and item.get("failure") == "gt_horizontal_error_exceeded"
    ]
    if not position_false:
        raise RuntimeError("primary bag has no speed-veto augmented horizontal-error false-open")
    position_open_time = float(position_false[0]["open_time_s"])

    contexts: list[tuple[str, Path, list[GuardSample]]] = [
        ("primary_new_rigid", primary_bag, primary_samples)
    ]
    for index, bag in enumerate(design_bags):
        contexts.append((f"historical_design_{index + 1}", bag, build_guard_samples(bag)))

    velocity_candidates: list[dict[str, Any]] = []
    position_candidates: list[dict[str, Any]] = []
    for dwell in DWELL_GRID_S:
        velocity_rows: list[dict[str, Any]] = []
        position_rows: list[dict[str, Any]] = []
        primary_velocity_flags: list[bool] | None = None
        primary_position_flags: list[bool] | None = None
        for label, _bag, samples in contexts:
            v_flags = persistent_flags(samples, velocity_evidence, dwell)
            p_flags = persistent_flags(samples, position_evidence, dwell)
            if label == "primary_new_rigid":
                primary_velocity_flags = v_flags
                primary_position_flags = p_flags
            velocity_rows.append(
                {
                    "label": label,
                    "score": score_flags(
                        samples, v_flags, lambda sample: sample.velocity_candidate_valid
                    ),
                }
            )
            position_rows.append(
                {
                    "label": label,
                    "score": score_flags(
                        samples, p_flags, lambda sample: sample.position_candidate_valid
                    ),
                }
            )
        assert primary_velocity_flags is not None and primary_position_flags is not None
        velocity_candidates.append(
            selection_candidate(
                "velocity",
                dwell,
                velocity_rows,
                guard_hits_window(primary_samples, primary_velocity_flags, velocity_open_time),
            )
        )
        position_candidates.append(
            selection_candidate(
                "position",
                dwell,
                position_rows,
                guard_hits_window(primary_samples, primary_position_flags, position_open_time),
            )
        )

    return {
        "design_selection_used_held_out": False,
        "velocity_mandatory_open_time_s": velocity_open_time,
        "position_mandatory_open_time_s": position_open_time,
        "velocity_candidates": velocity_candidates,
        "position_candidates": position_candidates,
        "selected_velocity_dwell_s": select_largest_passing(velocity_candidates),
        "selected_position_dwell_s": select_largest_passing(position_candidates),
    }


def held_out_episode(
    bag: Path,
    velocity_dwell_s: float | None,
    position_dwell_s: float | None,
) -> dict[str, Any]:
    samples = build_guard_samples(bag)
    contract = baseline_replay_contract(bag, samples)
    v_flags = (
        persistent_flags(samples, velocity_evidence, velocity_dwell_s)
        if velocity_dwell_s is not None else [False] * len(samples)
    )
    p_flags = (
        persistent_flags(samples, position_evidence, position_dwell_s)
        if position_dwell_s is not None else [False] * len(samples)
    )
    v_score = score_flags(
        samples, v_flags, lambda sample: sample.velocity_candidate_valid
    )
    p_score = score_flags(
        samples, p_flags, lambda sample: sample.position_candidate_valid
    )
    combined_flags = [v or p for v, p in zip(v_flags, p_flags)]
    combined_score = score_flags(samples, combined_flags, lambda _sample: True)
    return {
        "bag": str(bag),
        "baseline_replay_contract": contract,
        "velocity": {
            **v_score,
            "replay": evaluate_replay(bag, samples, v_flags, None),
        },
        "position": {
            **p_score,
            "replay": evaluate_replay(bag, samples, None, p_flags),
        },
        "combined": {
            **combined_score,
            "replay": evaluate_replay(bag, samples, v_flags, p_flags),
        },
    }


def channel_promotion(
    held: Sequence[dict[str, Any]], channel: str, selected_dwell: float | None
) -> dict[str, Any]:
    if selected_dwell is None:
        return {
            "selected_dwell_s": None,
            "supported": False,
            "failure": "no_design_dwell_passed",
        }
    rows = [item[channel] for item in held]
    availability_pass = all(
        row["candidate_availability_fraction"] is not None
        and float(row["candidate_availability_fraction"]) >= MIN_AVAILABILITY
        for row in rows
    )
    false_veto_count = sum(int(row["true_safe_false_veto_count"]) for row in rows)
    evaluable_count = sum(int(row["true_safe_evaluable_count"]) for row in rows)
    aggregate = fraction(false_veto_count, evaluable_count)
    aggregate_pass = bool(
        aggregate is not None and aggregate <= MAX_CHANNEL_AGG_FALSE_VETO
    )
    episode_pass = all(
        row["true_safe_false_veto_fraction"] is None
        or float(row["true_safe_false_veto_fraction"]) <= MAX_CHANNEL_EPISODE_FALSE_VETO
        for row in rows
    )
    false_open_pass = all(
        int(row["replay"]["augmented_false_open_transition_count"]) == 0
        for row in rows
    )
    contract_pass = all(bool(item["baseline_replay_contract"]["pass"]) for item in held)
    supported = bool(
        availability_pass and aggregate_pass and episode_pass and false_open_pass and contract_pass
    )
    return {
        "selected_dwell_s": selected_dwell,
        "candidate_availability_gate_pass": availability_pass,
        "true_safe_false_veto_count": false_veto_count,
        "true_safe_evaluable_count": evaluable_count,
        "true_safe_false_veto_fraction": aggregate,
        "aggregate_false_veto_gate_pass": aggregate_pass,
        "per_episode_false_veto_gate_pass": episode_pass,
        "held_out_false_open_gate_pass": false_open_pass,
        "baseline_replay_contract_gate_pass": contract_pass,
        "supported": supported,
    }


def combined_promotion(
    primary_bag: Path,
    held: Sequence[dict[str, Any]],
    velocity_dwell_s: float | None,
    position_dwell_s: float | None,
    velocity_supported: bool,
    position_supported: bool,
) -> dict[str, Any]:
    if velocity_dwell_s is None or position_dwell_s is None:
        return {"supported": False, "failure": "missing_selected_channel_dwell"}
    primary_samples = build_guard_samples(primary_bag)
    primary_v = persistent_flags(primary_samples, velocity_evidence, velocity_dwell_s)
    primary_p = persistent_flags(primary_samples, position_evidence, position_dwell_s)
    primary_replay = evaluate_replay(primary_bag, primary_samples, primary_v, primary_p)

    rows = [item["combined"] for item in held]
    false_veto_count = sum(int(row["true_safe_false_veto_count"]) for row in rows)
    evaluable_count = sum(int(row["true_safe_evaluable_count"]) for row in rows)
    aggregate = fraction(false_veto_count, evaluable_count)
    aggregate_pass = bool(
        aggregate is not None and aggregate <= MAX_COMBINED_AGG_FALSE_VETO
    )
    episode_pass = all(
        row["true_safe_false_veto_fraction"] is None
        or float(row["true_safe_false_veto_fraction"]) <= MAX_COMBINED_EPISODE_FALSE_VETO
        for row in rows
    )
    held_false_open_pass = all(
        int(row["replay"]["augmented_false_open_transition_count"]) == 0
        for row in rows
    )
    retention_pass = all(
        row["replay"]["true_open_transition_retention_fraction"] is None
        or float(row["replay"]["true_open_transition_retention_fraction"]) >= 1.0
        for row in rows
    )
    primary_false_open_pass = int(primary_replay["augmented_false_open_transition_count"]) == 0
    supported = bool(
        velocity_supported
        and position_supported
        and primary_false_open_pass
        and held_false_open_pass
        and retention_pass
        and aggregate_pass
        and episode_pass
    )
    return {
        "primary_new_rigid": primary_replay,
        "primary_new_rigid_false_open_gate_pass": primary_false_open_pass,
        "held_out_false_open_gate_pass": held_false_open_pass,
        "GT_valid_open_retention_gate_pass": retention_pass,
        "true_safe_false_veto_count": false_veto_count,
        "true_safe_evaluable_count": evaluable_count,
        "true_safe_false_veto_fraction": aggregate,
        "aggregate_false_veto_gate_pass": aggregate_pass,
        "per_episode_false_veto_gate_pass": episode_pass,
        "supported": supported,
    }


def validate_inputs(design: Sequence[Path], held: Sequence[Path]) -> None:
    if len(design) != 2:
        raise ValueError("exactly two historical --design-bag values are required")
    if len(held) != 6:
        raise ValueError("exactly six --held-out-bag values are required")
    all_paths = [str(path.resolve()) for path in design] + [str(path.resolve()) for path in held]
    if len(all_paths) != len(set(all_paths)):
        raise ValueError("design and held-out bags must be unique")


def conclusion(
    velocity: dict[str, Any], position: dict[str, Any], combined: dict[str, Any]
) -> str:
    if bool(combined.get("supported")):
        return SUPPORTED
    if not bool(velocity.get("supported")):
        return VELOCITY_NOT_SUPPORTED
    if not bool(position.get("supported")):
        return POSITION_NOT_SUPPORTED
    return SPLIT_NOT_SUPPORTED


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--primary-new-rigid", type=Path, required=True)
    parser.add_argument("--design-bag", type=Path, action="append", default=[])
    parser.add_argument("--held-out-bag", type=Path, action="append", default=[])
    args = parser.parse_args()
    validate_inputs(args.design_bag, args.held_out_bag)

    design = evaluate_design_selection(args.primary_new_rigid, args.design_bag)
    selected_velocity = design["selected_velocity_dwell_s"]
    selected_position = design["selected_position_dwell_s"]
    held = [
        held_out_episode(path, selected_velocity, selected_position)
        for path in args.held_out_bag
    ]
    velocity = channel_promotion(held, "velocity", selected_velocity)
    position = channel_promotion(held, "position", selected_position)
    combined = combined_promotion(
        args.primary_new_rigid,
        held,
        selected_velocity,
        selected_position,
        bool(velocity.get("supported")),
        bool(position.get("supported")),
    )
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "candidate_runtime_inputs": {
            "velocity": "accepted TargetStateEstimator innovation history + production relative velocity",
            "position": "latest accepted marker_pose_ned + causal PX4 local position",
            "future_horizontal_twist_usage": "none",
            "scenario_phase_usage": "none",
        },
        "frozen": {
            "enter_horizontal_error_m": ENTER_HORIZONTAL_ERROR_M,
            "exit_horizontal_error_m": EXIT_HORIZONTAL_ERROR_M,
            "enter_relative_speed_mps": ENTER_RELATIVE_SPEED_MPS,
            "exit_relative_speed_mps": EXIT_RELATIVE_SPEED_MPS,
            "reactive_window_dwell_s": REQUIRED_DWELL_S,
            "raw_marker_max_age_s": RAW_MARKER_MAX_AGE_S,
            "persistence_dwell_grid_s": list(DWELL_GRID_S),
        },
        "design": design,
        "held_out": held,
        "velocity_promotion": velocity,
        "position_promotion": position,
        "combined_promotion": combined,
    }
    result["conclusion"] = conclusion(velocity, position, combined)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["conclusion"] == SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
