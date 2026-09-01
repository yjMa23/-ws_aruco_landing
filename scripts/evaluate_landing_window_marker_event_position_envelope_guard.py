#!/usr/bin/env python3
"""Offline qualification of the accepted-marker causal position max-envelope guard.

The position guard is veto-only. Candidate construction uses only accepted marker_pose_ned,
causal PX4 local position and recorded production state. Ground Truth is offline scoring only.
The previously-qualified velocity guard stays frozen at T_v=0.20 s.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Sequence

from evaluate_dynamic_landing_window_truth_gate import (
    ENTER_HORIZONTAL_ERROR_M,
    evaluate_episode as evaluate_original_truth_gate,
)
from evaluate_fixed_lag_landing_window_relative_speed_veto import (
    evaluate_bag as evaluate_direct_speed_veto_bag,
)
from evaluate_landing_window_split_channel_causal_safety_guard import (
    DWELL_GRID_S,
    MIN_AVAILABILITY,
    RAW_MARKER_MAX_AGE_S,
    GuardSample,
    TimedPosition,
    baseline_replay_contract,
    build_guard_samples,
    channel_promotion,
    combined_promotion,
    evaluate_replay,
    fraction,
    guard_hits_window,
    latest_before,
    load_marker_and_local_positions,
    persistent_flags,
    replay_window,
    score_flags,
    selection_candidate,
    transition_match,
    true_safe_mask,
    velocity_evidence,
)

TIME_TOLERANCE_S = 1.0e-9
ENVELOPE_WINDOW_S = 0.10
FROZEN_VELOCITY_DWELL_S = 0.20
SUPPORTED = "LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_SUPPORTED_FOR_SHADOW_DESIGN"
NOT_SUPPORTED = "LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED"


@dataclass(frozen=True)
class EnvelopeEvent:
    time_s: float
    raw_error_m: float
    envelope_error_m: float


def raw_marker_events(
    marker: Sequence[TimedPosition], local: Sequence[TimedPosition]
) -> list[tuple[float, float]]:
    """Build raw relative-position errors with causal latest-before-event UAV pairing."""
    output: list[tuple[float, float]] = []
    for event in marker:
        uav = latest_before(local, event.time_s)
        if uav is None:
            continue
        error = math.hypot(event.x - uav.x, event.y - uav.y)
        if math.isfinite(error):
            output.append((event.time_s, error))
    return output


def causal_max_envelope(
    raw_events: Sequence[tuple[float, float]], window_s: float = ENVELOPE_WINDOW_S
) -> list[EnvelopeEvent]:
    if not math.isfinite(window_s) or window_s < 0.0:
        raise ValueError("window_s must be finite and nonnegative")
    output: list[EnvelopeEvent] = []
    times: list[float] = []
    errors: list[float] = []
    for time_s, error_m in raw_events:
        if not math.isfinite(time_s) or not math.isfinite(error_m):
            raise ValueError("raw marker events must be finite")
        if times and time_s < times[-1] - TIME_TOLERANCE_S:
            raise ValueError("raw marker events must be monotonic")
        times.append(float(time_s))
        errors.append(float(error_m))
        left = bisect.bisect_left(times, time_s - window_s - TIME_TOLERANCE_S)
        envelope = max(errors[left:])
        output.append(EnvelopeEvent(float(time_s), float(error_m), float(envelope)))
    return output


def latest_envelope_before(
    events: Sequence[EnvelopeEvent], query_time_s: float
) -> EnvelopeEvent | None:
    if not events:
        return None
    times = [event.time_s for event in events]
    index = bisect.bisect_right(times, query_time_s + TIME_TOLERANCE_S) - 1
    return events[index] if index >= 0 else None


def build_envelope_guard_samples(bag: Path) -> list[GuardSample]:
    """Reuse split-channel samples while replacing only the position candidate."""
    base = build_guard_samples(bag)
    marker, local = load_marker_and_local_positions(bag)
    envelope = causal_max_envelope(raw_marker_events(marker, local))
    output: list[GuardSample] = []
    for sample in base:
        event = latest_envelope_before(envelope, sample.time_s)
        age_s: float | None = None
        valid = False
        candidate = 0.0
        if event is not None:
            age_s = sample.time_s - event.time_s
            if (
                math.isfinite(age_s)
                and -TIME_TOLERANCE_S <= age_s <= RAW_MARKER_MAX_AGE_S + TIME_TOLERANCE_S
            ):
                candidate = event.envelope_error_m
                valid = math.isfinite(candidate)
        output.append(
            replace(
                sample,
                position_candidate_valid=valid,
                position_candidate_error_m=candidate,
                marker_age_s=age_s,
            )
        )
    return output


def position_envelope_evidence(sample: GuardSample) -> bool:
    return bool(
        sample.position_candidate_valid
        and sample.baseline_error_m <= ENTER_HORIZONTAL_ERROR_M
        and sample.position_candidate_error_m > ENTER_HORIZONTAL_ERROR_M
    )


def primary_position_false_open_time(primary_bag: Path) -> float:
    direct = evaluate_direct_speed_veto_bag(primary_bag)
    matches = [
        item for item in direct["augmented_transitions"]
        if not bool(item["truth_dwell_passed"])
        and item.get("failure") == "gt_horizontal_error_exceeded"
    ]
    if not matches:
        raise RuntimeError("primary bag has no frozen augmented horizontal-error false-open")
    return float(matches[0]["open_time_s"])


def design_selection(primary_bag: Path, historical_design: Sequence[Path]) -> dict[str, Any]:
    primary_samples = build_envelope_guard_samples(primary_bag)
    mandatory_time = primary_position_false_open_time(primary_bag)
    contexts: list[tuple[str, list[GuardSample]]] = [("primary_new_rigid", primary_samples)]
    for index, bag in enumerate(historical_design):
        contexts.append((f"historical_design_{index + 1}", build_envelope_guard_samples(bag)))

    candidates: list[dict[str, Any]] = []
    for dwell_s in DWELL_GRID_S:
        rows: list[dict[str, Any]] = []
        primary_flags: list[bool] | None = None
        for label, samples in contexts:
            flags = persistent_flags(samples, position_envelope_evidence, dwell_s)
            if label == "primary_new_rigid":
                primary_flags = flags
            rows.append({
                "label": label,
                "score": score_flags(
                    samples, flags, lambda sample: sample.position_candidate_valid
                ),
            })
        assert primary_flags is not None
        candidates.append(
            selection_candidate(
                "position_envelope",
                dwell_s,
                rows,
                guard_hits_window(primary_samples, primary_flags, mandatory_time),
            )
        )
    passing = [float(item["dwell_s"]) for item in candidates if bool(item["pass"])]
    selected = max(passing) if passing else None
    return {
        "design_selection_used_held_out": False,
        "position_mandatory_open_time_s": mandatory_time,
        "candidates": candidates,
        "selected_position_dwell_s": selected,
    }


def held_out_episode(bag: Path, position_dwell_s: float | None) -> dict[str, Any]:
    samples = build_envelope_guard_samples(bag)
    contract = baseline_replay_contract(bag, samples)
    position_flags = (
        persistent_flags(samples, position_envelope_evidence, position_dwell_s)
        if position_dwell_s is not None else [False] * len(samples)
    )
    velocity_flags = persistent_flags(samples, velocity_evidence, FROZEN_VELOCITY_DWELL_S)
    position_score = score_flags(
        samples, position_flags, lambda sample: sample.position_candidate_valid
    )
    combined_flags = [v or p for v, p in zip(velocity_flags, position_flags)]
    combined_score = score_flags(samples, combined_flags, lambda _sample: True)
    return {
        "bag": str(bag),
        "baseline_replay_contract": contract,
        "position": {
            **position_score,
            "replay": evaluate_replay(bag, samples, None, position_flags),
        },
        "combined": {
            **combined_score,
            "replay": evaluate_replay(bag, samples, velocity_flags, position_flags),
        },
    }


def position_promotion(held: Sequence[dict[str, Any]], selected_dwell_s: float | None) -> dict[str, Any]:
    if selected_dwell_s is None:
        return {"selected_dwell_s": None, "supported": False, "failure": "no_design_dwell_passed"}
    rows = [item["position"] for item in held]
    availability_pass = all(
        row["candidate_availability_fraction"] is not None
        and float(row["candidate_availability_fraction"]) >= MIN_AVAILABILITY
        for row in rows
    )
    false_veto_count = sum(int(row["true_safe_false_veto_count"]) for row in rows)
    evaluable_count = sum(int(row["true_safe_evaluable_count"]) for row in rows)
    aggregate = fraction(false_veto_count, evaluable_count)
    aggregate_pass = bool(aggregate is not None and aggregate <= 0.15)
    episode_pass = all(
        row["true_safe_false_veto_fraction"] is None
        or float(row["true_safe_false_veto_fraction"]) <= 0.25
        for row in rows
    )
    false_open_pass = all(
        int(row["replay"]["augmented_false_open_transition_count"]) == 0 for row in rows
    )
    contract_pass = all(bool(item["baseline_replay_contract"]["pass"]) for item in held)
    supported = bool(
        availability_pass and aggregate_pass and episode_pass and false_open_pass and contract_pass
    )
    return {
        "selected_dwell_s": selected_dwell_s,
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


def combined_promotion_fixed_velocity(
    primary_bag: Path,
    held: Sequence[dict[str, Any]],
    selected_position_dwell_s: float | None,
    position_supported: bool,
) -> dict[str, Any]:
    if selected_position_dwell_s is None:
        return {"supported": False, "failure": "missing_selected_position_dwell"}
    primary_samples = build_envelope_guard_samples(primary_bag)
    v_flags = persistent_flags(primary_samples, velocity_evidence, FROZEN_VELOCITY_DWELL_S)
    p_flags = persistent_flags(primary_samples, position_envelope_evidence, selected_position_dwell_s)
    primary_replay = evaluate_replay(primary_bag, primary_samples, v_flags, p_flags)

    rows = [item["combined"] for item in held]
    false_veto_count = sum(int(row["true_safe_false_veto_count"]) for row in rows)
    evaluable_count = sum(int(row["true_safe_evaluable_count"]) for row in rows)
    aggregate = fraction(false_veto_count, evaluable_count)
    aggregate_pass = bool(aggregate is not None and aggregate <= 0.20)
    episode_pass = all(
        row["true_safe_false_veto_fraction"] is None
        or float(row["true_safe_false_veto_fraction"]) <= 0.30
        for row in rows
    )
    held_false_open_pass = all(
        int(row["replay"]["augmented_false_open_transition_count"]) == 0 for row in rows
    )
    retention_pass = all(
        row["replay"]["true_open_transition_retention_fraction"] is None
        or float(row["replay"]["true_open_transition_retention_fraction"]) >= 1.0
        for row in rows
    )
    primary_pass = int(primary_replay["augmented_false_open_transition_count"]) == 0
    supported = bool(
        position_supported and primary_pass and held_false_open_pass
        and retention_pass and aggregate_pass and episode_pass
    )
    return {
        "frozen_velocity_dwell_s": FROZEN_VELOCITY_DWELL_S,
        "selected_position_dwell_s": selected_position_dwell_s,
        "primary_new_rigid": primary_replay,
        "primary_new_rigid_false_open_gate_pass": primary_pass,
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
    paths = [str(path.resolve()) for path in design] + [str(path.resolve()) for path in held]
    if len(paths) != len(set(paths)):
        raise ValueError("design and held-out bags must be unique")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--primary-new-rigid", type=Path, required=True)
    parser.add_argument("--design-bag", type=Path, action="append", default=[])
    parser.add_argument("--held-out-bag", type=Path, action="append", default=[])
    args = parser.parse_args()
    validate_inputs(args.design_bag, args.held_out_bag)

    design = design_selection(args.primary_new_rigid, args.design_bag)
    selected = design["selected_position_dwell_s"]
    held = [held_out_episode(path, selected) for path in args.held_out_bag]
    position = position_promotion(held, selected)
    combined = combined_promotion_fixed_velocity(
        args.primary_new_rigid, held, selected, bool(position.get("supported"))
    )
    supported = bool(position.get("supported")) and bool(combined.get("supported"))
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "future_horizontal_twist_usage": "none",
        "frozen": {
            "enter_horizontal_error_m": ENTER_HORIZONTAL_ERROR_M,
            "raw_marker_max_age_s": RAW_MARKER_MAX_AGE_S,
            "envelope_window_s": ENVELOPE_WINDOW_S,
            "position_persistence_dwell_grid_s": list(DWELL_GRID_S),
            "velocity_persistent_dwell_s": FROZEN_VELOCITY_DWELL_S,
        },
        "design": design,
        "held_out": held,
        "position_promotion": position,
        "combined_promotion": combined,
        "supported": supported,
        "conclusion": SUPPORTED if supported else NOT_SUPPORTED,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 2


if __name__ == "__main__":
    raise SystemExit(main())
