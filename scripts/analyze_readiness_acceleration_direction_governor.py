#!/usr/bin/env python3
"""Frozen-bag command-space counterfactual for a readiness acceleration governor.

The candidate is deliberately minimal and uses only signals already available to the
controller/PX4 at the current control cycle.  It reconstructs PX4's effective horizontal
velocity target

    v_eff = 0.95 * (p_sp - p_uav) + v_ff
    d_v   = v_eff - v_uav

and, only while the recorded Reactive Landing Window reject mask is zero, removes the
component of the recorded Relative-MPC acceleration feedforward that opposes ``d_v``.
Outside an online zero-reject readiness streak the candidate is exactly the recorded
baseline command.

This script is command-space evidence only.  It does not use Ground Truth and does not
claim a closed-loop readiness improvement.  Promotion requires every frozen episode to
remain finite, preserve the recorded acceleration/increment hard limits, leave commands
outside readiness unchanged, and never increase the conflicting component while active.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence, TypeVar

from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state
from evaluate_deck_motion_shadow import LANDING_STATE_TOPIC, LOCAL_POSITION_TOPIC, load_ros_modules

REJECT_TOPIC = "/landing/window_reject_reasons"
MPC_CONTROL_TOPIC = "/landing/relative_mpc/first_control"
TRAJECTORY_SETPOINT_TOPIC = "/fmu/in/trajectory_setpoint"

RELATIVE_SPEED_BIT = 1 << 5
PX4_XY_POSITION_P = 0.95
MAX_ACCELERATION_MPS2 = 1.5
MAX_INCREMENT_MPS2 = 0.25
PAIR_TOLERANCE_S = 0.035
MAX_CONTROL_GAP_S = 0.10
LONG_STREAK_S = 0.20
NUMERIC_TOLERANCE = 1.0e-9
LIMIT_TOLERANCE = 1.0e-6


@dataclass(frozen=True)
class TimedReject:
    time_s: float
    mask: int


@dataclass(frozen=True)
class TimedControl:
    time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class TimedSetpoint:
    time_s: float
    px: float
    py: float
    vx: float
    vy: float


@dataclass(frozen=True)
class TimedLocalState:
    time_s: float
    x: float
    y: float
    vx: float
    vy: float


@dataclass(frozen=True)
class ControlRow:
    time_s: float
    reject_mask: int
    baseline_x: float
    baseline_y: float
    direction_x: float
    direction_y: float


T = TypeVar("T")


def percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = probability * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return float(ordered[lower])
    weight = position - lower
    return float(ordered[lower] * (1.0 - weight) + ordered[upper] * weight)


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    if not clean:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(clean),
        "mean": sum(clean) / len(clean),
        "p50": percentile(clean, 0.50),
        "p95": percentile(clean, 0.95),
        "max": max(clean),
    }


def nearest(samples: Sequence[T], times: Sequence[float], time_s: float) -> T | None:
    if not samples:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    if not candidates:
        return None
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    return samples[best] if abs(times[best] - time_s) <= PAIR_TOLERANCE_S else None


def dot(ax: float, ay: float, bx: float, by: float) -> float:
    return ax * bx + ay * by


def govern_acceleration(
    baseline_x: float,
    baseline_y: float,
    direction_x: float,
    direction_y: float,
    active: bool,
) -> tuple[float, float, float]:
    """Remove only the baseline component opposing the effective velocity correction.

    Returns ``(candidate_x, candidate_y, removed_norm)``.  No rate limiting is added:
    respecting the already-frozen MPC increment limit is a promotion gate for this exact
    memoryless candidate rather than something tuned after seeing the frozen bags.
    """
    values = (baseline_x, baseline_y, direction_x, direction_y)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("governor inputs must be finite")
    if not active:
        return baseline_x, baseline_y, 0.0
    norm_squared = direction_x * direction_x + direction_y * direction_y
    if norm_squared <= NUMERIC_TOLERANCE:
        return baseline_x, baseline_y, 0.0
    conflict = dot(baseline_x, baseline_y, direction_x, direction_y)
    if conflict >= 0.0:
        return baseline_x, baseline_y, 0.0
    scale = conflict / norm_squared
    candidate_x = baseline_x - scale * direction_x
    candidate_y = baseline_y - scale * direction_y
    return (
        candidate_x,
        candidate_y,
        math.hypot(candidate_x - baseline_x, candidate_y - baseline_y),
    )


def scenario_name(bag: Path) -> str:
    text = str(bag)
    return "combined" if "combined" in text else "rigid" if "rigid" in text else "other"


def episode_name(bag: Path) -> str:
    return bag.parent.name if bag.name == "bag" else bag.name


def load_rows(bag: Path) -> list[ControlRow]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {
        LANDING_STATE_TOPIC,
        REJECT_TOPIC,
        MPC_CONTROL_TOPIC,
        TRAJECTORY_SETPOINT_TOPIC,
        LOCAL_POSITION_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    states: list[tuple[float, str]] = []
    rejects: list[TimedReject] = []
    controls: list[TimedControl] = []
    setpoints: list[TimedSetpoint] = []
    local_states: list[TimedLocalState] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        message = deserialize_message(serialized, message_types[topic])
        if topic == LANDING_STATE_TOPIC:
            states.append((time_s, str(message.data)))
        elif topic == REJECT_TOPIC:
            rejects.append(TimedReject(time_s, int(message.data)))
        elif topic == MPC_CONTROL_TOPIC:
            values = (float(message.vector.x), float(message.vector.y))
            if all(math.isfinite(value) for value in values):
                controls.append(TimedControl(time_s, *values))
        elif topic == TRAJECTORY_SETPOINT_TOPIC:
            if len(message.position) < 2 or len(message.velocity) < 2:
                continue
            values = (
                float(message.position[0]),
                float(message.position[1]),
                float(message.velocity[0]),
                float(message.velocity[1]),
            )
            if all(math.isfinite(value) for value in values):
                setpoints.append(TimedSetpoint(time_s, *values))
        else:
            values = (
                float(message.x), float(message.y), float(message.vx), float(message.vy)
            )
            if bool(message.xy_valid) and bool(message.v_xy_valid) and all(
                math.isfinite(value) for value in values
            ):
                local_states.append(TimedLocalState(time_s, *values))

    states.sort()
    rejects.sort(key=lambda item: item.time_s)
    controls.sort(key=lambda item: item.time_s)
    setpoints.sort(key=lambda item: item.time_s)
    local_states.sort(key=lambda item: item.time_s)
    reject_times = [item.time_s for item in rejects]
    setpoint_times = [item.time_s for item in setpoints]
    local_times = [item.time_s for item in local_states]

    rows: list[ControlRow] = []
    for control in controls:
        if latest_state(states, control.time_s) != WAIT_STATE:
            continue
        reject = nearest(rejects, reject_times, control.time_s)
        setpoint = nearest(setpoints, setpoint_times, control.time_s)
        local = nearest(local_states, local_times, control.time_s)
        if reject is None or setpoint is None or local is None:
            continue
        effective_vx = PX4_XY_POSITION_P * (setpoint.px - local.x) + setpoint.vx
        effective_vy = PX4_XY_POSITION_P * (setpoint.py - local.y) + setpoint.vy
        rows.append(ControlRow(
            time_s=control.time_s,
            reject_mask=reject.mask,
            baseline_x=control.x,
            baseline_y=control.y,
            direction_x=effective_vx - local.vx,
            direction_y=effective_vy - local.vy,
        ))
    if len(rows) < 2:
        raise RuntimeError(f"{bag}: insufficient paired WAIT_LANDING_WINDOW command rows")
    return rows


def long_speed_break_end_times(rows: Sequence[ControlRow]) -> list[float]:
    """Return the last zero-mask control time for >=0.20 s streaks broken by speed."""
    endpoints: list[float] = []
    start_time: float | None = None
    previous_time: float | None = None
    for row in rows:
        if row.reject_mask == 0:
            if (
                start_time is None
                or previous_time is None
                or row.time_s - previous_time > MAX_CONTROL_GAP_S + PAIR_TOLERANCE_S
            ):
                start_time = row.time_s
            previous_time = row.time_s
            continue
        if start_time is not None and previous_time is not None:
            duration = previous_time - start_time
            if duration >= LONG_STREAK_S and bool(row.reject_mask & RELATIVE_SPEED_BIT):
                endpoints.append(previous_time)
        start_time = None
        previous_time = None
    return endpoints


def evaluate_rows(rows: Sequence[ControlRow]) -> dict[str, Any]:
    candidate_rows: list[tuple[ControlRow, float, float, float]] = []
    active_count = 0
    changed_count = 0
    outside_difference_count = 0
    conflict_after_count = 0
    nonfinite_count = 0
    absolute_limit_violation_count = 0
    removed_norms: list[float] = []
    candidate_norms: list[float] = []
    baseline_norms: list[float] = []

    for row in rows:
        active = row.reject_mask == 0
        if active:
            active_count += 1
        try:
            cx, cy, removed = govern_acceleration(
                row.baseline_x,
                row.baseline_y,
                row.direction_x,
                row.direction_y,
                active,
            )
        except ValueError:
            cx = cy = float("nan")
            removed = float("nan")
        candidate_rows.append((row, cx, cy, removed))
        if not (math.isfinite(cx) and math.isfinite(cy)):
            nonfinite_count += 1
            continue
        baseline_norms.append(math.hypot(row.baseline_x, row.baseline_y))
        candidate_norms.append(math.hypot(cx, cy))
        if abs(cx) > MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE or abs(cy) > MAX_ACCELERATION_MPS2 + LIMIT_TOLERANCE:
            absolute_limit_violation_count += 1
        changed = abs(cx - row.baseline_x) > NUMERIC_TOLERANCE or abs(cy - row.baseline_y) > NUMERIC_TOLERANCE
        if changed:
            changed_count += 1
            removed_norms.append(removed)
        if not active and changed:
            outside_difference_count += 1
        if active and dot(cx, cy, row.direction_x, row.direction_y) < -NUMERIC_TOLERANCE:
            conflict_after_count += 1

    increments: list[float] = []
    baseline_increments: list[float] = []
    increment_violation_count = 0
    for index in range(1, len(candidate_rows)):
        previous = candidate_rows[index - 1]
        current = candidate_rows[index]
        dt = current[0].time_s - previous[0].time_s
        if dt <= 0.0 or dt > MAX_CONTROL_GAP_S:
            continue
        if not all(math.isfinite(value) for value in (previous[1], previous[2], current[1], current[2])):
            continue
        increment = max(abs(current[1] - previous[1]), abs(current[2] - previous[2]))
        baseline_increment = max(
            abs(current[0].baseline_x - previous[0].baseline_x),
            abs(current[0].baseline_y - previous[0].baseline_y),
        )
        increments.append(increment)
        baseline_increments.append(baseline_increment)
        if increment > MAX_INCREMENT_MPS2 + LIMIT_TOLERANCE:
            increment_violation_count += 1

    endpoints = long_speed_break_end_times(rows)
    changed_times = [
        row.time_s for row, cx, cy, _ in candidate_rows
        if math.isfinite(cx) and math.isfinite(cy) and (
            abs(cx - row.baseline_x) > NUMERIC_TOLERANCE
            or abs(cy - row.baseline_y) > NUMERIC_TOLERANCE
        )
    ]
    endpoint_changed = sum(
        any(abs(time_s - endpoint) <= PAIR_TOLERANCE_S for time_s in changed_times)
        for endpoint in endpoints
    )

    gates = {
        "finite": nonfinite_count == 0,
        "absolute_acceleration_limit_respected": absolute_limit_violation_count == 0,
        "increment_limit_respected": increment_violation_count == 0,
        "outside_readiness_unchanged": outside_difference_count == 0,
        "active_conflicting_component_never_increased": conflict_after_count == 0,
    }
    return {
        "sample_count": len(rows),
        "active_readiness_sample_count": active_count,
        "governor_changed_sample_count": changed_count,
        "governor_activation_fraction_of_readiness": changed_count / active_count if active_count else None,
        "removed_conflicting_acceleration_norm_mps2": summary(removed_norms),
        "baseline_acceleration_norm_mps2": summary(baseline_norms),
        "candidate_acceleration_norm_mps2": summary(candidate_norms),
        "baseline_increment_max_component_mps2": summary(baseline_increments),
        "candidate_increment_max_component_mps2": summary(increments),
        "long_speed_break_count_ge_0p20s": len(endpoints),
        "long_speed_break_endpoint_changed_count": endpoint_changed,
        "long_speed_break_endpoint_change_coverage": endpoint_changed / len(endpoints) if endpoints else None,
        "violations": {
            "nonfinite_count": nonfinite_count,
            "absolute_acceleration_limit_count": absolute_limit_violation_count,
            "increment_limit_count": increment_violation_count,
            "outside_readiness_difference_count": outside_difference_count,
            "active_conflict_after_governor_count": conflict_after_count,
        },
        "gates": gates,
        "supported": all(gates.values()),
    }


def evaluate_episode(bag: Path) -> dict[str, Any]:
    result = evaluate_rows(load_rows(bag))
    return {
        "bag": str(bag),
        "scenario": scenario_name(bag),
        "episode": episode_name(bag),
        **result,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    episodes = [evaluate_episode(bag) for bag in args.bags]
    matrix_supported = all(bool(item["supported"]) for item in episodes)
    result = {
        "schema_version": 1,
        "ground_truth_usage": "none",
        "candidate": (
            "memoryless readiness-only projection removing Relative-MPC acceleration "
            "feedforward components opposing PX4 effective velocity correction"
        ),
        "fixed_parameters": {
            "px4_xy_position_p": PX4_XY_POSITION_P,
            "maximum_acceleration_mps2_per_axis": MAX_ACCELERATION_MPS2,
            "maximum_acceleration_increment_mps2_per_cycle_per_axis": MAX_INCREMENT_MPS2,
            "activation": "recorded WAIT_LANDING_WINDOW reject_mask == 0 only",
            "tuned_parameters": 0,
        },
        "scope": "frozen command-space replay only; no closed-loop readiness claim",
        "episodes": episodes,
        "aggregate": {
            "episode_count": len(episodes),
            "supported_episode_count": sum(bool(item["supported"]) for item in episodes),
            "total_increment_limit_violations": sum(
                int(item["violations"]["increment_limit_count"]) for item in episodes
            ),
            "maximum_candidate_increment_mps2": max(
                float(item["candidate_increment_max_component_mps2"]["max"] or 0.0)
                for item in episodes
            ),
            "total_long_speed_breaks": sum(
                int(item["long_speed_break_count_ge_0p20s"]) for item in episodes
            ),
            "total_long_speed_break_endpoints_changed": sum(
                int(item["long_speed_break_endpoint_changed_count"]) for item in episodes
            ),
        },
        "supported": matrix_supported,
        "conclusion": (
            "READINESS_ACCELERATION_DIRECTION_GOVERNOR_COMMAND_GATE_SUPPORTED"
            if matrix_supported
            else "READINESS_ACCELERATION_DIRECTION_GOVERNOR_COMMAND_GATE_REJECTED"
        ),
    }
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
