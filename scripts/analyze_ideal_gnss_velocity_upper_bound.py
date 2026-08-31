#!/usr/bin/env python3
"""Offline upper-bound for using deck GNSS velocity during precision tracking.

The frozen truth-gated Marine bags were recorded with the historical ideal GNSS profile.
This script does not change online control. It keeps the recorded B1 horizontal position
setpoint exactly unchanged and replays only the moving-target velocity feedforward as

    v_ff = 0.25 * v_deck_gnss

with the same 1.5 m/s norm limit and 1.0 m/s^2 slew limit used by the production tracking
controller.  It then reconstructs the PX4 horizontal effective velocity target

    v_eff = MPC_XY_P * (p_sp - p_uav) + v_ff

and compares recorded versus ideal-GNSS candidate targets against offline deck GT velocity.
Ground Truth is used for evaluation only.

This is intentionally only an architecture upper-bound. Passing it is necessary, not
sufficient, before any online precision-tracking GNSS-velocity wiring is considered.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    interpolate_deck,
    latest_state,
    load_episode,
    percentile,
)
from evaluate_deck_motion_shadow import load_ros_modules

GNSS_VELOCITY_TOPIC = "/deck/gps/velocity"
TRAJECTORY_SETPOINT_TOPIC = "/fmu/in/trajectory_setpoint"
LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"
LANDING_STATE_TOPIC = "/landing/state"

PX4_XY_POSITION_GAIN = 0.95
VELOCITY_FEEDFORWARD_GAIN = 0.25
MAXIMUM_FEEDFORWARD_MPS = 1.5
MAXIMUM_FEEDFORWARD_ACCELERATION_MPS2 = 1.0
PAIR_TOLERANCE_S = 0.035
GNSS_TIMEOUT_S = 1.0

# Pre-registered upper-bound gate.  This is intentionally much weaker than the eventual
# landing-window requirement; if ideal GNSS cannot clear it, noisy/real GNSS is not pursued.
MINIMUM_WORST_P95_IMPROVEMENT = 0.20
ALL_EPISODES_MUST_IMPROVE_P95 = True


@dataclass(frozen=True)
class TimedVector2:
    time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class TimedSetpoint:
    time_s: float
    px: float
    py: float
    vfx: float
    vfy: float


def clamp_norm(x: float, y: float, maximum: float) -> tuple[float, float]:
    norm = math.hypot(x, y)
    if norm <= maximum or norm <= 1.0e-12:
        return x, y
    scale = maximum / norm
    return x * scale, y * scale


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "rmse": None, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "rmse": math.sqrt(sum(value * value for value in values) / len(values)),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def nearest(samples: Sequence[TimedVector2], times: Sequence[float], time_s: float) -> TimedVector2 | None:
    if not samples:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    if abs(times[best] - time_s) > PAIR_TOLERANCE_S:
        return None
    return samples[best]


def latest_at_or_before(samples: Sequence[TimedVector2], times: Sequence[float], time_s: float) -> TimedVector2 | None:
    if not samples:
        return None
    index = bisect.bisect_right(times, time_s) - 1
    if index < 0:
        return None
    sample = samples[index]
    if time_s - sample.time_s > GNSS_TIMEOUT_S:
        return None
    return sample


def load_controller_streams(bag: Path) -> tuple[
    list[TimedSetpoint], list[TimedVector2], list[TimedVector2], list[tuple[float, str]]
]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {
        GNSS_VELOCITY_TOPIC,
        TRAJECTORY_SETPOINT_TOPIC,
        LOCAL_POSITION_TOPIC,
        LANDING_STATE_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    types = {topic: get_message(topic_types[topic]) for topic in required}

    setpoints: list[TimedSetpoint] = []
    local_positions: list[TimedVector2] = []
    gnss_velocities: list[TimedVector2] = []
    states: list[tuple[float, str]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in types:
            continue
        time_s = timestamp_ns * 1.0e-9
        msg = deserialize_message(serialized, types[topic])
        if topic == LANDING_STATE_TOPIC:
            states.append((time_s, str(msg.data)))
        elif topic == GNSS_VELOCITY_TOPIC:
            # GNSS simulator publishes world ENU: x=East, y=North. Precision control uses NED.
            east = float(msg.twist.linear.x)
            north = float(msg.twist.linear.y)
            if math.isfinite(north) and math.isfinite(east):
                gnss_velocities.append(TimedVector2(time_s, north, east))
        elif topic == LOCAL_POSITION_TOPIC:
            x = float(msg.x)
            y = float(msg.y)
            if bool(msg.xy_valid) and math.isfinite(x) and math.isfinite(y):
                local_positions.append(TimedVector2(time_s, x, y))
        else:
            if len(msg.position) < 2 or len(msg.velocity) < 2:
                continue
            px, py = float(msg.position[0]), float(msg.position[1])
            vx, vy = float(msg.velocity[0]), float(msg.velocity[1])
            if all(math.isfinite(value) for value in (px, py, vx, vy)):
                setpoints.append(TimedSetpoint(time_s, px, py, vx, vy))

    setpoints.sort(key=lambda item: item.time_s)
    local_positions.sort(key=lambda item: item.time_s)
    gnss_velocities.sort(key=lambda item: item.time_s)
    states.sort()
    return setpoints, local_positions, gnss_velocities, states


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, _, _ = load_episode(bag)
    setpoints, local_positions, gnss_velocities, states = load_controller_streams(bag)
    local_times = [item.time_s for item in local_positions]
    gnss_times = [item.time_s for item in gnss_velocities]

    baseline_errors: list[float] = []
    candidate_errors: list[float] = []
    recorded_ff_errors: list[float] = []
    candidate_ff_errors: list[float] = []
    previous_candidate_ff = (0.0, 0.0)
    previous_setpoint_time: float | None = None
    scored = 0
    gnss_missing = 0

    for setpoint in setpoints:
        gnss = latest_at_or_before(gnss_velocities, gnss_times, setpoint.time_s)
        local = nearest(local_positions, local_times, setpoint.time_s)
        deck_truth = interpolate_deck(deck, setpoint.time_s)
        if gnss is None:
            gnss_missing += 1
            continue
        if local is None or deck_truth is None:
            continue

        desired_x, desired_y = clamp_norm(
            VELOCITY_FEEDFORWARD_GAIN * gnss.x,
            VELOCITY_FEEDFORWARD_GAIN * gnss.y,
            MAXIMUM_FEEDFORWARD_MPS,
        )
        if previous_setpoint_time is None or setpoint.time_s - previous_setpoint_time > 0.20:
            previous_candidate_ff = (0.0, 0.0)
        dt_s = 0.05 if previous_setpoint_time is None else max(1.0e-6, setpoint.time_s - previous_setpoint_time)
        maximum_delta = MAXIMUM_FEEDFORWARD_ACCELERATION_MPS2 * dt_s
        dx, dy = desired_x - previous_candidate_ff[0], desired_y - previous_candidate_ff[1]
        dx, dy = clamp_norm(dx, dy, maximum_delta)
        candidate_ff = (previous_candidate_ff[0] + dx, previous_candidate_ff[1] + dy)
        previous_candidate_ff = candidate_ff
        previous_setpoint_time = setpoint.time_s

        if latest_state(states, setpoint.time_s) != WAIT_STATE:
            continue

        baseline_eff_x = PX4_XY_POSITION_GAIN * (setpoint.px - local.x) + setpoint.vfx
        baseline_eff_y = PX4_XY_POSITION_GAIN * (setpoint.py - local.y) + setpoint.vfy
        candidate_eff_x = PX4_XY_POSITION_GAIN * (setpoint.px - local.x) + candidate_ff[0]
        candidate_eff_y = PX4_XY_POSITION_GAIN * (setpoint.py - local.y) + candidate_ff[1]
        baseline_errors.append(math.hypot(baseline_eff_x - deck_truth.velocity_x, baseline_eff_y - deck_truth.velocity_y))
        candidate_errors.append(math.hypot(candidate_eff_x - deck_truth.velocity_x, candidate_eff_y - deck_truth.velocity_y))
        recorded_ff_errors.append(math.hypot(setpoint.vfx - VELOCITY_FEEDFORWARD_GAIN * deck_truth.velocity_x, setpoint.vfy - VELOCITY_FEEDFORWARD_GAIN * deck_truth.velocity_y))
        candidate_ff_errors.append(math.hypot(candidate_ff[0] - VELOCITY_FEEDFORWARD_GAIN * deck_truth.velocity_x, candidate_ff[1] - VELOCITY_FEEDFORWARD_GAIN * deck_truth.velocity_y))
        scored += 1

    baseline = summary(baseline_errors)
    candidate = summary(candidate_errors)
    if baseline["p95"] is None or candidate["p95"] is None:
        raise RuntimeError(f"{bag}: no WAIT samples scored")
    improvement = (float(baseline["p95"]) - float(candidate["p95"])) / float(baseline["p95"])
    return {
        "bag": str(bag),
        "wait_scored_sample_count": scored,
        "gnss_missing_setpoint_count": gnss_missing,
        "recorded_effective_velocity_target_error_mps": baseline,
        "ideal_gnss_effective_velocity_target_error_mps": candidate,
        "p95_improvement_fraction": improvement,
        "recorded_velocity_ff_error_vs_0p25_gt_deck_mps": summary(recorded_ff_errors),
        "ideal_gnss_velocity_ff_error_vs_0p25_gt_deck_mps": summary(candidate_ff_errors),
        "p95_improved": float(candidate["p95"]) < float(baseline["p95"]),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    baseline_worst = max(float(item["recorded_effective_velocity_target_error_mps"]["p95"]) for item in episodes)
    candidate_worst = max(float(item["ideal_gnss_effective_velocity_target_error_mps"]["p95"]) for item in episodes)
    worst_improvement = (baseline_worst - candidate_worst) / baseline_worst
    all_improved = all(bool(item["p95_improved"]) for item in episodes)
    supported = all_improved and worst_improvement >= MINIMUM_WORST_P95_IMPROVEMENT
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline upper-bound evaluation only",
        "gnss_profile_assumption": "historical formal bags use ideal GNSS; verify via per-episode velocity error before online promotion",
        "candidate": "keep recorded B1 position target; replace only 0.25x deck velocity feedforward by causal held ideal-GNSS velocity with production slew/norm limits",
        "pre_registered_gate": {
            "all_episodes_effective_velocity_target_p95_must_improve": ALL_EPISODES_MUST_IMPROVE_P95,
            "minimum_worst_p95_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT,
        },
        "episodes": episodes,
        "baseline_worst_p95_mps": baseline_worst,
        "candidate_worst_p95_mps": candidate_worst,
        "worst_p95_improvement_fraction": worst_improvement,
        "all_episode_p95_improved": all_improved,
        "ideal_gnss_velocity_upper_bound_supported": supported,
        "conclusion": "IDEAL_GNSS_VELOCITY_UPPER_BOUND_SUPPORTED" if supported else "IDEAL_GNSS_VELOCITY_UPPER_BOUND_NOT_SUPPORTED",
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
