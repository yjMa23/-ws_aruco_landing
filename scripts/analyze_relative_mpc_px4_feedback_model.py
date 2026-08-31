#!/usr/bin/env python3
"""Evaluate a parameter-free PX4-aware one-step Relative-MPC dynamics model.

The production Relative MPC predicts horizontal relative velocity with

    v_rel[k+1] = v_rel[k] + dt * (a_deck[k] - u_mpc[k])

and therefore treats its acceleration feedforward as realized UAV acceleration.  PX4
actually adds position/velocity feedback before the acceleration controller.  This
offline-only diagnostic reconstructs the documented PX4 feedback with the frozen
parameters used by the SITL baseline:

    v_sp = 0.95 * (p_sp - p_uav) + v_ff
    a_uav ~= u_mpc + 1.8 * (v_sp - v_uav) - 0.2 * a_uav_measured

The candidate uses only quantities available online at the current control cycle. Deck
Ground Truth is used only to score the next-step relative velocity. No fitted parameter,
future twist, or Ground Truth enters the candidate model.

Promotion gate (pre-registered here): over the persistent combined/rigid six-bag matrix,
both aggregate RMSE and P95 must improve by at least 25%, and no episode P95 may regress.
A failure stops the PX4-aware-MPC direction before any online controller change.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence, TypeVar

from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    interpolate_deck,
    latest_state,
    load_episode,
    percentile,
)
from evaluate_deck_motion_shadow import load_ros_modules

MPC_STATE_TOPIC = "/landing/relative_mpc/current_state"
MPC_CONTROL_TOPIC = "/landing/relative_mpc/first_control"
DECK_ACCELERATION_TOPIC = "/landing/estimated_deck_acceleration"
TRAJECTORY_SETPOINT_TOPIC = "/fmu/in/trajectory_setpoint"
LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"
LANDING_STATE_TOPIC = "/landing/state"

DT_S = 0.05
PAIR_TOLERANCE_S = 0.03
PX4_POSITION_P = 0.95
PX4_VELOCITY_P = 1.8
PX4_VELOCITY_D = 0.2
MINIMUM_IMPROVEMENT = 0.25


@dataclass(frozen=True)
class TimedState:
    time_s: float
    ex: float
    ey: float
    rvx: float
    rvy: float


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
    vx: float
    vy: float


@dataclass(frozen=True)
class TimedLocalState:
    time_s: float
    x: float
    y: float
    vx: float
    vy: float
    ax: float
    ay: float


T = TypeVar("T")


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
    best = min(candidates, key=lambda candidate: abs(times[candidate] - time_s))
    if abs(times[best] - time_s) > PAIR_TOLERANCE_S:
        return None
    return samples[best]


def interpolate_local(samples: Sequence[TimedLocalState], time_s: float) -> TimedLocalState | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [item.time_s for item in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= 1.0e-6:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    span = after.time_s - before.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - before.time_s) / span
    def mix(a: float, b: float) -> float:
        return a + ratio * (b - a)
    return TimedLocalState(
        time_s,
        mix(before.x, after.x),
        mix(before.y, after.y),
        mix(before.vx, after.vx),
        mix(before.vy, after.vy),
        mix(before.ax, after.ax),
        mix(before.ay, after.ay),
    )


def load_online_streams(bag: Path) -> tuple[
    list[TimedState],
    list[TimedVector2],
    list[TimedVector2],
    list[TimedSetpoint],
    list[TimedLocalState],
    list[tuple[float, str]],
]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {
        MPC_STATE_TOPIC,
        MPC_CONTROL_TOPIC,
        DECK_ACCELERATION_TOPIC,
        TRAJECTORY_SETPOINT_TOPIC,
        LOCAL_POSITION_TOPIC,
        LANDING_STATE_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    states: list[TimedState] = []
    controls: list[TimedVector2] = []
    deck_accels: list[TimedVector2] = []
    setpoints: list[TimedSetpoint] = []
    locals_: list[TimedLocalState] = []
    landing_states: list[tuple[float, str]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        msg = deserialize_message(serialized, message_types[topic])
        if topic == LANDING_STATE_TOPIC:
            landing_states.append((time_s, str(msg.data)))
        elif topic == MPC_STATE_TOPIC:
            values = (
                float(msg.pose.pose.position.x),
                float(msg.pose.pose.position.y),
                float(msg.twist.twist.linear.x),
                float(msg.twist.twist.linear.y),
            )
            if all(math.isfinite(value) for value in values):
                states.append(TimedState(time_s, *values))
        elif topic == MPC_CONTROL_TOPIC:
            values = (float(msg.vector.x), float(msg.vector.y))
            if all(math.isfinite(value) for value in values):
                controls.append(TimedVector2(time_s, *values))
        elif topic == DECK_ACCELERATION_TOPIC:
            values = (float(msg.twist.linear.x), float(msg.twist.linear.y))
            if all(math.isfinite(value) for value in values):
                deck_accels.append(TimedVector2(time_s, *values))
        elif topic == TRAJECTORY_SETPOINT_TOPIC:
            if len(msg.position) < 2 or len(msg.velocity) < 2:
                continue
            values = (
                float(msg.position[0]), float(msg.position[1]),
                float(msg.velocity[0]), float(msg.velocity[1]),
            )
            if all(math.isfinite(value) for value in values):
                setpoints.append(TimedSetpoint(time_s, *values))
        else:
            values = (
                float(msg.x), float(msg.y), float(msg.vx), float(msg.vy),
                float(msg.ax), float(msg.ay),
            )
            if bool(msg.xy_valid) and bool(msg.v_xy_valid) and all(math.isfinite(value) for value in values):
                locals_.append(TimedLocalState(time_s, *values))

    for sequence in (states, controls, deck_accels, setpoints, locals_, landing_states):
        sequence.sort(key=lambda item: item[0] if isinstance(item, tuple) else item.time_s)
    return states, controls, deck_accels, setpoints, locals_, landing_states


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck_truth, _, _ = load_episode(bag)
    states, controls, deck_accels, setpoints, locals_, landing_states = load_online_streams(bag)
    state_times = [item.time_s for item in states]
    accel_times = [item.time_s for item in deck_accels]
    setpoint_times = [item.time_s for item in setpoints]
    local_times = [item.time_s for item in locals_]

    ideal_errors: list[float] = []
    px4_aware_errors: list[float] = []
    feedback_norms: list[float] = []
    scored = 0
    for control in controls:
        if latest_state(landing_states, control.time_s) != WAIT_STATE:
            continue
        state = nearest(states, state_times, control.time_s)
        adeck = nearest(deck_accels, accel_times, control.time_s)
        setpoint = nearest(setpoints, setpoint_times, control.time_s)
        local = nearest(locals_, local_times, control.time_s)
        local_next = interpolate_local(locals_, control.time_s + DT_S)
        deck_next = interpolate_deck(deck_truth, control.time_s + DT_S)
        if None in (state, adeck, setpoint, local, local_next, deck_next):
            continue
        assert state is not None and adeck is not None and setpoint is not None
        assert local is not None and local_next is not None and deck_next is not None

        truth_next_x = deck_next.velocity_x - local_next.vx
        truth_next_y = deck_next.velocity_y - local_next.vy

        ideal_x = state.rvx + DT_S * (adeck.x - control.x)
        ideal_y = state.rvy + DT_S * (adeck.y - control.y)

        velocity_sp_x = PX4_POSITION_P * (setpoint.px - local.x) + setpoint.vx
        velocity_sp_y = PX4_POSITION_P * (setpoint.py - local.y) + setpoint.vy
        feedback_x = PX4_VELOCITY_P * (velocity_sp_x - local.vx) - PX4_VELOCITY_D * local.ax
        feedback_y = PX4_VELOCITY_P * (velocity_sp_y - local.vy) - PX4_VELOCITY_D * local.ay
        px4_aware_x = state.rvx + DT_S * (adeck.x - (control.x + feedback_x))
        px4_aware_y = state.rvy + DT_S * (adeck.y - (control.y + feedback_y))

        ideal_errors.append(math.hypot(ideal_x - truth_next_x, ideal_y - truth_next_y))
        px4_aware_errors.append(math.hypot(px4_aware_x - truth_next_x, px4_aware_y - truth_next_y))
        feedback_norms.append(math.hypot(feedback_x, feedback_y))
        scored += 1

    if not ideal_errors:
        raise RuntimeError(f"{bag}: no paired WAIT samples")
    ideal = summary(ideal_errors)
    candidate = summary(px4_aware_errors)
    ideal_rmse = float(ideal["rmse"])
    candidate_rmse = float(candidate["rmse"])
    ideal_p95 = float(ideal["p95"])
    candidate_p95 = float(candidate["p95"])
    return {
        "bag": str(bag),
        "sample_count": scored,
        "ideal_model_next_relative_velocity_error_mps": ideal,
        "px4_aware_model_next_relative_velocity_error_mps": candidate,
        "px4_feedback_acceleration_norm_mps2": summary(feedback_norms),
        "rmse_improvement_fraction": (ideal_rmse - candidate_rmse) / ideal_rmse,
        "p95_improvement_fraction": (ideal_p95 - candidate_p95) / ideal_p95,
        "p95_not_regressed": candidate_p95 <= ideal_p95,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]

    ideal_values: list[float] = []
    candidate_values: list[float] = []
    # Aggregate from episode RMSE/P95 cannot be reconstructed exactly from summaries, so
    # use count-weighted squared RMSE and worst episode P95 as conservative matrix metrics.
    total_count = sum(int(item["sample_count"]) for item in episodes)
    ideal_rmse = math.sqrt(sum(
        int(item["sample_count"]) * float(item["ideal_model_next_relative_velocity_error_mps"]["rmse"]) ** 2
        for item in episodes
    ) / total_count)
    candidate_rmse = math.sqrt(sum(
        int(item["sample_count"]) * float(item["px4_aware_model_next_relative_velocity_error_mps"]["rmse"]) ** 2
        for item in episodes
    ) / total_count)
    ideal_worst_p95 = max(float(item["ideal_model_next_relative_velocity_error_mps"]["p95"]) for item in episodes)
    candidate_worst_p95 = max(float(item["px4_aware_model_next_relative_velocity_error_mps"]["p95"]) for item in episodes)
    rmse_improvement = (ideal_rmse - candidate_rmse) / ideal_rmse
    p95_improvement = (ideal_worst_p95 - candidate_worst_p95) / ideal_worst_p95
    supported = (
        rmse_improvement >= MINIMUM_IMPROVEMENT
        and p95_improvement >= MINIMUM_IMPROVEMENT
        and all(bool(item["p95_not_regressed"]) for item in episodes)
    )
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline next-state scoring only",
        "candidate": "PX4 position-P + velocity-P/D feedback added to the Relative-MPC acceleration model; no fitted parameters",
        "fixed_px4_parameters": {
            "MPC_XY_P": PX4_POSITION_P,
            "MPC_XY_VEL_P_ACC": PX4_VELOCITY_P,
            "MPC_XY_VEL_D_ACC": PX4_VELOCITY_D,
            "velocity_integral": "not modeled",
        },
        "pre_registered_gate": {
            "minimum_aggregate_rmse_improvement_fraction": MINIMUM_IMPROVEMENT,
            "minimum_worst_episode_p95_improvement_fraction": MINIMUM_IMPROVEMENT,
            "each_episode_p95_must_not_regress": True,
        },
        "episodes": episodes,
        "aggregate": {
            "sample_count": total_count,
            "ideal_rmse_mps": ideal_rmse,
            "candidate_rmse_mps": candidate_rmse,
            "rmse_improvement_fraction": rmse_improvement,
            "ideal_worst_episode_p95_mps": ideal_worst_p95,
            "candidate_worst_episode_p95_mps": candidate_worst_p95,
            "worst_p95_improvement_fraction": p95_improvement,
        },
        "supported": supported,
        "conclusion": "RELATIVE_MPC_PX4_FEEDBACK_MODEL_SUPPORTED" if supported else "RELATIVE_MPC_PX4_FEEDBACK_MODEL_NOT_SUPPORTED",
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
