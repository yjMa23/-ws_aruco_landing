#!/usr/bin/env python3
"""Counterfactual MPC-mode relative-velocity damping on recorded dynamic Bags.

Ground Truth is offline-only. The recorded B1 position target is held fixed.
The counterfactual replays the production horizontal velocity-feedforward limiter:
  desired = alpha * v_deck_est + beta * (v_deck_est - v_uav)
with alpha frozen to 0.25, max norm 1.5 m/s, and slew 1.0 m/s^2.
PX4 outer-loop velocity before XY limiting is reconstructed as:
  v_eff = 0.95 * (p_sp - p_uav) + v_ff_replayed

The beta grid is pre-registered. beta=0 must reproduce the recorded feedforward
closely enough or the whole counterfactual is rejected.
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

TRAJECTORY_SETPOINT_TOPIC = "/fmu/in/trajectory_setpoint"
DECK_ODOMETRY_TOPIC = "/landing/estimated_deck_odometry"
MPC_XY_P = 0.95
ALPHA = 0.25
BETA_GRID = (0.0, 0.125, 0.25, 0.50)
MAX_FEEDFORWARD_MPS = 1.5
MAX_FEEDFORWARD_ACCEL_MPS2 = 1.0
PAIR_TOLERANCE_S = 0.035
MAX_BASELINE_REPLAY_P95_MPS = 0.02
MIN_IMPROVEMENT_FRACTION = 0.15


@dataclass(frozen=True)
class TimedSetpoint:
    time_s: float
    px: float
    py: float
    vx: float
    vy: float


@dataclass(frozen=True)
class TimedVelocity:
    time_s: float
    vx: float
    vy: float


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


def clamp_norm(x: float, y: float, maximum: float) -> tuple[float, float]:
    norm = math.hypot(x, y)
    if norm <= maximum or norm <= 1.0e-12:
        return x, y
    scale = maximum / norm
    return scale * x, scale * y


def interpolate_uav(samples: Sequence[tuple[float, float, float, float, float]], time_s: float) -> tuple[float, float, float, float] | None:
    if not samples or time_s < samples[0][0] or time_s > samples[-1][0]:
        return None
    times = [sample[0] for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper][0] - time_s) <= 1.0e-6:
        sample = samples[upper]
        return sample[1], sample[2], sample[3], sample[4]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    span = after[0] - before[0]
    if span <= 0.0:
        return None
    ratio = (time_s - before[0]) / span
    return tuple(before[index] + ratio * (after[index] - before[index]) for index in range(1, 5))  # type: ignore[return-value]


def nearest_velocity(samples: Sequence[TimedVelocity], times: Sequence[float], time_s: float) -> TimedVelocity | None:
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


def load_online(bag: Path, states: Sequence[tuple[float, str]]) -> tuple[list[TimedSetpoint], list[TimedVelocity]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {TRAJECTORY_SETPOINT_TOPIC, DECK_ODOMETRY_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing {sorted(missing)}")
    types = {topic: get_message(topic_types[topic]) for topic in required}
    setpoints: list[TimedSetpoint] = []
    deck_velocities: list[TimedVelocity] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in types:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        msg = deserialize_message(serialized, types[topic])
        if topic == TRAJECTORY_SETPOINT_TOPIC:
            values = (float(msg.position[0]), float(msg.position[1]), float(msg.velocity[0]), float(msg.velocity[1]))
            if all(math.isfinite(value) for value in values):
                setpoints.append(TimedSetpoint(time_s, *values))
        else:
            vx = float(msg.twist.twist.linear.x)
            vy = float(msg.twist.twist.linear.y)
            if math.isfinite(vx) and math.isfinite(vy):
                deck_velocities.append(TimedVelocity(time_s, vx, vy))
    setpoints.sort(key=lambda item: item.time_s)
    deck_velocities.sort(key=lambda item: item.time_s)
    return setpoints, deck_velocities


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck_truth, uav, states = load_episode(bag)
    setpoints, deck_estimates = load_online(bag, states)
    deck_times = [sample.time_s for sample in deck_estimates]
    replay_errors = {beta: [] for beta in BETA_GRID}
    effective_target_errors = {beta: [] for beta in BETA_GRID}
    previous = {beta: None for beta in BETA_GRID}
    previous_time: float | None = None
    paired = 0

    for sp in setpoints:
        u = interpolate_uav(uav, sp.time_s)
        truth = interpolate_deck(deck_truth, sp.time_s)
        estimate = nearest_velocity(deck_estimates, deck_times, sp.time_s)
        if u is None or truth is None or estimate is None:
            continue
        dt = 0.05 if previous_time is None else sp.time_s - previous_time
        if not math.isfinite(dt) or dt <= 0.0 or dt > 0.2:
            dt = 0.05
        pos_corr = (MPC_XY_P * (sp.px - u[0]), MPC_XY_P * (sp.py - u[1]))
        for beta in BETA_GRID:
            desired_x = ALPHA * estimate.vx + beta * (estimate.vx - u[2])
            desired_y = ALPHA * estimate.vy + beta * (estimate.vy - u[3])
            desired_x, desired_y = clamp_norm(desired_x, desired_y, MAX_FEEDFORWARD_MPS)
            prior = previous[beta]
            if prior is None:
                # Use the recorded command as the actual pre-WAIT controller history anchor.
                prior = (sp.vx, sp.vy)
            delta_x = desired_x - prior[0]
            delta_y = desired_y - prior[1]
            delta_x, delta_y = clamp_norm(delta_x, delta_y, MAX_FEEDFORWARD_ACCEL_MPS2 * dt)
            limited = (prior[0] + delta_x, prior[1] + delta_y)
            previous[beta] = limited
            if beta == 0.0:
                replay_errors[beta].append(math.hypot(limited[0] - sp.vx, limited[1] - sp.vy))
            eff_x = pos_corr[0] + limited[0]
            eff_y = pos_corr[1] + limited[1]
            effective_target_errors[beta].append(math.hypot(eff_x - truth.velocity_x, eff_y - truth.velocity_y))
        previous_time = sp.time_s
        paired += 1

    return {
        "bag": str(bag),
        "paired_wait_samples": paired,
        "beta0_feedforward_replay_error_mps": summary(replay_errors[0.0]),
        "effective_velocity_target_error_mps": {
            f"{beta:.3f}": summary(effective_target_errors[beta]) for beta in BETA_GRID
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    replay_worst = max(float(ep["beta0_feedforward_replay_error_mps"]["p95"]) for ep in episodes)
    replay_valid = replay_worst <= MAX_BASELINE_REPLAY_P95_MPS
    baseline_worst = max(float(ep["effective_velocity_target_error_mps"]["0.000"]["p95"]) for ep in episodes)
    table = []
    for beta in BETA_GRID:
        key = f"{beta:.3f}"
        worst = max(float(ep["effective_velocity_target_error_mps"][key]["p95"]) for ep in episodes)
        improvement = (baseline_worst - worst) / baseline_worst if baseline_worst > 0.0 else 0.0
        table.append({
            "relative_velocity_damping_gain": beta,
            "worst_episode_p95_mps": worst,
            "improvement_fraction_vs_beta0": improvement,
            "improvement_gate_passed": improvement >= MIN_IMPROVEMENT_FRACTION,
        })
    selected = min(table, key=lambda row: (row["worst_episode_p95_mps"], row["relative_velocity_damping_gain"]))
    supported = bool(
        replay_valid
        and selected["relative_velocity_damping_gain"] > 0.0
        and selected["improvement_gate_passed"]
    )
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline diagnostic only",
        "frozen_velocity_feedforward_gain": ALPHA,
        "pre_registered_beta_grid": list(BETA_GRID),
        "max_beta0_replay_p95_mps": MAX_BASELINE_REPLAY_P95_MPS,
        "minimum_improvement_fraction": MIN_IMPROVEMENT_FRACTION,
        "episodes": episodes,
        "beta0_replay_worst_p95_mps": replay_worst,
        "beta0_replay_valid": replay_valid,
        "baseline_beta0_worst_episode_p95_mps": baseline_worst,
        "candidate_table": table,
        "selected_relative_velocity_damping_gain": selected["relative_velocity_damping_gain"],
        "supported": supported,
        "conclusion": "MPC_VELOCITY_DAMPING_SUPPORTED" if supported else "MPC_VELOCITY_DAMPING_NOT_SUPPORTED",
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 2


if __name__ == "__main__":
    raise SystemExit(main())
