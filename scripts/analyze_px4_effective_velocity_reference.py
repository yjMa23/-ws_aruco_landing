#!/usr/bin/env python3
"""Analyze PX4 outer-loop effective horizontal velocity reference.

For PX4 PositionControl, before XY speed limiting:
  v_sp_effective = MPC_XY_P * (p_sp - p_uav) + v_ff

Ground Truth is used offline only. This diagnostic evaluates a pre-registered
velocity-feedforward gain grid while keeping the recorded B1 position reference
fixed. It is a counterfactual reference diagnostic, not a closed-loop result.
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
    TimedDeckSample,
    interpolate_deck,
    latest_state,
    load_episode,
    percentile,
)
from evaluate_deck_motion_shadow import load_ros_modules

TRAJECTORY_SETPOINT_TOPIC = "/fmu/in/trajectory_setpoint"
MPC_XY_P = 0.95
ALPHA_GRID = (0.0, 0.25, 0.50, 0.75, 1.0)
PAIR_TOLERANCE_S = 0.035
MIN_IMPROVEMENT_FRACTION = 0.20


@dataclass(frozen=True)
class TimedSetpoint:
    time_s: float
    px: float
    py: float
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


def interpolate_uav(
    samples: Sequence[tuple[float, float, float, float, float]], time_s: float
) -> tuple[float, float, float, float] | None:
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
    return tuple(
        before[index] + ratio * (after[index] - before[index])
        for index in range(1, 5)
    )  # type: ignore[return-value]


def load_setpoints(bag: Path, states: Sequence[tuple[float, str]]) -> list[TimedSetpoint]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if TRAJECTORY_SETPOINT_TOPIC not in topic_types:
        raise RuntimeError(f"{bag}: missing {TRAJECTORY_SETPOINT_TOPIC}")
    message_type = get_message(topic_types[TRAJECTORY_SETPOINT_TOPIC])
    result: list[TimedSetpoint] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != TRAJECTORY_SETPOINT_TOPIC:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        msg = deserialize_message(serialized, message_type)
        values = (float(msg.position[0]), float(msg.position[1]), float(msg.velocity[0]), float(msg.velocity[1]))
        if all(math.isfinite(value) for value in values):
            result.append(TimedSetpoint(time_s, *values))
    return result


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, uav, states = load_episode(bag)
    setpoints = load_setpoints(bag, states)
    alpha_errors: dict[float, list[float]] = {alpha: [] for alpha in ALPHA_GRID}
    position_correction_norms: list[float] = []
    feedforward_norms: list[float] = []
    recorded_effective_vs_actual: list[float] = []
    paired = 0
    for sp in setpoints:
        u = interpolate_uav(uav, sp.time_s)
        truth = interpolate_deck(deck, sp.time_s)
        if u is None or truth is None:
            continue
        pos_correction = (MPC_XY_P * (sp.px - u[0]), MPC_XY_P * (sp.py - u[1]))
        position_correction_norms.append(math.hypot(*pos_correction))
        feedforward_norms.append(math.hypot(sp.vx, sp.vy))
        recorded_eff = (pos_correction[0] + sp.vx, pos_correction[1] + sp.vy)
        recorded_effective_vs_actual.append(math.hypot(recorded_eff[0] - u[2], recorded_eff[1] - u[3]))
        for alpha in ALPHA_GRID:
            vx = pos_correction[0] + alpha * sp.vx
            vy = pos_correction[1] + alpha * sp.vy
            alpha_errors[alpha].append(math.hypot(vx - truth.velocity_x, vy - truth.velocity_y))
        paired += 1
    return {
        "bag": str(bag),
        "paired_wait_samples": paired,
        "position_p_velocity_correction_mps": summary(position_correction_norms),
        "recorded_velocity_feedforward_mps": summary(feedforward_norms),
        "recorded_effective_velocity_target_minus_actual_uav_mps": summary(recorded_effective_vs_actual),
        "alpha_error_mps": {f"{alpha:.2f}": summary(alpha_errors[alpha]) for alpha in ALPHA_GRID},
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(bag) for bag in args.bags]
    candidate_table = []
    baseline_worst = max(float(ep["alpha_error_mps"]["1.00"]["p95"]) for ep in episodes)
    for alpha in ALPHA_GRID:
        key = f"{alpha:.2f}"
        worst = max(float(ep["alpha_error_mps"][key]["p95"]) for ep in episodes)
        improvement = (baseline_worst - worst) / baseline_worst
        candidate_table.append({
            "velocity_feedforward_gain": alpha,
            "worst_episode_p95_mps": worst,
            "improvement_fraction_vs_gain1": improvement,
            "improvement_gate_passed": improvement >= MIN_IMPROVEMENT_FRACTION,
        })
    selected = min(candidate_table, key=lambda row: (row["worst_episode_p95_mps"], row["velocity_feedforward_gain"]))
    supported = bool(selected["improvement_gate_passed"] and selected["velocity_feedforward_gain"] != 1.0)
    print(json.dumps({
        "schema_version": 1,
        "ground_truth_usage": "offline diagnostic only",
        "px4_position_gain": MPC_XY_P,
        "pre_registered_alpha_grid": list(ALPHA_GRID),
        "minimum_improvement_fraction": MIN_IMPROVEMENT_FRACTION,
        "episodes": episodes,
        "baseline_gain1_worst_episode_p95_mps": baseline_worst,
        "candidate_table": candidate_table,
        "selected_velocity_feedforward_gain": selected["velocity_feedforward_gain"],
        "supported": supported,
        "conclusion": "LOWER_VELOCITY_FEEDFORWARD_GAIN_SUPPORTED" if supported else "LOWER_VELOCITY_FEEDFORWARD_GAIN_NOT_SUPPORTED",
    }, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 2


if __name__ == "__main__":
    raise SystemExit(main())
