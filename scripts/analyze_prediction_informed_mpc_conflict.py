#!/usr/bin/env python3
"""Diagnose objective conflict in prediction-informed Relative MPC bags.

Ground Truth is used offline only. The online controller is not modified.
This diagnostic intentionally uses rosbag receipt time, matching the existing
tracking-lag diagnostic, and reports that timing basis explicitly.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence, TypeVar

from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    TimedDeckSample,
    interpolate_deck,
    latest_state,
    load_episode,
    percentile,
)
from evaluate_deck_motion_shadow import load_ros_modules

TRAJECTORY_TOPIC = "/landing/deck_motion_shadow/trajectory"
MPC_CONTROL_TOPIC = "/landing/relative_mpc/first_control"
MPC_STATE_TOPIC = "/landing/relative_mpc/current_state"
LOOKAHEAD_S = 0.45
PAIR_TOLERANCE_S = 0.035


@dataclass(frozen=True)
class TimedVector2:
    time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class TimedMpcState:
    time_s: float
    ex: float
    ey: float
    vx: float
    vy: float


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def duration_seconds(duration: Any) -> float:
    return float(duration.sec) + 1.0e-9 * float(duration.nanosec)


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


T = TypeVar("T")


def nearest_by_time(samples: Sequence[T], times: Sequence[float], time_s: float) -> T | None:
    if not samples:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda item: abs(times[item] - time_s))
    if abs(times[best] - time_s) > PAIR_TOLERANCE_S:
        return None
    return samples[best]


def evaluate_episode(bag_path: Path) -> dict[str, Any]:
    deck_truth, uav_samples, states = load_episode(bag_path)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {TRAJECTORY_TOPIC, MPC_CONTROL_TOPIC, MPC_STATE_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    leads: list[TimedVector2] = []
    controls: list[TimedVector2] = []
    mpc_states: list[TimedMpcState] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == MPC_CONTROL_TOPIC:
            x = float(message.vector.x)
            y = float(message.vector.y)
            if math.isfinite(x) and math.isfinite(y):
                controls.append(TimedVector2(time_s, x, y))
        elif topic == MPC_STATE_TOPIC:
            values = (
                float(message.pose.pose.position.x),
                float(message.pose.pose.position.y),
                float(message.twist.twist.linear.x),
                float(message.twist.twist.linear.y),
            )
            if all(math.isfinite(value) for value in values):
                mpc_states.append(TimedMpcState(time_s, *values))
        else:
            origin = None
            future = None
            for point in message.points:
                if len(point.transforms) != 1:
                    continue
                tau = duration_seconds(point.time_from_start)
                transform = point.transforms[0]
                value = (float(transform.translation.x), float(transform.translation.y))
                if not all(math.isfinite(item) for item in value):
                    continue
                if abs(tau) <= 1.0e-6:
                    origin = value
                if abs(tau - LOOKAHEAD_S) <= 1.0e-6:
                    future = value
            if origin is not None and future is not None:
                leads.append(
                    TimedVector2(time_s, future[0] - origin[0], future[1] - origin[1])
                )

    controls.sort(key=lambda sample: sample.time_s)
    mpc_states.sort(key=lambda sample: sample.time_s)
    control_times = [sample.time_s for sample in controls]
    state_times = [sample.time_s for sample in mpc_states]

    lead_norms: list[float] = []
    control_projection: list[float] = []
    actual_e_norms: list[float] = []
    preview_objective_residuals: list[float] = []
    zero_objective_residuals: list[float] = []
    relative_velocity_estimation_errors: list[float] = []
    opposing = 0
    assisting = 0
    neutral = 0
    state_closer_to_preview = 0
    paired = 0

    for lead in leads:
        control = nearest_by_time(controls, control_times, lead.time_s)
        state = nearest_by_time(mpc_states, state_times, lead.time_s)
        if control is None or state is None:
            continue
        norm = math.hypot(lead.x, lead.y)
        if norm <= 1.0e-6:
            continue
        paired += 1
        lead_norms.append(norm)
        projection = (control.x * lead.x + control.y * lead.y) / norm
        control_projection.append(projection)
        if projection < -0.05:
            opposing += 1
        elif projection > 0.05:
            assisting += 1
        else:
            neutral += 1

        zero_residual = math.hypot(state.ex, state.ey)
        # If the UAV were intentionally placed at the future-deck point, then
        # current deck minus UAV would be approximately -lead.
        preview_residual = math.hypot(state.ex + lead.x, state.ey + lead.y)
        zero_objective_residuals.append(zero_residual)
        preview_objective_residuals.append(preview_residual)
        actual_e_norms.append(zero_residual)
        if preview_residual < zero_residual:
            state_closer_to_preview += 1

        deck = interpolate_deck(deck_truth, state.time_s)
        uav = interpolate_uav(uav_samples, state.time_s)
        if deck is not None and uav is not None:
            gt_vx = deck.velocity_x - uav[2]
            gt_vy = deck.velocity_y - uav[3]
            relative_velocity_estimation_errors.append(
                math.hypot(state.vx - gt_vx, state.vy - gt_vy)
            )

    return {
        "bag": str(bag_path),
        "timing_basis": "rosbag receipt time; diagnostic only",
        "lookahead_s": LOOKAHEAD_S,
        "paired_wait_samples": paired,
        "future_lead_m": summary(lead_norms),
        "mpc_first_control_projection_along_future_lead_mps2": summary(control_projection),
        "control_direction_fraction": {
            "opposing_lt_minus_0p05": opposing / paired if paired else None,
            "assisting_gt_plus_0p05": assisting / paired if paired else None,
            "neutral": neutral / paired if paired else None,
        },
        "current_zero_objective_position_residual_m": summary(zero_objective_residuals),
        "preview_offset_position_residual_m_diagnostic": summary(preview_objective_residuals),
        "state_closer_to_preview_offset_fraction": (
            state_closer_to_preview / paired if paired else None
        ),
        "mpc_relative_velocity_state_vs_gt_error_mps": summary(
            relative_velocity_estimation_errors
        ),
        "ground_truth_usage": "offline diagnosis only",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()
    result = {
        "schema_version": 1,
        "episodes": [evaluate_episode(path) for path in args.bags],
    }
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
