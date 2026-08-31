#!/usr/bin/env python3
"""Check whether Relative MPC acceleration helps or opposes true horizontal relative-velocity damping.

Ground Truth is used offline only. With v_rel = v_deck - v_uav, an MPC UAV
acceleration contribution aligned with v_rel reduces relative-speed energy.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import WAIT_STATE, interpolate_deck, latest_state, load_episode
from evaluate_deck_motion_shadow import load_ros_modules

CONTROL_TOPIC = "/landing/relative_mpc/first_control"
MPC_STATE_TOPIC = "/landing/relative_mpc/current_state"
PAIR_TOLERANCE_S = 0.04
UNSAFE_SPEED_MPS = 0.15
DIRECTION_THRESHOLD_MPS2 = 0.05


@dataclass(frozen=True)
class TimedControl:
    time_s: float
    ax: float
    ay: float


@dataclass(frozen=True)
class TimedEstimatedVelocity:
    time_s: float
    vx: float
    vy: float


def percentile(values: Sequence[float], p: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    x = p * (len(ordered) - 1)
    lo = int(math.floor(x))
    hi = int(math.ceil(x))
    if lo == hi:
        return float(ordered[lo])
    w = x - lo
    return float(ordered[lo] * (1.0 - w) + ordered[hi] * w)


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None, "min": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
        "min": min(values),
    }


def interpolate_uav(samples: Sequence[tuple[float, float, float, float, float]], time_s: float) -> tuple[float, float] | None:
    if not samples or time_s < samples[0][0] or time_s > samples[-1][0]:
        return None
    times = [item[0] for item in samples]
    idx = bisect.bisect_left(times, time_s)
    if idx < len(samples) and abs(samples[idx][0] - time_s) <= 1e-6:
        return samples[idx][3], samples[idx][4]
    if idx == 0 or idx >= len(samples):
        return None
    a = samples[idx - 1]
    b = samples[idx]
    dt = b[0] - a[0]
    if dt <= 0.0:
        return None
    r = (time_s - a[0]) / dt
    return a[3] + r * (b[3] - a[3]), a[4] + r * (b[4] - a[4])


def nearest_state(samples: Sequence[TimedEstimatedVelocity], time_s: float) -> TimedEstimatedVelocity | None:
    if not samples:
        return None
    times = [item.time_s for item in samples]
    idx = bisect.bisect_left(times, time_s)
    candidates = []
    if idx < len(samples):
        candidates.append(samples[idx])
    if idx > 0:
        candidates.append(samples[idx - 1])
    best = min(candidates, key=lambda item: abs(item.time_s - time_s))
    return best if abs(best.time_s - time_s) <= PAIR_TOLERANCE_S else None


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, uav, states = load_episode(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="sqlite3"), ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {CONTROL_TOPIC, MPC_STATE_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    controls: list[TimedControl] = []
    estimated: list[TimedEstimatedVelocity] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        t = timestamp_ns * 1e-9
        if latest_state(states, t) != WAIT_STATE:
            continue
        msg = deserialize_message(serialized, message_types[topic])
        if topic == CONTROL_TOPIC:
            ax = float(msg.vector.x)
            ay = float(msg.vector.y)
            if math.isfinite(ax) and math.isfinite(ay):
                controls.append(TimedControl(t, ax, ay))
        else:
            vx = float(msg.twist.twist.linear.x)
            vy = float(msg.twist.twist.linear.y)
            if math.isfinite(vx) and math.isfinite(vy):
                estimated.append(TimedEstimatedVelocity(t, vx, vy))

    true_projection: list[float] = []
    estimated_projection: list[float] = []
    unsafe_true_projection: list[float] = []
    damping = anti = neutral = 0
    unsafe_damping = unsafe_anti = unsafe_neutral = 0
    direction_disagreement = 0
    paired = 0

    for control in controls:
        d = interpolate_deck(deck, control.time_s)
        uv = interpolate_uav(uav, control.time_s)
        est = nearest_state(estimated, control.time_s)
        if d is None or uv is None or est is None:
            continue
        true_vx = d.velocity_x - uv[0]
        true_vy = d.velocity_y - uv[1]
        true_norm = math.hypot(true_vx, true_vy)
        if true_norm <= 1e-6:
            continue
        p_true = (control.ax * true_vx + control.ay * true_vy) / true_norm
        est_norm = math.hypot(est.vx, est.vy)
        p_est = 0.0 if est_norm <= 1e-6 else (control.ax * est.vx + control.ay * est.vy) / est_norm
        true_projection.append(p_true)
        estimated_projection.append(p_est)
        paired += 1
        if p_true > DIRECTION_THRESHOLD_MPS2:
            damping += 1
        elif p_true < -DIRECTION_THRESHOLD_MPS2:
            anti += 1
        else:
            neutral += 1
        if (p_true > DIRECTION_THRESHOLD_MPS2) != (p_est > DIRECTION_THRESHOLD_MPS2) and (p_true < -DIRECTION_THRESHOLD_MPS2) != (p_est < -DIRECTION_THRESHOLD_MPS2):
            direction_disagreement += 1
        if true_norm > UNSAFE_SPEED_MPS:
            unsafe_true_projection.append(p_true)
            if p_true > DIRECTION_THRESHOLD_MPS2:
                unsafe_damping += 1
            elif p_true < -DIRECTION_THRESHOLD_MPS2:
                unsafe_anti += 1
            else:
                unsafe_neutral += 1

    unsafe_total = unsafe_damping + unsafe_anti + unsafe_neutral
    return {
        "bag": str(bag),
        "paired_wait_samples": paired,
        "mpc_accel_projection_along_true_vrel_mps2": summary(true_projection),
        "mpc_accel_projection_along_estimated_vrel_mps2": summary(estimated_projection),
        "all_samples_direction_fraction": {
            "damping": damping / paired if paired else None,
            "anti_damping": anti / paired if paired else None,
            "neutral": neutral / paired if paired else None,
        },
        "true_relative_speed_gt_0p15": {
            "sample_count": unsafe_total,
            "projection_mps2": summary(unsafe_true_projection),
            "damping_fraction": unsafe_damping / unsafe_total if unsafe_total else None,
            "anti_damping_fraction": unsafe_anti / unsafe_total if unsafe_total else None,
            "neutral_fraction": unsafe_neutral / unsafe_total if unsafe_total else None,
        },
        "estimated_vs_true_direction_disagreement_fraction": direction_disagreement / paired if paired else None,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    payload = {
        "schema_version": 1,
        "ground_truth_usage": "offline diagnostic only",
        "episodes": episodes,
        "aggregate": {
            "minimum_unsafe_damping_fraction": min(float(item["true_relative_speed_gt_0p15"]["damping_fraction"]) for item in episodes),
            "maximum_unsafe_anti_damping_fraction": max(float(item["true_relative_speed_gt_0p15"]["anti_damping_fraction"]) for item in episodes),
            "maximum_direction_disagreement_fraction": max(float(item["estimated_vs_true_direction_disagreement_fraction"]) for item in episodes),
        },
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
