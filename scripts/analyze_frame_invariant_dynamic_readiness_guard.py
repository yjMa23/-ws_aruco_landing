#!/usr/bin/env python3
"""Evaluate a supplemental frame-invariant dynamic-readiness guard from frozen bags.

Offline design/authorization analysis only.  Ground Truth is used only to score candidate
open transitions and never enters the candidate signals.

The candidate guard is intentionally additive to the existing Reactive Landing Window:
production authorization would require BOTH the existing window and this guard.  It cannot
open landing earlier than the existing window.

Online candidate signals:
  horizontal error: latest synchronized visual deck-uav translation norm
  horizontal relative speed: fresh deck GNSS NED velocity - latest PX4 local NED velocity
  visual freshness: <= 0.20 s
  GNSS freshness: <= existing 1.00 s guidance timeout
  PX4 velocity freshness: <= 0.10 s

Two pre-registered position semantics are reported without selecting post hoc:
  raw:          ||r_visual,xy||
  age_envelope: ||r_visual,xy|| + visual_age * ||v_rel,GNSS||

Both use the frozen 0.15 m / 0.15 m/s thresholds and 1.0 s dwell.  Candidate opens are
further intersected with the recorded Reactive Landing Window open signal, matching the
intended supplemental-veto architecture.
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
    latest_state,
    load_episode,
)
from evaluate_deck_motion_shadow import load_ros_modules
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_landing_window_truth_gate import make_truth_history, truth_history_passes

REPLAY_INPUT_TOPIC = "/landing/deck_motion_shadow/replay_provenance/update_input"
TRAJECTORY_TOPIC = "/landing/deck_motion_shadow/trajectory"
GNSS_VELOCITY_TOPIC = "/deck/gps/velocity"
OPEN_TOPIC = "/landing/window_open"

ENTER_HORIZONTAL_ERROR_M = 0.15
ENTER_RELATIVE_SPEED_MPS = 0.15
REQUIRED_DWELL_S = 1.0
MAX_VISUAL_AGE_S = 0.20
MAX_GNSS_AGE_S = 1.00
MAX_UAV_VELOCITY_AGE_S = 0.10
MAX_CONTINUITY_GAP_S = 0.15
MAX_GNSS_ACCELERATION_MPS2 = 1.50


@dataclass(frozen=True)
class VisualRelativeSample:
    receipt_time_s: float
    x: float
    y: float


@dataclass(frozen=True)
class VelocitySample:
    receipt_time_s: float
    x: float
    y: float


def latest_causal(samples: Sequence[Any], time_s: float) -> Any | None:
    if not samples:
        return None
    times = [sample.receipt_time_s for sample in samples]
    index = bisect.bisect_right(times, time_s) - 1
    return samples[index] if index >= 0 else None


def extrapolated_gnss_velocity(
    samples: Sequence[VelocitySample], time_s: float
) -> tuple[float, float, float] | None:
    if not samples:
        return None
    times = [sample.receipt_time_s for sample in samples]
    index = bisect.bisect_right(times, time_s) - 1
    if index < 0:
        return None
    latest = samples[index]
    age = time_s - latest.receipt_time_s
    if index == 0:
        return latest.x, latest.y, age
    previous = samples[index - 1]
    dt = latest.receipt_time_s - previous.receipt_time_s
    if dt <= 1.0e-6 or dt > 0.5:
        return latest.x, latest.y, age
    ax = (latest.x - previous.x) / dt
    ay = (latest.y - previous.y) / dt
    norm = math.hypot(ax, ay)
    if norm > MAX_GNSS_ACCELERATION_MPS2 and norm > 1.0e-9:
        scale = MAX_GNSS_ACCELERATION_MPS2 / norm
        ax *= scale
        ay *= scale
    return latest.x + ax * age, latest.y + ay * age, age


def quadratic_gnss_velocity(
    samples: Sequence[VelocitySample], time_s: float
) -> tuple[float, float, float] | None:
    if not samples:
        return None
    times = [sample.receipt_time_s for sample in samples]
    index = bisect.bisect_right(times, time_s) - 1
    if index < 0:
        return None
    latest = samples[index]
    age = time_s - latest.receipt_time_s
    if index < 2:
        return latest.x, latest.y, age
    points = [samples[index - 2], samples[index - 1], latest]
    ts = [point.receipt_time_s for point in points]
    if min(ts[1] - ts[0], ts[2] - ts[1]) <= 1.0e-6 or ts[2] - ts[0] > 0.6:
        return latest.x, latest.y, age

    def lagrange(values: Sequence[float]) -> float:
        result = 0.0
        for i in range(3):
            basis = 1.0
            for j in range(3):
                if i != j:
                    basis *= (time_s - ts[j]) / (ts[i] - ts[j])
            result += values[i] * basis
        return result

    predicted_x = lagrange([point.x for point in points])
    predicted_y = lagrange([point.y for point in points])
    dx, dy = predicted_x - latest.x, predicted_y - latest.y
    maximum_delta = MAX_GNSS_ACCELERATION_MPS2 * max(0.0, age)
    delta_norm = math.hypot(dx, dy)
    if delta_norm > maximum_delta and delta_norm > 1.0e-9:
        scale = maximum_delta / delta_norm
        dx *= scale
        dy *= scale
    return latest.x + dx, latest.y + dy, age


def latest_uav_velocity(
    samples: Sequence[tuple[float, float, float, float, float]], time_s: float
) -> tuple[float, float, float] | None:
    if not samples:
        return None
    times = [sample[0] for sample in samples]
    index = bisect.bisect_right(times, time_s) - 1
    if index < 0:
        return None
    sample = samples[index]
    return sample[3], sample[4], time_s - sample[0]


def load_candidate_topics(
    bag: Path,
) -> tuple[
    list[VisualRelativeSample],
    list[VisualRelativeSample],
    list[VelocitySample],
    list[tuple[float, bool]],
]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {REPLAY_INPUT_TOPIC, TRAJECTORY_TOPIC, GNSS_VELOCITY_TOPIC, OPEN_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    types = {topic: get_message(topic_types[topic]) for topic in required}

    visual: list[VisualRelativeSample] = []
    trajectory_tau0: list[VisualRelativeSample] = []
    gnss: list[VelocitySample] = []
    online_open: list[tuple[float, bool]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in types:
            continue
        time_s = timestamp_ns * 1.0e-9
        msg = deserialize_message(serialized, types[topic])
        if topic == REPLAY_INPUT_TOPIC:
            data = [float(value) for value in msg.data]
            if len(data) != 14:
                continue
            x, y = data[3], data[4]
            if math.isfinite(x) and math.isfinite(y):
                visual.append(VisualRelativeSample(time_s, x, y))
        elif topic == TRAJECTORY_TOPIC:
            if not msg.points or len(msg.points[0].transforms) != 1:
                continue
            translation = msg.points[0].transforms[0].translation
            x, y = float(translation.x), float(translation.y)
            if math.isfinite(x) and math.isfinite(y):
                trajectory_tau0.append(VisualRelativeSample(time_s, x, y))
        elif topic == GNSS_VELOCITY_TOPIC:
            # Simulator topic is world ENU: x=East, y=North. Precision control is local NED.
            east = float(msg.twist.linear.x)
            north = float(msg.twist.linear.y)
            if math.isfinite(north) and math.isfinite(east):
                gnss.append(VelocitySample(time_s, north, east))
        else:
            online_open.append((time_s, bool(msg.data)))
    return visual, trajectory_tau0, gnss, online_open


def latest_open(samples: Sequence[tuple[float, bool]], time_s: float) -> bool:
    if not samples:
        return False
    times = [sample[0] for sample in samples]
    index = bisect.bisect_right(times, time_s) - 1
    return bool(samples[index][1]) if index >= 0 else False


def evaluate_variant(
    name: str,
    control_times: Sequence[float],
    position_samples: Sequence[VisualRelativeSample],
    gnss: Sequence[VelocitySample],
    uav: Sequence[tuple[float, float, float, float, float]],
    online_open: Sequence[tuple[float, bool]],
    deck_truth: Sequence[Any],
    uav_truth: Sequence[Any],
    extrapolate_gnss: bool = False,
    quadratic_gnss: bool = False,
) -> dict[str, Any]:
    guard_start: float | None = None
    previous_time: float | None = None
    guard_open = False
    previous_authorized = False
    transitions: list[dict[str, Any]] = []
    maximum_guard_dwell = 0.0
    valid_samples = 0
    safe_samples = 0
    visual_ages: list[float] = []
    gnss_ages: list[float] = []
    uav_ages: list[float] = []
    errors: list[float] = []
    speeds: list[float] = []

    for time_s in control_times:
        visual_sample = latest_causal(position_samples, time_s)
        gnss_sample = latest_causal(gnss, time_s)
        gnss_extrapolated = extrapolated_gnss_velocity(gnss, time_s) if extrapolate_gnss else None
        gnss_quadratic = quadratic_gnss_velocity(gnss, time_s) if quadratic_gnss else None
        uav_velocity = latest_uav_velocity(uav, time_s)
        valid = visual_sample is not None and gnss_sample is not None and uav_velocity is not None
        if valid:
            visual_age = time_s - visual_sample.receipt_time_s
            if quadratic_gnss and gnss_quadratic is not None:
                gnss_vx, gnss_vy, gnss_age = gnss_quadratic
            elif extrapolate_gnss and gnss_extrapolated is not None:
                gnss_vx, gnss_vy, gnss_age = gnss_extrapolated
            else:
                gnss_vx, gnss_vy = gnss_sample.x, gnss_sample.y
                gnss_age = time_s - gnss_sample.receipt_time_s
            uav_vx, uav_vy, uav_age = uav_velocity
            valid = (
                0.0 <= visual_age <= MAX_VISUAL_AGE_S
                and 0.0 <= gnss_age <= MAX_GNSS_AGE_S
                and 0.0 <= uav_age <= MAX_UAV_VELOCITY_AGE_S
            )
        if valid:
            rel_speed = math.hypot(gnss_vx - uav_vx, gnss_vy - uav_vy)
            raw_error = math.hypot(visual_sample.x, visual_sample.y)
            horizontal_error = (
                raw_error + visual_age * rel_speed
                if name == "age_envelope"
                else raw_error
            )
            safe = (
                horizontal_error <= ENTER_HORIZONTAL_ERROR_M
                and rel_speed <= ENTER_RELATIVE_SPEED_MPS
            )
            valid_samples += 1
            safe_samples += int(safe)
            visual_ages.append(visual_age)
            gnss_ages.append(gnss_age)
            uav_ages.append(uav_age)
            errors.append(horizontal_error)
            speeds.append(rel_speed)
        else:
            safe = False

        if safe:
            if (
                guard_start is None
                or previous_time is None
                or time_s - previous_time > MAX_CONTINUITY_GAP_S
            ):
                guard_start = time_s
            dwell = time_s - guard_start
            maximum_guard_dwell = max(maximum_guard_dwell, dwell)
            guard_open = dwell >= REQUIRED_DWELL_S - 1.0e-9
            previous_time = time_s
        else:
            guard_start = None
            previous_time = None
            guard_open = False

        authorized = guard_open and latest_open(online_open, time_s)
        if authorized and not previous_authorized:
            history = make_truth_history(deck_truth, uav_truth, time_s)
            truth_passed, metrics = truth_history_passes(history)
            transitions.append({
                "open_time_s": time_s,
                "truth_dwell_passed": truth_passed,
                **metrics,
            })
        previous_authorized = authorized

    def p95(values: Sequence[float]) -> float | None:
        if not values:
            return None
        ordered = sorted(values)
        index = int(round(0.95 * (len(ordered) - 1)))
        return float(ordered[index])

    false_opens = sum(not bool(item["truth_dwell_passed"]) for item in transitions)
    return {
        "variant": name,
        "control_sample_count": len(control_times),
        "valid_sample_count": valid_samples,
        "valid_fraction": valid_samples / len(control_times) if control_times else None,
        "safe_sample_fraction": safe_samples / valid_samples if valid_samples else None,
        "maximum_guard_dwell_s": maximum_guard_dwell,
        "authorized_open_transition_count": len(transitions),
        "false_open_transition_count": false_opens,
        "all_authorized_opens_truth_valid": false_opens == 0,
        "has_truth_valid_open": any(bool(item["truth_dwell_passed"]) for item in transitions),
        "visual_age_p95_s": p95(visual_ages),
        "gnss_age_p95_s": p95(gnss_ages),
        "uav_velocity_age_p95_s": p95(uav_ages),
        "candidate_horizontal_error_p95_m": p95(errors),
        "candidate_relative_speed_p95_mps": p95(speeds),
        "transitions": transitions,
    }


def evaluate_episode(bag: Path) -> dict[str, Any]:
    _, uav, states = load_episode(bag)
    deck_truth, uav_truth = load_physical_truth(bag)
    visual, trajectory_tau0, gnss, online_open = load_candidate_topics(bag)
    # Use the recorded Window output cadence as the candidate guard update cadence.
    control_times = [
        time_s for time_s, _ in online_open if latest_state(states, time_s) == WAIT_STATE
    ]
    return {
        "bag": str(bag),
        "raw": evaluate_variant(
            "raw", control_times, visual, gnss, uav, online_open, deck_truth, uav_truth
        ),
        "age_envelope": evaluate_variant(
            "age_envelope", control_times, visual, gnss, uav, online_open, deck_truth, uav_truth
        ),
        "trajectory_tau0": evaluate_variant(
            "trajectory_tau0", control_times, trajectory_tau0, gnss, uav, online_open, deck_truth, uav_truth
        ),
        "trajectory_tau0_gnss_cv": evaluate_variant(
            "trajectory_tau0_gnss_cv", control_times, trajectory_tau0, gnss, uav,
            online_open, deck_truth, uav_truth, extrapolate_gnss=True
        ),
        "trajectory_tau0_gnss_quadratic": evaluate_variant(
            "trajectory_tau0_gnss_quadratic", control_times, trajectory_tau0, gnss, uav,
            online_open, deck_truth, uav_truth, quadratic_gnss=True
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline physical Gazebo deck+UAV scoring only",
        "architecture": "existing Reactive Landing Window AND supplemental frame-invariant guard",
        "frozen_thresholds": {
            "horizontal_error_m": ENTER_HORIZONTAL_ERROR_M,
            "horizontal_relative_speed_mps": ENTER_RELATIVE_SPEED_MPS,
            "required_dwell_s": REQUIRED_DWELL_S,
            "visual_freshness_s": MAX_VISUAL_AGE_S,
            "gnss_freshness_s": MAX_GNSS_AGE_S,
            "uav_velocity_freshness_s": MAX_UAV_VELOCITY_AGE_S,
        },
        "episodes": episodes,
        "aggregate": {},
    }
    for variant in (
        "raw", "age_envelope", "trajectory_tau0", "trajectory_tau0_gnss_cv",
        "trajectory_tau0_gnss_quadratic",
    ):
        items = [episode[variant] for episode in episodes]
        result["aggregate"][variant] = {
            "all_false_open_gates_passed": all(
                bool(item["all_authorized_opens_truth_valid"]) for item in items
            ),
            "episodes_with_truth_valid_open": sum(
                bool(item["has_truth_valid_open"]) for item in items
            ),
            "authorized_open_transition_count": sum(
                int(item["authorized_open_transition_count"]) for item in items
            ),
            "false_open_transition_count": sum(
                int(item["false_open_transition_count"]) for item in items
            ),
            "minimum_valid_fraction": min(
                float(item["valid_fraction"]) for item in items if item["valid_fraction"] is not None
            ),
            "minimum_maximum_guard_dwell_s": min(
                float(item["maximum_guard_dwell_s"]) for item in items
            ),
        }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
