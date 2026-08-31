#!/usr/bin/env python3
"""Offline Ground-Truth authorization gate for dynamic Reactive Landing Window opens.

This evaluator is deliberately stricter than an online-estimator consistency check.
For every false->true `/landing/window_open` transition during WAIT_LANDING_WINDOW,
it asks whether the preceding frozen 1.0 s dwell was physically true in simulation:
  horizontal deck-relative position error <= 0.15 m
  horizontal deck-relative speed <= 0.15 m/s

Ground Truth is offline-only and never enters the controller. A run with no online
open transitions passes the *false-open* gate but does not prove landing readiness.
This gate is intended as a mandatory prerequisite before dynamic descent can ever be
authorized from SITL evidence.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state, load_episode
from dynamic_physical_truth import load_physical_truth, physical_relative_truth
from evaluate_deck_motion_shadow import load_ros_modules

OPEN_TOPIC = "/landing/window_open"
ENTER_HORIZONTAL_ERROR_M = 0.15
ENTER_RELATIVE_SPEED_MPS = 0.15
REQUIRED_DWELL_S = 1.0
TRUTH_SAMPLE_PERIOD_S = 0.05
MIN_HISTORY_SPAN_S = 0.95


@dataclass(frozen=True)
class TruthSample:
    time_s: float
    horizontal_error_m: float
    relative_speed_mps: float


def truth_history_passes(samples: Sequence[TruthSample]) -> tuple[bool, dict[str, Any]]:
    if not samples:
        return False, {
            "sample_count": 0,
            "history_span_s": 0.0,
            "max_horizontal_error_m": None,
            "max_relative_speed_mps": None,
            "failure": "missing_truth_history",
        }
    span = samples[-1].time_s - samples[0].time_s
    max_error = max(sample.horizontal_error_m for sample in samples)
    max_speed = max(sample.relative_speed_mps for sample in samples)
    finite = all(
        math.isfinite(sample.time_s)
        and math.isfinite(sample.horizontal_error_m)
        and math.isfinite(sample.relative_speed_mps)
        for sample in samples
    )
    passes = (
        finite
        and span >= MIN_HISTORY_SPAN_S
        and max_error <= ENTER_HORIZONTAL_ERROR_M
        and max_speed <= ENTER_RELATIVE_SPEED_MPS
    )
    failure = None
    if not finite:
        failure = "nonfinite_truth"
    elif span < MIN_HISTORY_SPAN_S:
        failure = "insufficient_truth_history"
    elif max_error > ENTER_HORIZONTAL_ERROR_M:
        failure = "gt_horizontal_error_exceeded"
    elif max_speed > ENTER_RELATIVE_SPEED_MPS:
        failure = "gt_relative_speed_exceeded"
    return passes, {
        "sample_count": len(samples),
        "history_span_s": span,
        "max_horizontal_error_m": max_error,
        "max_relative_speed_mps": max_speed,
        "failure": failure,
    }


def make_truth_history(deck: Sequence[Any], uav: Sequence[Any], open_time_s: float) -> list[TruthSample]:
    count = int(round(REQUIRED_DWELL_S / TRUTH_SAMPLE_PERIOD_S))
    history: list[TruthSample] = []
    for index in range(count + 1):
        time_s = open_time_s - REQUIRED_DWELL_S + index * TRUTH_SAMPLE_PERIOD_S
        truth = physical_relative_truth(deck, uav, time_s)
        if truth is None:
            continue
        history.append(
            TruthSample(time_s, truth.horizontal_error_m, truth.relative_speed_mps)
        )
    return history


def evaluate_episode(bag: Path) -> dict[str, Any]:
    _, _, states = load_episode(bag)
    deck, uav = load_physical_truth(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="sqlite3"), ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if OPEN_TOPIC not in topic_types:
        raise RuntimeError(f"{bag}: missing {OPEN_TOPIC}")
    message_type = get_message(topic_types[OPEN_TOPIC])

    transitions: list[float] = []
    previous_open = False
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != OPEN_TOPIC:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            previous_open = False
            continue
        msg = deserialize_message(serialized, message_type)
        is_open = bool(msg.data)
        if is_open and not previous_open:
            transitions.append(time_s)
        previous_open = is_open

    evaluated = []
    false_open_count = 0
    for time_s in transitions:
        history = make_truth_history(deck, uav, time_s)
        passes, metrics = truth_history_passes(history)
        if not passes:
            false_open_count += 1
        evaluated.append({"open_time_s": time_s, "truth_dwell_passed": passes, **metrics})

    return {
        "bag": str(bag),
        "online_open_transition_count": len(transitions),
        "false_open_transition_count": false_open_count,
        "false_open_gate_passed": false_open_count == 0,
        "note": "zero online opens passes false-open safety only; it is not readiness evidence",
        "transitions": evaluated,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline physical Gazebo deck+UAV authorization evidence only",
        "uav_truth_semantics": "UAV Gazebo pose; velocity from centered finite difference in header/simulation time; PX4 local position is excluded",
        "frozen_truth_requirements": {
            "required_dwell_s": REQUIRED_DWELL_S,
            "horizontal_error_m": ENTER_HORIZONTAL_ERROR_M,
            "relative_speed_mps": ENTER_RELATIVE_SPEED_MPS,
            "truth_sample_period_s": TRUTH_SAMPLE_PERIOD_S,
        },
        "episodes": episodes,
        "aggregate": {
            "online_open_transition_count": sum(int(ep["online_open_transition_count"]) for ep in episodes),
            "false_open_transition_count": sum(int(ep["false_open_transition_count"]) for ep in episodes),
            "all_false_open_gates_passed": all(bool(ep["false_open_gate_passed"]) for ep in episodes),
        },
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["aggregate"]["all_false_open_gates_passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
