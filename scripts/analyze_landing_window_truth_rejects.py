#!/usr/bin/env python3
"""Separate true dynamic-readiness failures from estimator-driven Landing Window rejects.

Ground Truth is used offline only. This script never changes online thresholds or control.
The formal dynamic bags never opened the Reactive Landing Window, so the frozen enter
thresholds (0.15 m horizontal error and 0.15 m/s horizontal relative speed) apply to
all counterfactual samples.

Counterfactuals:
1. Replace only the online RelativeSpeed reject bit with the GT criterion.
2. Replace both RelativeSpeed and HorizontalError bits with GT criteria.
All other online reject bits are preserved exactly.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    latest_state,
    load_episode,
)
from dynamic_physical_truth import load_physical_truth, physical_relative_truth
from evaluate_deck_motion_shadow import load_ros_modules

REJECT_TOPIC = "/landing/window_reject_reasons"
DURATION_TOPIC = "/landing/window_satisfied_duration"
OPEN_TOPIC = "/landing/window_open"
HORIZONTAL_ERROR_BIT = 1 << 4
RELATIVE_SPEED_BIT = 1 << 5
ENTER_HORIZONTAL_ERROR_M = 0.15
ENTER_RELATIVE_SPEED_MPS = 0.15
MAX_CONTINUITY_GAP_S = 0.15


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
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def longest_zero_mask_duration(samples: Sequence[tuple[float, int]]) -> float:
    start: float | None = None
    previous_time: float | None = None
    maximum = 0.0
    for time_s, mask in samples:
        if mask == 0:
            if (
                start is None
                or previous_time is None
                or time_s - previous_time > MAX_CONTINUITY_GAP_S
            ):
                start = time_s
            maximum = max(maximum, time_s - start)
            previous_time = time_s
        else:
            start = None
            previous_time = None
    return maximum


def fraction(count: int, total: int) -> float | None:
    return count / total if total else None


def classification_metrics(tp: int, fp: int, fn: int, tn: int) -> dict[str, Any]:
    total = tp + fp + fn + tn
    online_reject = tp + fp
    gt_unsafe = tp + fn
    return {
        "sample_count": total,
        "true_reject_gt_unsafe": tp,
        "false_reject_gt_safe": fp,
        "false_safe_gt_unsafe": fn,
        "true_safe_gt_safe": tn,
        "false_reject_fraction_of_online_rejects": fraction(fp, online_reject),
        "false_safe_fraction_of_gt_unsafe": fraction(fn, gt_unsafe),
        "gt_safe_fraction": fraction(fp + tn, total),
    }


def evaluate_episode(bag_path: Path) -> dict[str, Any]:
    _, _, states = load_episode(bag_path)
    deck, uav = load_physical_truth(bag_path)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {REJECT_TOPIC, DURATION_TOPIC, OPEN_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    reject_samples: list[tuple[float, int]] = []
    online_duration_max = 0.0
    online_open_count = 0
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == REJECT_TOPIC:
            reject_samples.append((time_s, int(message.data)))
        elif topic == DURATION_TOPIC:
            value = float(message.data)
            if math.isfinite(value):
                online_duration_max = max(online_duration_max, value)
        elif bool(message.data):
            online_open_count += 1

    online_masks: list[tuple[float, int]] = []
    speed_truth_masks: list[tuple[float, int]] = []
    speed_and_error_truth_masks: list[tuple[float, int]] = []
    gt_relative_speeds: list[float] = []
    gt_horizontal_errors: list[float] = []
    speed_tp = speed_fp = speed_fn = speed_tn = 0
    error_tp = error_fp = error_fn = error_tn = 0
    paired = 0

    for time_s, online_mask in reject_samples:
        truth = physical_relative_truth(deck, uav, time_s)
        if truth is None:
            continue
        gt_error = truth.horizontal_error_m
        gt_speed = truth.relative_speed_mps
        gt_horizontal_errors.append(gt_error)
        gt_relative_speeds.append(gt_speed)
        paired += 1

        online_speed_reject = bool(online_mask & RELATIVE_SPEED_BIT)
        gt_speed_unsafe = gt_speed > ENTER_RELATIVE_SPEED_MPS
        if online_speed_reject and gt_speed_unsafe:
            speed_tp += 1
        elif online_speed_reject and not gt_speed_unsafe:
            speed_fp += 1
        elif not online_speed_reject and gt_speed_unsafe:
            speed_fn += 1
        else:
            speed_tn += 1

        online_error_reject = bool(online_mask & HORIZONTAL_ERROR_BIT)
        gt_error_unsafe = gt_error > ENTER_HORIZONTAL_ERROR_M
        if online_error_reject and gt_error_unsafe:
            error_tp += 1
        elif online_error_reject and not gt_error_unsafe:
            error_fp += 1
        elif not online_error_reject and gt_error_unsafe:
            error_fn += 1
        else:
            error_tn += 1

        speed_mask = online_mask & ~RELATIVE_SPEED_BIT
        if gt_speed_unsafe:
            speed_mask |= RELATIVE_SPEED_BIT

        speed_error_mask = speed_mask & ~HORIZONTAL_ERROR_BIT
        if gt_error_unsafe:
            speed_error_mask |= HORIZONTAL_ERROR_BIT

        online_masks.append((time_s, online_mask))
        speed_truth_masks.append((time_s, speed_mask))
        speed_and_error_truth_masks.append((time_s, speed_error_mask))

    if paired == 0:
        raise RuntimeError("no WAIT_LANDING_WINDOW reject samples paired to GT/UAV")

    return {
        "bag": str(bag_path),
        "timing_basis": "rosbag receipt-time alignment; UAV velocity differentiated in Gazebo header/simulation time; Ground Truth offline only",
        "paired_wait_samples": paired,
        "online_window_open_message_count": online_open_count,
        "online_max_satisfied_duration_s": online_duration_max,
        "online_zero_reject_mask_max_duration_s_recomputed": longest_zero_mask_duration(online_masks),
        "gt_horizontal_relative_speed_mps": summary(gt_relative_speeds),
        "gt_horizontal_error_m": summary(gt_horizontal_errors),
        "relative_speed_bit_vs_gt": classification_metrics(
            speed_tp, speed_fp, speed_fn, speed_tn
        ),
        "horizontal_error_bit_vs_gt": classification_metrics(
            error_tp, error_fp, error_fn, error_tn
        ),
        "counterfactual_gt_speed_only_max_satisfied_duration_s":
            longest_zero_mask_duration(speed_truth_masks),
        "counterfactual_gt_speed_and_error_max_satisfied_duration_s":
            longest_zero_mask_duration(speed_and_error_truth_masks),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    episodes = [evaluate_episode(path) for path in args.bags]
    speed_false_rejects = sum(
        int(item["relative_speed_bit_vs_gt"]["false_reject_gt_safe"])
        for item in episodes
    )
    speed_online_rejects = sum(
        int(item["relative_speed_bit_vs_gt"]["true_reject_gt_unsafe"])
        + int(item["relative_speed_bit_vs_gt"]["false_reject_gt_safe"])
        for item in episodes
    )
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline physical Gazebo deck+UAV diagnostic only",
        "uav_truth_semantics": "UAV Gazebo pose; velocity from centered finite difference in header/simulation time; PX4 local position is excluded",
        "frozen_enter_thresholds": {
            "horizontal_error_m": ENTER_HORIZONTAL_ERROR_M,
            "horizontal_relative_speed_mps": ENTER_RELATIVE_SPEED_MPS,
            "required_duration_s": 1.0,
        },
        "episodes": episodes,
        "aggregate": {
            "speed_false_reject_fraction_of_online_speed_rejects":
                fraction(speed_false_rejects, speed_online_rejects),
            "maximum_online_satisfied_duration_s": max(
                float(item["online_max_satisfied_duration_s"]) for item in episodes
            ),
            "maximum_gt_speed_only_counterfactual_duration_s": max(
                float(item["counterfactual_gt_speed_only_max_satisfied_duration_s"])
                for item in episodes
            ),
            "maximum_gt_speed_and_error_counterfactual_duration_s": max(
                float(item["counterfactual_gt_speed_and_error_max_satisfied_duration_s"])
                for item in episodes
            ),
            "episodes_reaching_1s_with_gt_speed_only": sum(
                float(item["counterfactual_gt_speed_only_max_satisfied_duration_s"])
                >= 1.0
                for item in episodes
            ),
            "episodes_reaching_1s_with_gt_speed_and_error": sum(
                float(item["counterfactual_gt_speed_and_error_max_satisfied_duration_s"])
                >= 1.0
                for item in episodes
            ),
        },
    }
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
