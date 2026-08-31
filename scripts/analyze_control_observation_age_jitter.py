#!/usr/bin/env python3
"""Diagnose whether control/vision phase jitter drives dynamic readiness breaks.

Uses PredictionInformedReference decision prediction_age as the online observation-age
proxy. Ground Truth is offline diagnostic only. No control or threshold changes.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path
from typing import Any, Sequence

from analyze_prediction_informed_reference_lag import (
    WAIT_STATE,
    interpolate_deck,
    latest_state,
    load_episode,
    percentile,
)
from analyze_readiness_break_mechanisms import interpolate_uav
from evaluate_deck_motion_shadow import load_ros_modules
from evaluate_prediction_informed_reference_shadow import DECISION_TOPIC, parse_decision

REJECT_TOPIC = "/landing/window_reject_reasons"
MAX_CONTINUITY_GAP_S = 0.15
LONG_STREAK_S = 0.20
PAIR_TOLERANCE_S = 0.035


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


def pearson(xs: Sequence[float], ys: Sequence[float]) -> float | None:
    if len(xs) != len(ys) or len(xs) < 3:
        return None
    mx = sum(xs) / len(xs)
    my = sum(ys) / len(ys)
    dx = [x - mx for x in xs]
    dy = [y - my for y in ys]
    denominator = math.sqrt(sum(x*x for x in dx) * sum(y*y for y in dy))
    if denominator <= 1e-12:
        return None
    return sum(x*y for x, y in zip(dx, dy)) / denominator


def nearest_age(samples: Sequence[tuple[float, float]], time_s: float) -> float | None:
    if not samples:
        return None
    times = [item[0] for item in samples]
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda idx: abs(times[idx] - time_s))
    return samples[best][1] if abs(times[best] - time_s) <= PAIR_TOLERANCE_S else None


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, uav, states = load_episode(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {DECISION_TOPIC, REJECT_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    ages: list[tuple[float, float]] = []
    rejects: list[tuple[float, int]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == DECISION_TOPIC:
            decision = parse_decision([float(v) for v in message.data])
            if decision.candidate_valid and math.isfinite(decision.prediction_age_s) and decision.prediction_age_s >= 0.0:
                ages.append((time_s, decision.prediction_age_s))
        else:
            rejects.append((time_s, int(message.data)))
    ages.sort()
    rejects.sort()

    all_ages: list[float] = []
    gt_speeds: list[float] = []
    gt_errors: list[float] = []
    safe_speed_ages: list[float] = []
    unsafe_speed_ages: list[float] = []
    for time_s, age in ages:
        d = interpolate_deck(deck, time_s)
        u = interpolate_uav(uav, time_s)
        if d is None or u is None:
            continue
        speed = math.hypot(d.velocity_x - u[2], d.velocity_y - u[3])
        error = math.hypot(d.position_x - u[0], d.position_y - u[1])
        all_ages.append(age)
        gt_speeds.append(speed)
        gt_errors.append(error)
        (safe_speed_ages if speed <= 0.15 else unsafe_speed_ages).append(age)

    breaker_ages: list[float] = []
    long_breaker_ages: list[float] = []
    long_speed_breaker_ages: list[float] = []
    start: float | None = None
    previous_zero: float | None = None
    for time_s, mask in rejects:
        if mask == 0:
            if start is None or previous_zero is None or time_s - previous_zero > MAX_CONTINUITY_GAP_S:
                start = time_s
            previous_zero = time_s
            continue
        age = nearest_age(ages, time_s)
        if age is not None:
            breaker_ages.append(age)
            if start is not None and previous_zero is not None and previous_zero - start >= LONG_STREAK_S:
                long_breaker_ages.append(age)
                if mask & (1 << 5):
                    long_speed_breaker_ages.append(age)
        start = None
        previous_zero = None

    # Bucket true speed by observation-age quartiles to expose a monotonic age effect if present.
    age_speed_pairs = sorted(zip(all_ages, gt_speeds))
    buckets: list[dict[str, Any]] = []
    if age_speed_pairs:
        n = len(age_speed_pairs)
        for bucket in range(4):
            lo = bucket * n // 4
            hi = (bucket + 1) * n // 4
            subset = age_speed_pairs[lo:hi]
            buckets.append({
                "quartile": bucket + 1,
                "age_s": summary([item[0] for item in subset]),
                "gt_relative_speed_mps": summary([item[1] for item in subset]),
            })

    return {
        "bag": str(bag),
        "paired_wait_sample_count": len(all_ages),
        "prediction_age_s": summary(all_ages),
        "prediction_age_when_gt_speed_safe_s": summary(safe_speed_ages),
        "prediction_age_when_gt_speed_unsafe_s": summary(unsafe_speed_ages),
        "all_breaker_prediction_age_s": summary(breaker_ages),
        "long_streak_breaker_prediction_age_s": summary(long_breaker_ages),
        "long_speed_breaker_prediction_age_s": summary(long_speed_breaker_ages),
        "pearson_prediction_age_vs_gt_relative_speed": pearson(all_ages, gt_speeds),
        "pearson_prediction_age_vs_gt_horizontal_error": pearson(all_ages, gt_errors),
        "age_quartiles": buckets,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    all_correlations = [item["pearson_prediction_age_vs_gt_relative_speed"] for item in episodes if item["pearson_prediction_age_vs_gt_relative_speed"] is not None]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline diagnostic only",
        "age_source": "PredictionInformedReference decision prediction_age_s",
        "episodes": episodes,
        "aggregate": {
            "maximum_prediction_age_p95_s": max(float(item["prediction_age_s"]["p95"]) for item in episodes),
            "maximum_prediction_age_s": max(float(item["prediction_age_s"]["max"]) for item in episodes),
            "maximum_absolute_age_vs_speed_correlation": max(abs(float(value)) for value in all_correlations) if all_correlations else None,
            "maximum_long_speed_breaker_age_mean_s": max(
                float(item["long_speed_breaker_prediction_age_s"]["mean"])
                for item in episodes if item["long_speed_breaker_prediction_age_s"]["mean"] is not None
            ),
        },
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
