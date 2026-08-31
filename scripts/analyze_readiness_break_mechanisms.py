#!/usr/bin/env python3
"""Diagnose why dynamic Landing Window readiness streaks terminate.

Ground Truth is used offline only. This diagnostic does not alter online thresholds,
state-machine logic, estimator behavior, or controller output. It analyzes the
frozen enter-threshold regime while the Reactive Landing Window remains closed.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from collections import Counter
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

REJECT_TOPIC = "/landing/window_reject_reasons"
MPC_CONTROL_TOPIC = "/landing/relative_mpc/first_control"
MPC_STATE_TOPIC = "/landing/relative_mpc/current_state"
ESTIMATED_ACCEL_TOPIC = "/landing/estimated_deck_acceleration"
MAX_CONTINUITY_GAP_S = 0.15
PAIR_TOLERANCE_S = 0.035
GT_ACCEL_HALF_WINDOW_S = 0.05

REASONS = {
    1 << 0: "visual_unavailable",
    1 << 1: "visual_too_old",
    1 << 2: "estimate_invalid",
    1 << 3: "prediction_invalid",
    1 << 4: "horizontal_error",
    1 << 5: "relative_speed",
    1 << 6: "deck_tilt",
    1 << 7: "relative_height",
    1 << 8: "invalid_time",
}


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
    rvx: float
    rvy: float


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
        before[index] + ratio * (after[index] - before[index]) for index in range(1, 5)
    )  # type: ignore[return-value]


def nearest(samples: Sequence[Any], times: Sequence[float], time_s: float) -> Any | None:
    if not samples:
        return None
    index = bisect.bisect_left(times, time_s)
    candidates: list[int] = []
    if index < len(samples):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda idx: abs(times[idx] - time_s))
    if abs(times[best] - time_s) > PAIR_TOLERANCE_S:
        return None
    return samples[best]


def decode(mask: int) -> list[str]:
    return [name for bit, name in REASONS.items() if mask & bit]


def gt_deck_acceleration(deck: Sequence[Any], time_s: float) -> tuple[float, float] | None:
    before = interpolate_deck(deck, time_s - GT_ACCEL_HALF_WINDOW_S)
    after = interpolate_deck(deck, time_s + GT_ACCEL_HALF_WINDOW_S)
    if before is None or after is None:
        return None
    span = 2.0 * GT_ACCEL_HALF_WINDOW_S
    return (
        (after.velocity_x - before.velocity_x) / span,
        (after.velocity_y - before.velocity_y) / span,
    )


def evaluate_episode(bag: Path) -> dict[str, Any]:
    deck, uav, states = load_episode(bag)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {REJECT_TOPIC, MPC_CONTROL_TOPIC, MPC_STATE_TOPIC, ESTIMATED_ACCEL_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing required topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    rejects: list[tuple[float, int]] = []
    controls: list[TimedVector2] = []
    mpc_states: list[TimedMpcState] = []
    estimated_accels: list[TimedVector2] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        time_s = timestamp_ns * 1.0e-9
        if latest_state(states, time_s) != WAIT_STATE:
            continue
        msg = deserialize_message(serialized, message_types[topic])
        if topic == REJECT_TOPIC:
            rejects.append((time_s, int(msg.data)))
        elif topic == MPC_CONTROL_TOPIC:
            x = float(msg.vector.x)
            y = float(msg.vector.y)
            if math.isfinite(x) and math.isfinite(y):
                controls.append(TimedVector2(time_s, x, y))
        elif topic == ESTIMATED_ACCEL_TOPIC:
            x = float(msg.twist.linear.x)
            y = float(msg.twist.linear.y)
            if math.isfinite(x) and math.isfinite(y):
                estimated_accels.append(TimedVector2(time_s, x, y))
        else:
            values = (
                float(msg.pose.pose.position.x),
                float(msg.pose.pose.position.y),
                float(msg.twist.twist.linear.x),
                float(msg.twist.twist.linear.y),
            )
            if all(math.isfinite(value) for value in values):
                mpc_states.append(TimedMpcState(time_s, *values))

    rejects.sort()
    controls.sort(key=lambda sample: sample.time_s)
    mpc_states.sort(key=lambda sample: sample.time_s)
    estimated_accels.sort(key=lambda sample: sample.time_s)
    control_times = [sample.time_s for sample in controls]
    mpc_times = [sample.time_s for sample in mpc_states]
    estimated_accel_times = [sample.time_s for sample in estimated_accels]

    all_wait_gt_accel_norms: list[float] = []
    all_wait_est_accel_errors: list[float] = []
    for time_s, _ in rejects:
        gt_acc = gt_deck_acceleration(deck, time_s)
        if gt_acc is None:
            continue
        all_wait_gt_accel_norms.append(math.hypot(*gt_acc))
        est_acc = nearest(estimated_accels, estimated_accel_times, time_s)
        if est_acc is not None:
            all_wait_est_accel_errors.append(math.hypot(est_acc.x - gt_acc[0], est_acc.y - gt_acc[1]))

    streaks: list[dict[str, Any]] = []
    start_index: int | None = None
    previous_zero_time: float | None = None
    for index, (time_s, mask) in enumerate(rejects):
        if mask == 0:
            if (
                start_index is None
                or previous_zero_time is None
                or time_s - previous_zero_time > MAX_CONTINUITY_GAP_S
            ):
                start_index = index
            previous_zero_time = time_s
            continue
        if start_index is None or previous_zero_time is None:
            continue
        start_time = rejects[start_index][0]
        duration = previous_zero_time - start_time
        breaker_time = time_s
        breaker_mask = mask

        deck_truth = interpolate_deck(deck, breaker_time)
        uav_truth = interpolate_uav(uav, breaker_time)
        accel = gt_deck_acceleration(deck, breaker_time)
        control = nearest(controls, control_times, breaker_time)
        mpc_state = nearest(mpc_states, mpc_times, breaker_time)
        est_acc = nearest(estimated_accels, estimated_accel_times, breaker_time)

        record: dict[str, Any] = {
            "start_time_s": start_time,
            "end_time_s": previous_zero_time,
            "duration_s": duration,
            "breaker_time_s": breaker_time,
            "breaker_mask": breaker_mask,
            "breaker_reasons": decode(breaker_mask),
        }
        if deck_truth is not None and uav_truth is not None:
            gt_ex = deck_truth.position_x - uav_truth[0]
            gt_ey = deck_truth.position_y - uav_truth[1]
            gt_rvx = deck_truth.velocity_x - uav_truth[2]
            gt_rvy = deck_truth.velocity_y - uav_truth[3]
            record.update({
                "gt_horizontal_error_m": math.hypot(gt_ex, gt_ey),
                "gt_relative_speed_mps": math.hypot(gt_rvx, gt_rvy),
                "gt_deck_speed_mps": math.hypot(deck_truth.velocity_x, deck_truth.velocity_y),
            })
            if control is not None:
                speed = math.hypot(gt_rvx, gt_rvy)
                if speed > 1.0e-9:
                    record["mpc_control_along_gt_relative_velocity_mps2"] = (
                        control.x * gt_rvx + control.y * gt_rvy
                    ) / speed
                record["mpc_control_norm_mps2"] = math.hypot(control.x, control.y)
        if accel is not None:
            record["gt_deck_acceleration_mps2"] = math.hypot(*accel)
            if est_acc is not None:
                record["estimated_deck_acceleration_mps2"] = math.hypot(est_acc.x, est_acc.y)
                record["deck_acceleration_estimation_error_mps2"] = math.hypot(
                    est_acc.x - accel[0], est_acc.y - accel[1]
                )
                gt_norm = math.hypot(*accel)
                est_norm = math.hypot(est_acc.x, est_acc.y)
                if gt_norm > 1.0e-9 and est_norm > 1.0e-9:
                    record["deck_acceleration_direction_cosine"] = (
                        est_acc.x * accel[0] + est_acc.y * accel[1]
                    ) / (gt_norm * est_norm)
        if mpc_state is not None:
            record["estimated_horizontal_error_m"] = math.hypot(mpc_state.ex, mpc_state.ey)
            record["estimated_relative_speed_mps"] = math.hypot(mpc_state.rvx, mpc_state.rvy)
        streaks.append(record)
        start_index = None
        previous_zero_time = None

    # A trailing zero-mask streak is not a terminated streak and is intentionally excluded.
    long_streaks = [item for item in streaks if float(item["duration_s"]) >= 0.20]
    very_long = [item for item in streaks if float(item["duration_s"]) >= 0.40]

    def reason_counts(items: Sequence[dict[str, Any]]) -> dict[str, int]:
        counter: Counter[str] = Counter()
        for item in items:
            for reason in item["breaker_reasons"]:
                counter[reason] += 1
        return dict(counter.most_common())

    def metric(items: Sequence[dict[str, Any]], key: str) -> dict[str, float | int | None]:
        return summary([
            float(item[key]) for item in items
            if key in item and math.isfinite(float(item[key]))
        ])

    return {
        "bag": str(bag),
        "timing_basis": "rosbag receipt time; Ground Truth offline only",
        "terminated_zero_mask_streak_count": len(streaks),
        "streak_duration_s": metric(streaks, "duration_s"),
        "long_streak_count_ge_0p20s": len(long_streaks),
        "very_long_streak_count_ge_0p40s": len(very_long),
        "breaker_reason_counts_all": reason_counts(streaks),
        "breaker_reason_counts_ge_0p20s": reason_counts(long_streaks),
        "breaker_reason_counts_ge_0p40s": reason_counts(very_long),
        "overall_wait_gt_deck_acceleration_mps2": summary(all_wait_gt_accel_norms),
        "overall_wait_deck_acceleration_estimation_error_mps2": summary(all_wait_est_accel_errors),
        "long_streak_break_gt_relative_speed_mps": metric(long_streaks, "gt_relative_speed_mps"),
        "long_streak_break_gt_horizontal_error_m": metric(long_streaks, "gt_horizontal_error_m"),
        "long_streak_break_gt_deck_acceleration_mps2": metric(long_streaks, "gt_deck_acceleration_mps2"),
        "long_streak_break_deck_acceleration_estimation_error_mps2": metric(
            long_streaks, "deck_acceleration_estimation_error_mps2"
        ),
        "long_streak_break_deck_acceleration_direction_cosine": metric(
            long_streaks, "deck_acceleration_direction_cosine"
        ),
        "long_streak_break_gt_deck_speed_mps": metric(long_streaks, "gt_deck_speed_mps"),
        "long_streak_break_estimated_relative_speed_mps": metric(long_streaks, "estimated_relative_speed_mps"),
        "long_streak_break_estimated_horizontal_error_m": metric(long_streaks, "estimated_horizontal_error_m"),
        "long_streak_break_mpc_control_norm_mps2": metric(long_streaks, "mpc_control_norm_mps2"),
        "long_streak_break_mpc_control_along_gt_relative_velocity_mps2": metric(
            long_streaks, "mpc_control_along_gt_relative_velocity_mps2"
        ),
        "long_streak_breaks": long_streaks,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]

    aggregate_reasons: Counter[str] = Counter()
    aggregate_very_long: Counter[str] = Counter()
    for episode in episodes:
        aggregate_reasons.update(episode["breaker_reason_counts_ge_0p20s"])
        aggregate_very_long.update(episode["breaker_reason_counts_ge_0p40s"])

    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline diagnostic only",
        "zero_mask_definition": "all frozen Reactive Landing Window conditions currently satisfied",
        "long_streak_threshold_s": 0.20,
        "very_long_streak_threshold_s": 0.40,
        "episodes": episodes,
        "aggregate": {
            "long_streak_break_reason_counts": dict(aggregate_reasons.most_common()),
            "very_long_streak_break_reason_counts": dict(aggregate_very_long.most_common()),
            "episodes_with_ge_0p40s_streak": sum(
                int(ep["very_long_streak_count_ge_0p40s"]) > 0 for ep in episodes
            ),
        },
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
