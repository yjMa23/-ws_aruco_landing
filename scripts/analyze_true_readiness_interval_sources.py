#!/usr/bin/env python3
"""Diagnose online authorization signals inside the longest true dynamic-readiness interval.

Ground Truth is used offline only to locate the longest interval where the frozen physical
requirements are simultaneously true.  Within that interval, report which available online
signal would incorrectly reject the state:
- raw synchronized visual deck-uav horizontal distance,
- DeckMotionEstimator trajectory tau=0 horizontal distance,
- ideal deck GNSS velocity minus PX4 local UAV velocity.

No controller or threshold is changed.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path
from typing import Any, Sequence

from analyze_frame_invariant_dynamic_readiness_guard import (
    ENTER_HORIZONTAL_ERROR_M,
    ENTER_RELATIVE_SPEED_MPS,
    GNSS_VELOCITY_TOPIC,
    OPEN_TOPIC,
    REPLAY_INPUT_TOPIC,
    TRAJECTORY_TOPIC,
    latest_causal,
    latest_uav_velocity,
    load_candidate_topics,
)
from analyze_prediction_informed_reference_lag import WAIT_STATE, latest_state, load_episode
from dynamic_physical_truth import load_physical_truth, physical_relative_truth
from evaluate_deck_motion_shadow import load_ros_modules

MAX_GAP_S = 0.15


def percentile(values: Sequence[float], p: float) -> float | None:
    if not values:
        return None
    values = sorted(values)
    position = p * (len(values) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return float(values[lower])
    weight = position - lower
    return float(values[lower] * (1.0 - weight) + values[upper] * weight)


def summary(values: Sequence[float]) -> dict[str, Any]:
    if not values:
        return {"count": 0, "mean": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def longest_true_interval(
    times: Sequence[float], deck: Sequence[Any], uav: Sequence[Any]
) -> tuple[float, float, list[tuple[float, float, float]]]:
    best_start = best_end = 0.0
    best_rows: list[tuple[float, float, float]] = []
    current: list[tuple[float, float, float]] = []
    previous: float | None = None
    for time_s in times:
        truth = physical_relative_truth(deck, uav, time_s)
        if truth is None:
            safe = False
            gt_error = gt_speed = math.inf
        else:
            gt_error = truth.horizontal_error_m
            gt_speed = truth.relative_speed_mps
            safe = gt_error <= ENTER_HORIZONTAL_ERROR_M and gt_speed <= ENTER_RELATIVE_SPEED_MPS
        if safe:
            if previous is None or time_s - previous > MAX_GAP_S:
                current = []
            current.append((time_s, gt_error, gt_speed))
            previous = time_s
            if current[-1][0] - current[0][0] > best_end - best_start:
                best_start, best_end = current[0][0], current[-1][0]
                best_rows = list(current)
        else:
            current = []
            previous = None
    return best_start, best_end, best_rows


def evaluate_episode(bag: Path) -> dict[str, Any]:
    _, uav_online, states = load_episode(bag)
    deck, uav = load_physical_truth(bag)
    visual, trajectory, gnss, online_open = load_candidate_topics(bag)
    times = [time_s for time_s, _ in online_open if latest_state(states, time_s) == WAIT_STATE]
    start, end, rows = longest_true_interval(times, deck, uav)

    raw_errors: list[float] = []
    tau0_errors: list[float] = []
    raw_vector_errors_x: list[float] = []
    raw_vector_errors_y: list[float] = []
    tau0_vector_errors_x: list[float] = []
    tau0_vector_errors_y: list[float] = []
    gnss_speeds: list[float] = []
    visual_ages: list[float] = []
    trajectory_ages: list[float] = []
    gnss_ages: list[float] = []
    raw_reject = tau0_reject = speed_reject = 0

    for time_s, _, _ in rows:
        truth = physical_relative_truth(deck, uav, time_s)
        truth_x = truth.relative_north_m if truth is not None else None
        truth_y = truth.relative_east_m if truth is not None else None
        raw = latest_causal(visual, time_s)
        tau0 = latest_causal(trajectory, time_s)
        gps = latest_causal(gnss, time_s)
        uav_velocity = latest_uav_velocity(uav_online, time_s)
        if raw is not None:
            value = math.hypot(raw.x, raw.y)
            raw_errors.append(value)
            raw_reject += int(value > ENTER_HORIZONTAL_ERROR_M)
            visual_ages.append(time_s - raw.receipt_time_s)
            if truth_x is not None and truth_y is not None:
                raw_vector_errors_x.append(raw.x - truth_x)
                raw_vector_errors_y.append(raw.y - truth_y)
        if tau0 is not None:
            value = math.hypot(tau0.x, tau0.y)
            tau0_errors.append(value)
            tau0_reject += int(value > ENTER_HORIZONTAL_ERROR_M)
            trajectory_ages.append(time_s - tau0.receipt_time_s)
            if truth_x is not None and truth_y is not None:
                tau0_vector_errors_x.append(tau0.x - truth_x)
                tau0_vector_errors_y.append(tau0.y - truth_y)
        if gps is not None and uav_velocity is not None:
            vx, vy, _ = uav_velocity
            value = math.hypot(gps.x - vx, gps.y - vy)
            gnss_speeds.append(value)
            speed_reject += int(value > ENTER_RELATIVE_SPEED_MPS)
            gnss_ages.append(time_s - gps.receipt_time_s)

    sample_count = len(rows)
    return {
        "bag": str(bag),
        "longest_gt_joint_safe_interval": {
            "start_s": start,
            "end_s": end,
            "duration_s": end - start,
            "sample_count": sample_count,
            "gt_horizontal_error_m": summary([row[1] for row in rows]),
            "gt_relative_speed_mps": summary([row[2] for row in rows]),
        },
        "raw_visual_horizontal_error_m": summary(raw_errors),
        "raw_visual_reject_fraction_inside_true_interval": raw_reject / sample_count if sample_count else None,
        "raw_visual_vector_bias_ned_m": {
            "north_mean": sum(raw_vector_errors_x) / len(raw_vector_errors_x) if raw_vector_errors_x else None,
            "east_mean": sum(raw_vector_errors_y) / len(raw_vector_errors_y) if raw_vector_errors_y else None,
            "north_p95_abs": percentile([abs(value) for value in raw_vector_errors_x], 0.95),
            "east_p95_abs": percentile([abs(value) for value in raw_vector_errors_y], 0.95),
        },
        "trajectory_tau0_horizontal_error_m": summary(tau0_errors),
        "trajectory_tau0_reject_fraction_inside_true_interval": tau0_reject / sample_count if sample_count else None,
        "trajectory_tau0_vector_bias_ned_m": {
            "north_mean": sum(tau0_vector_errors_x) / len(tau0_vector_errors_x) if tau0_vector_errors_x else None,
            "east_mean": sum(tau0_vector_errors_y) / len(tau0_vector_errors_y) if tau0_vector_errors_y else None,
            "north_p95_abs": percentile([abs(value) for value in tau0_vector_errors_x], 0.95),
            "east_p95_abs": percentile([abs(value) for value in tau0_vector_errors_y], 0.95),
        },
        "gnss_relative_speed_mps": summary(gnss_speeds),
        "gnss_speed_reject_fraction_inside_true_interval": speed_reject / sample_count if sample_count else None,
        "visual_age_s": summary(visual_ages),
        "trajectory_age_s": summary(trajectory_ages),
        "gnss_age_s": summary(gnss_ages),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    print(json.dumps({
        "schema_version": 1,
        "ground_truth_usage": "offline physical Gazebo deck+UAV interval selection only",
        "episodes": episodes,
    }, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
