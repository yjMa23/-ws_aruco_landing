#!/usr/bin/env python3
"""Validate a horizon-dependent predictive-tilt guard on recorded shadow A/B bags."""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from evaluate_deck_motion_shadow import (
    TRAJECTORY_TOPIC,
    duration_seconds,
    finite,
    load_ros_modules,
    normalize_quaternion_or_none,
    stamp_seconds,
)
from evaluate_predictive_landing_window import (
    PredictiveWindowDecision,
    deck_tilt_deg,
    ground_truth_label,
    load_bag,
)

TIME_TOLERANCE_S = 1.0e-6
DEFAULT_TRUSTED_HORIZON_S = 0.70
DEFAULT_SAMPLE_PERIOD_S = 0.05
DEFAULT_PHYSICAL_TILT_LIMIT_DEG = 5.0
DEFAULT_MARGIN_START_DEG = 0.5
DEFAULT_MARGIN_END_DEG = 2.0


@dataclass(frozen=True)
class PredictedTiltPoint:
    relative_time_s: float
    tilt_deg: float


@dataclass(frozen=True)
class PredictedTiltTrajectory:
    publish_time_s: float
    points: tuple[PredictedTiltPoint, ...]


def guard_margin_deg(
    relative_time_s: float,
    trusted_horizon_s: float = DEFAULT_TRUSTED_HORIZON_S,
    margin_start_deg: float = DEFAULT_MARGIN_START_DEG,
    margin_end_deg: float = DEFAULT_MARGIN_END_DEG,
) -> float:
    values = (relative_time_s, trusted_horizon_s, margin_start_deg, margin_end_deg)
    if not finite(values) or trusted_horizon_s <= 0.0 or relative_time_s < 0.0:
        raise ValueError("invalid guard-margin inputs")
    if margin_start_deg <= 0.0 or margin_end_deg < margin_start_deg:
        raise ValueError("guard margin must be positive and nondecreasing")
    ratio = min(relative_time_s, trusted_horizon_s) / trusted_horizon_s
    return margin_start_deg + ratio * (margin_end_deg - margin_start_deg)


def frozen_margin_envelope(
    horizon_validation: dict[str, Any],
    trusted_horizon_s: float,
    margin_start_deg: float,
    margin_end_deg: float,
) -> dict[str, Any]:
    episodes = horizon_validation["statistics"]["episodes"]
    rows: list[dict[str, Any]] = []
    all_covered = True
    for horizon_key in sorted(horizon_validation["statistics"]["matrix"], key=float):
        horizon_s = float(horizon_key)
        if horizon_s > trusted_horizon_s + TIME_TOLERANCE_S:
            continue
        max_episode_p95 = max(
            float(episode[horizon_key]["normal_deg"]["p95"])
            for episode in episodes.values()
        )
        margin = guard_margin_deg(
            horizon_s, trusted_horizon_s, margin_start_deg, margin_end_deg
        )
        covered = margin + TIME_TOLERANCE_S >= max_episode_p95
        all_covered = all_covered and covered
        rows.append(
            {
                "horizon_s": horizon_s,
                "max_episode_normal_p95_deg": max_episode_p95,
                "guard_margin_deg": margin,
                "covered": covered,
            }
        )
    return {"all_frozen_samples_covered": all_covered, "samples": rows}


def trajectory_guard_safe(
    points: Sequence[PredictedTiltPoint],
    trusted_horizon_s: float,
    sample_period_s: float,
    physical_tilt_limit_deg: float,
    margin_start_deg: float,
    margin_end_deg: float,
) -> tuple[bool, float | None, float]:
    if not points:
        return False, None, 0.0
    expected_steps = int(round(trusted_horizon_s / sample_period_s))
    expected_count = expected_steps + 1
    selected = [point for point in points if point.relative_time_s <= trusted_horizon_s + TIME_TOLERANCE_S]
    if len(selected) < expected_count:
        return False, None, max((point.tilt_deg for point in selected), default=0.0)
    for index, point in enumerate(selected[:expected_count]):
        expected_time = index * sample_period_s
        if abs(point.relative_time_s - expected_time) > TIME_TOLERANCE_S:
            return False, None, max(p.tilt_deg for p in selected[:expected_count])

    earliest_unsafe_s: float | None = None
    max_tilt_deg = 0.0
    for point in selected[:expected_count]:
        max_tilt_deg = max(max_tilt_deg, point.tilt_deg)
        margin = guard_margin_deg(
            point.relative_time_s,
            trusted_horizon_s,
            margin_start_deg,
            margin_end_deg,
        )
        if (
            earliest_unsafe_s is None
            and point.tilt_deg + margin > physical_tilt_limit_deg + TIME_TOLERANCE_S
        ):
            earliest_unsafe_s = point.relative_time_s
    return earliest_unsafe_s is None, earliest_unsafe_s, max_tilt_deg


def load_predicted_tilt_trajectories(bag_path: Path) -> list[PredictedTiltTrajectory]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if TRAJECTORY_TOPIC not in topic_types:
        raise RuntimeError(f"missing trajectory topic: {TRAJECTORY_TOPIC}")
    message_type = get_message(topic_types[TRAJECTORY_TOPIC])
    trajectories: list[PredictedTiltTrajectory] = []
    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic != TRAJECTORY_TOPIC:
            continue
        message = deserialize_message(serialized, message_type)
        points: list[PredictedTiltPoint] = []
        valid = True
        for point in message.points:
            if len(point.transforms) != 1:
                valid = False
                break
            transform = point.transforms[0]
            quaternion = normalize_quaternion_or_none(
                (
                    transform.rotation.w,
                    transform.rotation.x,
                    transform.rotation.y,
                    transform.rotation.z,
                )
            )
            relative_time_s = duration_seconds(point.time_from_start)
            if quaternion is None or not finite((relative_time_s,)):
                valid = False
                break
            points.append(
                PredictedTiltPoint(relative_time_s, deck_tilt_deg(quaternion))
            )
        if valid and points:
            trajectories.append(
                PredictedTiltTrajectory(stamp_seconds(message.header.stamp), tuple(points))
            )
    return trajectories


def score_episode(
    bag_path: Path,
    trusted_horizon_s: float,
    sample_period_s: float,
    physical_tilt_limit_deg: float,
    margin_start_deg: float,
    margin_end_deg: float,
) -> dict[str, Any]:
    decisions, deck_truth = load_bag(bag_path)
    trajectories = load_predicted_tilt_trajectories(bag_path)
    decisions_by_time = {
        round(decision.evaluation_time_s, 9): decision for decision in decisions
        if decision.evaluation_time_s > TIME_TOLERANCE_S
    }

    exact_pairs: list[tuple[PredictiveWindowDecision, PredictedTiltTrajectory]] = []
    for trajectory in trajectories:
        decision = decisions_by_time.get(round(trajectory.publish_time_s, 9))
        if decision is not None:
            exact_pairs.append((decision, trajectory))

    confusion = {"true_open": 0, "false_safe": 0, "true_veto": 0, "missed_safe_window": 0}
    labeled_reactive = 0
    gt_out_of_bounds = 0
    invalid_trajectory = 0
    candidate_open_count = 0
    raw_predictive_open_count = 0
    veto_leads: list[float] = []

    for decision, trajectory in exact_pairs:
        if not decision.reactive_open:
            continue
        label = ground_truth_label(
            deck_truth,
            decision.evaluation_time_s,
            trusted_horizon_s,
            sample_period_s,
            physical_tilt_limit_deg,
        )
        if label is None:
            gt_out_of_bounds += 1
            continue
        guard_safe, _, _ = trajectory_guard_safe(
            trajectory.points,
            trusted_horizon_s,
            sample_period_s,
            physical_tilt_limit_deg,
            margin_start_deg,
            margin_end_deg,
        )
        expected_steps = int(round(trusted_horizon_s / sample_period_s)) + 1
        if len([p for p in trajectory.points if p.relative_time_s <= trusted_horizon_s + TIME_TOLERANCE_S]) < expected_steps:
            invalid_trajectory += 1
            continue
        labeled_reactive += 1
        raw_predictive_open_count += int(decision.predictive_open)
        candidate_open = decision.predictive_open and guard_safe
        candidate_open_count += int(candidate_open)
        if candidate_open and label.future_safe:
            confusion["true_open"] += 1
        elif candidate_open and not label.future_safe:
            confusion["false_safe"] += 1
        elif not candidate_open and not label.future_safe:
            confusion["true_veto"] += 1
            assert label.earliest_unsafe_s is not None
            veto_leads.append(label.earliest_unsafe_s)
        else:
            confusion["missed_safe_window"] += 1

    unsafe = confusion["false_safe"] + confusion["true_veto"]
    safe = confusion["true_open"] + confusion["missed_safe_window"]
    return {
        "bag": str(bag_path),
        "exact_decision_trajectory_pairs": len(exact_pairs),
        "labeled_reactive_count": labeled_reactive,
        "future_ground_truth_out_of_bounds": gt_out_of_bounds,
        "invalid_trajectory_count": invalid_trajectory,
        "raw_predictive_open_count": raw_predictive_open_count,
        "candidate_open_count": candidate_open_count,
        "confusion": confusion,
        "unsafe_window_rejection_rate": confusion["true_veto"] / unsafe if unsafe else None,
        "safe_window_retention_rate": confusion["true_open"] / safe if safe else None,
        "veto_lead_mean_s": sum(veto_leads) / len(veto_leads) if veto_leads else None,
        "false_safe_zero": confusion["false_safe"] == 0,
    }


def aggregate(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    confusion = {"true_open": 0, "false_safe": 0, "true_veto": 0, "missed_safe_window": 0}
    for episode in episodes:
        for key in confusion:
            confusion[key] += int(episode["confusion"][key])
    unsafe = confusion["false_safe"] + confusion["true_veto"]
    safe = confusion["true_open"] + confusion["missed_safe_window"]
    return {
        "episode_count": len(episodes),
        "labeled_reactive_count": sum(int(ep["labeled_reactive_count"]) for ep in episodes),
        "confusion": confusion,
        "unsafe_window_rejection_rate": confusion["true_veto"] / unsafe if unsafe else None,
        "safe_window_retention_rate": confusion["true_open"] / safe if safe else None,
        "false_safe_zero": confusion["false_safe"] == 0,
        "episodes_with_reactive_windows": sum(int(ep["labeled_reactive_count"] > 0) for ep in episodes),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--horizon-validation", type=Path, required=True)
    parser.add_argument("--bags", type=Path, nargs="+", required=True)
    parser.add_argument("--trusted-horizon-s", type=float, default=DEFAULT_TRUSTED_HORIZON_S)
    parser.add_argument("--sample-period-s", type=float, default=DEFAULT_SAMPLE_PERIOD_S)
    parser.add_argument("--physical-tilt-limit-deg", type=float, default=DEFAULT_PHYSICAL_TILT_LIMIT_DEG)
    parser.add_argument("--margin-start-deg", type=float, default=DEFAULT_MARGIN_START_DEG)
    parser.add_argument("--margin-end-deg", type=float, default=DEFAULT_MARGIN_END_DEG)
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    horizon_validation = json.loads(args.horizon_validation.read_text(encoding="utf-8"))
    envelope = frozen_margin_envelope(
        horizon_validation,
        args.trusted_horizon_s,
        args.margin_start_deg,
        args.margin_end_deg,
    )
    if not envelope["all_frozen_samples_covered"]:
        raise RuntimeError("guard margin does not cover frozen max-episode P95 normal errors")

    episodes = [
        score_episode(
            bag,
            args.trusted_horizon_s,
            args.sample_period_s,
            args.physical_tilt_limit_deg,
            args.margin_start_deg,
            args.margin_end_deg,
        )
        for bag in args.bags
    ]
    result = {
        "schema_version": 1,
        "configuration": {
            "trusted_horizon_s": args.trusted_horizon_s,
            "sample_period_s": args.sample_period_s,
            "physical_tilt_limit_deg": args.physical_tilt_limit_deg,
            "margin_start_deg": args.margin_start_deg,
            "margin_end_deg": args.margin_end_deg,
            "ground_truth_usage": "offline scoring only",
        },
        "frozen_margin_envelope": envelope,
        "episodes": episodes,
        "aggregate": aggregate(episodes),
    }
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0 if result["aggregate"]["false_safe_zero"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
