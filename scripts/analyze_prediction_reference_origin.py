#!/usr/bin/env python3
"""Diagnose uav_origin_ned -> PX4 local-NED conversion for shadow future references."""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from evaluate_deck_motion_shadow import (
    GROUND_TRUTH_TOPIC,
    LOCAL_POSITION_TOPIC,
    Q_NED_ENU,
    UAV_GROUND_TRUTH_TOPIC,
    WORLD_ORIGIN,
    duration_seconds,
    finite,
    load_ros_modules,
    normalize_quaternion_or_none,
    quaternion_multiply,
    stamp_seconds,
)
from evaluate_horizontal_tracking import GeodeticPosition, world_enu_to_local_ned
from evaluate_prediction_informed_reference_shadow import (
    DECISION_TOPIC,
    ReferenceDecision,
    TimedPosition2,
    interpolate_position,
    parse_decision,
    scalar_summary,
)

TRAJECTORY_TOPIC = "/landing/deck_motion_shadow/trajectory"
ODOMETRY_TOPIC = "/fmu/out/vehicle_odometry"
ODOMETRY_TIMING_TOPIC = "/landing/deck_motion_shadow/replay_provenance/odometry_timing"
TIME_TOLERANCE_S = 1.0e-6


@dataclass(frozen=True)
class TimedOdomPosition:
    receipt_time_s: float
    x: float
    y: float


def nearest_trajectory_point(trajectory: Any, relative_time_s: float) -> tuple[float, float] | None:
    best: tuple[float, float, float] | None = None
    for point in trajectory.points:
        if len(point.transforms) != 1:
            continue
        point_time_s = duration_seconds(point.time_from_start)
        error_s = abs(point_time_s - relative_time_s)
        transform = point.transforms[0]
        values = (transform.translation.x, transform.translation.y)
        if not finite(values):
            continue
        if best is None or error_s < best[0]:
            best = (error_s, float(values[0]), float(values[1]))
    if best is None or best[0] > TIME_TOLERANCE_S:
        return None
    return best[1], best[2]


def latest_odom_position(
    samples: Sequence[TimedOdomPosition], time_s: float
) -> TimedOdomPosition | None:
    if not samples:
        return None
    times = [sample.receipt_time_s for sample in samples]
    index = bisect.bisect_right(times, time_s + TIME_TOLERANCE_S) - 1
    return samples[index] if index >= 0 else None


def load_bag(
    bag_path: Path,
    uav_model_name: str,
) -> tuple[
    list[ReferenceDecision],
    dict[float, Any],
    list[TimedOdomPosition],
    list[TimedPosition2],
    list[TimedPosition2],
]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {
        DECISION_TOPIC,
        TRAJECTORY_TOPIC,
        ODOMETRY_TOPIC,
        ODOMETRY_TIMING_TOPIC,
        GROUND_TRUTH_TOPIC,
        UAV_GROUND_TRUTH_TOPIC,
        LOCAL_POSITION_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    decisions: list[ReferenceDecision] = []
    trajectories: dict[float, Any] = {}
    odometry_by_timestamp: dict[int, list[tuple[float, float]]] = {}
    timing_rows: list[tuple[float, int]] = []
    raw_deck_truth: list[tuple[float, tuple[float, float, float]]] = []
    raw_uav_truth: list[tuple[float, tuple[float, float, float]]] = []
    local_positions: list[Any] = []

    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == DECISION_TOPIC:
            decisions.append(parse_decision(message.data))
        elif topic == TRAJECTORY_TOPIC:
            trajectories[round(stamp_seconds(message.header.stamp), 9)] = message
        elif topic == ODOMETRY_TOPIC:
            sample_timestamp_us = int(
                message.timestamp_sample if message.timestamp_sample > 0 else message.timestamp
            )
            if finite((message.position[0], message.position[1])):
                odometry_by_timestamp.setdefault(sample_timestamp_us, []).append(
                    (float(message.position[0]), float(message.position[1]))
                )
        elif topic == ODOMETRY_TIMING_TOPIC:
            if len(message.data) >= 4 and finite(message.data[:4]):
                timing_rows.append((float(message.data[1]), int(round(message.data[2]))))
        elif topic == GROUND_TRUTH_TOPIC:
            position = message.pose.pose.position
            values = (position.x, position.y, position.z)
            if finite(values):
                raw_deck_truth.append((stamp_seconds(message.header.stamp), values))
        elif topic == UAV_GROUND_TRUTH_TOPIC:
            if message.child_frame_id != uav_model_name + "/base_link":
                continue
            pose = message.pose.pose
            orientation = normalize_quaternion_or_none(
                (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
            )
            values = (pose.position.x, pose.position.y, pose.position.z)
            if orientation is not None and finite(values):
                # Orientation is intentionally only validated; horizontal position is sufficient here.
                _ = quaternion_multiply(Q_NED_ENU, orientation)
                raw_uav_truth.append((stamp_seconds(message.header.stamp), values))
        elif topic == LOCAL_POSITION_TOPIC:
            if finite((message.ref_lat, message.ref_lon, message.ref_alt)):
                local_positions.append(message)

    reference = next(
        (
            message for message in local_positions
            if bool(message.xy_global) and bool(message.z_global)
        ),
        None,
    )
    if reference is None:
        raise RuntimeError("no valid PX4 local geodetic reference")
    local_origin = GeodeticPosition(
        float(reference.ref_lat), float(reference.ref_lon), float(reference.ref_alt)
    )

    def convert_truth(
        rows: Sequence[tuple[float, tuple[float, float, float]]]
    ) -> list[TimedPosition2]:
        converted: list[TimedPosition2] = []
        for time_s, position_enu in rows:
            position_ned = world_enu_to_local_ned(position_enu, WORLD_ORIGIN, local_origin)
            converted.append(
                TimedPosition2(time_s, float(position_ned[0]), float(position_ned[1]))
            )
        converted.sort(key=lambda sample: sample.time_s)
        return converted

    odom_samples: list[TimedOdomPosition] = []
    use_index: dict[int, int] = {}
    for receipt_time_s, sample_timestamp_us in sorted(timing_rows):
        candidates = odometry_by_timestamp.get(sample_timestamp_us, [])
        index = use_index.get(sample_timestamp_us, 0)
        if index >= len(candidates):
            continue
        x, y = candidates[index]
        use_index[sample_timestamp_us] = index + 1
        odom_samples.append(TimedOdomPosition(receipt_time_s, x, y))

    decisions.sort(key=lambda item: item.sequence)
    odom_samples.sort(key=lambda item: item.receipt_time_s)
    return decisions, trajectories, odom_samples, convert_truth(raw_deck_truth), convert_truth(raw_uav_truth)


def analyze(bag_path: Path, uav_model_name: str) -> dict[str, Any]:
    decisions, trajectories, odom_samples, deck_truth, uav_truth = load_bag(
        bag_path, uav_model_name
    )
    local_origin_vs_odom: list[float] = []
    local_origin_vs_uav_gt: list[float] = []
    odom_origin_vs_uav_gt: list[float] = []
    recorded_candidate_future_error: list[float] = []
    odom_candidate_future_error: list[float] = []
    gt_origin_candidate_future_error: list[float] = []
    exact_trajectory_pairs = 0
    missing_odom = 0
    missing_truth = 0

    for decision in decisions:
        if not decision.in_wait_landing_window or not decision.candidate_valid:
            continue
        trajectory = trajectories.get(round(decision.evaluation_time_s, 9))
        if trajectory is None:
            continue
        relative_prediction = nearest_trajectory_point(
            trajectory, decision.selected_relative_time_s
        )
        if relative_prediction is None:
            continue
        exact_trajectory_pairs += 1
        rel_x, rel_y = relative_prediction
        inferred_local_origin = (
            decision.candidate_x - rel_x,
            decision.candidate_y - rel_y,
        )
        odom_origin = latest_odom_position(odom_samples, decision.evaluation_time_s)
        uav_gt = interpolate_position(uav_truth, decision.evaluation_time_s)
        deck_future = interpolate_position(
            deck_truth,
            decision.evaluation_time_s + decision.selected_relative_time_s,
        )
        if deck_future is None or uav_gt is None:
            missing_truth += 1
            continue
        local_origin_vs_uav_gt.append(
            math.hypot(inferred_local_origin[0] - uav_gt.x, inferred_local_origin[1] - uav_gt.y)
        )
        recorded_candidate_future_error.append(
            math.hypot(decision.candidate_x - deck_future.x, decision.candidate_y - deck_future.y)
        )
        gt_candidate = (uav_gt.x + rel_x, uav_gt.y + rel_y)
        gt_origin_candidate_future_error.append(
            math.hypot(gt_candidate[0] - deck_future.x, gt_candidate[1] - deck_future.y)
        )
        if odom_origin is None:
            missing_odom += 1
            continue
        local_origin_vs_odom.append(
            math.hypot(
                inferred_local_origin[0] - odom_origin.x,
                inferred_local_origin[1] - odom_origin.y,
            )
        )
        odom_origin_vs_uav_gt.append(
            math.hypot(odom_origin.x - uav_gt.x, odom_origin.y - uav_gt.y)
        )
        odom_candidate = (odom_origin.x + rel_x, odom_origin.y + rel_y)
        odom_candidate_future_error.append(
            math.hypot(odom_candidate[0] - deck_future.x, odom_candidate[1] - deck_future.y)
        )

    return {
        "schema_version": 1,
        "bag": str(bag_path),
        "paired_wait_decisions": exact_trajectory_pairs,
        "missing_odom": missing_odom,
        "missing_truth": missing_truth,
        "origin_error_m": {
            "recorded_local_position_vs_latest_odometry": scalar_summary(local_origin_vs_odom),
            "recorded_local_position_vs_uav_ground_truth": scalar_summary(local_origin_vs_uav_gt),
            "latest_odometry_vs_uav_ground_truth": scalar_summary(odom_origin_vs_uav_gt),
        },
        "future_reference_error_m": {
            "recorded_local_position_origin": scalar_summary(recorded_candidate_future_error),
            "latest_odometry_origin": scalar_summary(odom_candidate_future_error),
            "uav_ground_truth_origin_diagnostic_only": scalar_summary(gt_origin_candidate_future_error),
        },
        "ground_truth_usage": "offline scoring/diagnosis only",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--uav-model-name", default="x500_mono_cam_down_0")
    args = parser.parse_args()
    print(json.dumps(analyze(args.bag, args.uav_model_name), indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
