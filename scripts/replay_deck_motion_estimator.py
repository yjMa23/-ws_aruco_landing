#!/usr/bin/env python3
"""使用 production C++ math 对固定 Bag 做 DeckMotionEstimator 离线因果 replay。"""

from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
import statistics
import subprocess
from typing import Any, Optional, Sequence

import yaml

from analyze_future_twist_causality import (
    POINT_TIME_TOLERANCE_S,
    STATE_TRAJECTORY_PAIR_TOLERANCE_S,
    nearest_state_sample_time,
)
from evaluate_deck_motion_shadow import duration_seconds, load_ros_modules, stamp_seconds

ARUCO_POSE_TOPIC = "/aruco/pose"
ARUCO_ID_TOPIC = "/aruco/id"
ACTIVE_MARKER_TOPIC = "/landing/active_marker_id"
LANDING_STATE_TOPIC = "/landing/state"
STATE_TOPIC = "/landing/deck_motion_shadow/state"
TRAJECTORY_TOPIC = "/landing/deck_motion_shadow/trajectory"
VEHICLE_ODOMETRY_TOPIC = "/fmu/out/vehicle_odometry"
ODOMETRY_TIMING_TOPIC = "/landing/deck_motion_shadow/replay_provenance/odometry_timing"
UPDATE_INPUT_TOPIC = "/landing/deck_motion_shadow/replay_provenance/update_input"
TRAJECTORY_ORIGIN_TOPIC = "/landing/deck_motion_shadow/replay_provenance/trajectory_origin"

VISUAL_STATES = {
    "ACQUIRE_ARUCO",
    "VISUAL_HANDOVER",
    "TRACK_TARGET",
    "WAIT_LANDING_WINDOW",
    "DESCEND",
    "TEST_HEIGHT_HOLD",
    "FINAL_DESCENT",
    "TOUCHDOWN_CANDIDATE_HOLD",
    "TOUCHDOWN_HOLD",
    "RECOVER_CLIMB",
}

SAMPLE_TIME_MAX_ERROR_S = 1.0e-6
VECTOR_P95_ERROR = 1.0e-6
VECTOR_MAX_ERROR = 1.0e-5
MATCH_STAMP_TOLERANCE_NS = 2

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


@dataclass(frozen=True)
class ArucoRecord:
    bag_time_s: float
    sample_stamp_ns: int
    position: Vector3
    orientation_wxyz: tuple[float, float, float, float]


@dataclass(frozen=True)
class OdomRecord:
    bag_time_s: float
    sample_timestamp_us: int
    sync_timestamp_us: int
    position: Vector3
    orientation_wxyz: tuple[float, float, float, float]
    velocity: Vector3
    velocity_valid: bool


@dataclass(frozen=True)
class TrajectoryOrigin:
    index: int
    bag_time_s: float
    publish_time_s: float
    sample_time_s: float
    relative_position: Vector3
    orientation_wxyz: Quaternion
    linear_velocity: Vector3
    linear_acceleration: Vector3
    angular_velocity: Vector3
    angular_acceleration: Vector3


@dataclass(frozen=True)
class OdomTimingRecord:
    bag_time_s: float
    callback_receipt_time_s: float
    sample_timestamp_us: int
    sync_timestamp_us: int
    mapped_sample_time_s: float
    filtered_offset_s: float
    history_inserted: bool
    sequence: Optional[int] = None
    history_reset_required: Optional[bool] = None
    pre_filtered_offset_s: Optional[float] = None
    pre_last_receipt_time_s: Optional[float] = None
    pre_last_sync_timestamp_us: Optional[int] = None
    pre_have_filtered_offset: Optional[bool] = None
    pre_have_last_observation: Optional[bool] = None


@dataclass(frozen=True)
class EstimatorInputRecord:
    bag_time_s: float
    callback_receipt_time_s: float
    sample_time_s: float
    relative_position: Vector3
    orientation_wxyz: Quaternion
    uav_velocity_ned_mps: Vector3
    marker_id: int
    sequence: Optional[int] = None


@dataclass(frozen=True)
class TrajectoryOriginOrderRecord:
    bag_time_s: float
    sequence: int
    publish_time_s: float
    sample_time_s: float


@dataclass(frozen=True)
class ReplayPrediction:
    index: int
    valid: bool
    sample_time_s: Optional[float]
    relative_position: Optional[Vector3]
    orientation_wxyz: Optional[Quaternion]
    linear_velocity: Optional[Vector3]
    linear_acceleration: Optional[Vector3]
    angular_velocity: Optional[Vector3]
    angular_acceleration: Optional[Vector3]


def _nonnegative_integral_sequence(value: float, context: str) -> int:
    sequence = int(round(value))
    if sequence < 0 or abs(value - sequence) > 1.0e-6:
        raise RuntimeError(f"non-integral sequence in {context} provenance")
    return sequence


def parse_estimator_input_provenance(
    values: Sequence[float], bag_time_s: float
) -> EstimatorInputRecord:
    """解析新旧 update_input；新格式额外携带 production event sequence。"""

    if len(values) not in (13, 14) or not all(math.isfinite(value) for value in values):
        raise RuntimeError("invalid update_input provenance payload")
    offset = 1 if len(values) == 14 else 0
    sequence = (
        _nonnegative_integral_sequence(values[0], "update_input") if offset else None
    )
    marker_index = 12 + offset
    marker_id = int(round(values[marker_index]))
    if abs(values[marker_index] - marker_id) > 1.0e-9:
        raise RuntimeError("non-integral marker_id in update_input provenance")
    return EstimatorInputRecord(
        bag_time_s=bag_time_s,
        callback_receipt_time_s=values[offset],
        sample_time_s=values[offset + 1],
        relative_position=(values[offset + 2], values[offset + 3], values[offset + 4]),
        orientation_wxyz=(
            values[offset + 5], values[offset + 6], values[offset + 7], values[offset + 8]
        ),
        uav_velocity_ned_mps=(
            values[offset + 9], values[offset + 10], values[offset + 11]
        ),
        marker_id=marker_id,
        sequence=sequence,
    )


def parse_trajectory_origin_order_provenance(
    values: Sequence[float], bag_time_s: float
) -> TrajectoryOriginOrderRecord:
    """解析 trajectory origin 的 production event sequence 与双时间锚点。"""

    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise RuntimeError("invalid trajectory_origin provenance payload")
    return TrajectoryOriginOrderRecord(
        bag_time_s=bag_time_s,
        sequence=_nonnegative_integral_sequence(values[0], "trajectory_origin"),
        publish_time_s=values[1],
        sample_time_s=values[2],
    )


def match_trajectory_order_provenance(
    trajectories: Sequence[TrajectoryOrigin],
    provenance: Sequence[TrajectoryOriginOrderRecord],
    require_provenance: bool = False,
) -> dict[int, TrajectoryOriginOrderRecord]:
    """匹配 trajectory provenance；重复双时间锚点时用 bag 写入时间消歧。"""

    if require_provenance and not provenance:
        raise RuntimeError("missing trajectory origin ordering provenance")
    matched: dict[int, TrajectoryOriginOrderRecord] = {}
    used_sequences: set[int] = set()
    for record in provenance:
        candidates = [
            trajectory
            for trajectory in trajectories
            if trajectory.index not in matched
            and abs(trajectory.publish_time_s - record.publish_time_s) <= SAMPLE_TIME_MAX_ERROR_S
            and abs(trajectory.sample_time_s - record.sample_time_s) <= SAMPLE_TIME_MAX_ERROR_S
        ]
        if len(candidates) > 1:
            candidates.sort(key=lambda trajectory: abs(trajectory.bag_time_s - record.bag_time_s))
            nearest_error = abs(candidates[0].bag_time_s - record.bag_time_s)
            next_error = abs(candidates[1].bag_time_s - record.bag_time_s)
            if math.isclose(nearest_error, next_error, rel_tol=0.0, abs_tol=1.0e-9):
                candidates = []
            else:
                candidates = candidates[:1]
        if len(candidates) != 1:
            raise RuntimeError(
                "cannot uniquely match trajectory provenance: "
                f"sequence={record.sequence} publish_time={record.publish_time_s:.9f} "
                f"sample_time={record.sample_time_s:.9f} candidates={len(candidates)}"
            )
        trajectory = candidates[0]
        if trajectory.index in matched:
            raise RuntimeError(
                f"production trajectory {trajectory.index} matched by duplicate provenance"
            )
        if record.sequence in used_sequences:
            raise RuntimeError(f"duplicate estimator event sequence {record.sequence}")
        matched[trajectory.index] = record
        used_sequences.add(record.sequence)
    if require_provenance and len(matched) != len(trajectories):
        missing = sorted(trajectory.index for trajectory in trajectories if trajectory.index not in matched)
        raise RuntimeError(
            "missing trajectory origin ordering provenance for production trajectories: "
            + ",".join(str(index) for index in missing[:10])
        )
    return matched


def build_estimator_event_order(
    estimator_inputs: Sequence[EstimatorInputRecord],
    trajectories: Sequence[TrajectoryOrigin],
    trajectory_order: dict[int, TrajectoryOriginOrderRecord],
    require_provenance: bool = False,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """按 production sequence 恢复 INPUT/PREDICT 严格执行顺序并审计 bag 顺序分叉。"""

    if require_provenance and len(trajectory_order) != len(trajectories):
        raise RuntimeError("missing trajectory origin ordering provenance")

    events: list[dict[str, Any]] = []
    for record in estimator_inputs:
        if record.sequence is None:
            if require_provenance:
                raise RuntimeError("update_input provenance is missing production sequence")
            continue
        events.append(
            {
                "event_type": "INPUT",
                "sequence": int(record.sequence),
                "bag_time_s": record.bag_time_s,
                "callback_time_s": record.callback_receipt_time_s,
                "record": record,
            }
        )
    for trajectory in trajectories:
        order = trajectory_order.get(trajectory.index)
        if order is None:
            if require_provenance:
                raise RuntimeError("missing trajectory origin ordering provenance")
            continue
        events.append(
            {
                "event_type": "PREDICT",
                "sequence": order.sequence,
                "bag_time_s": order.bag_time_s,
                "callback_time_s": order.publish_time_s,
                "trajectory": trajectory,
            }
        )

    events.sort(key=lambda event: event["sequence"])
    sequences = [int(event["sequence"]) for event in events]
    duplicate_sequences = sorted(
        {sequence for sequence in sequences if sequences.count(sequence) > 1}
    )
    gaps = [
        {
            "previous_sequence": previous,
            "current_sequence": current,
        }
        for previous, current in zip(sequences, sequences[1:])
        if current != previous + 1
    ]

    bag_events = sorted(events, key=lambda event: (event["bag_time_s"], event["sequence"]))
    disagreements = [
        index
        for index, (production, bag_event) in enumerate(zip(events, bag_events))
        if production["sequence"] != bag_event["sequence"]
    ]
    first_order_divergence = None
    if disagreements:
        index = disagreements[0]
        production = events[index]
        bag_event = bag_events[index]
        first_order_divergence = {
            "rank": index,
            "production_sequence": production["sequence"],
            "production_event_type": production["event_type"],
            "production_bag_time_s": production["bag_time_s"],
            "bag_order_sequence": bag_event["sequence"],
            "bag_order_event_type": bag_event["event_type"],
            "bag_order_time_s": bag_event["bag_time_s"],
        }

    audit = {
        "provenance_available": bool(events) and len(trajectory_order) == len(trajectories),
        "input_sequence_count": sum(event["event_type"] == "INPUT" for event in events),
        "trajectory_sequence_count": sum(event["event_type"] == "PREDICT" for event in events),
        "total_sequence_count": len(events),
        "duplicate_sequence_count": len(duplicate_sequences),
        "duplicate_sequences": duplicate_sequences,
        "sequence_gap_count": len(gaps),
        "first_sequence_gap": gaps[0] if gaps else None,
        "first_order_divergence": first_order_divergence,
        "bag_order_disagreement_count": len(disagreements),
        "pass": bool(events and not duplicate_sequences and not gaps),
    }
    if require_provenance and duplicate_sequences:
        raise RuntimeError(f"duplicate estimator event sequence {duplicate_sequences[0]}")
    if require_provenance and gaps:
        first = gaps[0]
        raise RuntimeError(
            "estimator event sequence gap: "
            f"{first['previous_sequence']} -> {first['current_sequence']}"
        )
    if require_provenance and not audit["pass"]:
        raise RuntimeError("estimator event ordering provenance is incomplete")
    return events, audit


def percentile(values: Sequence[float], probability: float) -> Optional[float]:
    clean = sorted(value for value in values if math.isfinite(value))
    if not clean:
        return None
    position = probability * (len(clean) - 1)
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return clean[lower]
    return clean[lower] + (position - lower) * (clean[upper] - clean[lower])


def vector_error(a: Vector3, b: Vector3) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def quaternion_angle_error(a: Quaternion, b: Quaternion) -> float:
    norm_a = math.sqrt(sum(value * value for value in a))
    norm_b = math.sqrt(sum(value * value for value in b))
    if norm_a <= 0.0 or norm_b <= 0.0 or not math.isfinite(norm_a + norm_b):
        return math.inf
    dot = abs(sum(x * y for x, y in zip(a, b)) / (norm_a * norm_b))
    return 2.0 * math.acos(max(-1.0, min(1.0, dot)))


def stamp_ns(stamp: Any) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def accepted_sample_schedule(state_stamps_ns: Sequence[int]) -> list[int]:
    """state header 只在 estimator 接受新 sample 后变化；保留首次及每次变化。"""

    accepted: list[int] = []
    previous: Optional[int] = None
    for value in state_stamps_ns:
        if value <= 0:
            continue
        if previous is None or value != previous:
            accepted.append(value)
            previous = value
    return accepted


def match_accepted_aruco(
    accepted_stamps_ns: Sequence[int], aruco_records: Sequence[ArucoRecord]
) -> list[ArucoRecord]:
    """按图像 header stamp 匹配 accepted schedule，不使用 shadow state 数值作为输入。"""

    by_stamp = sorted(aruco_records, key=lambda record: (record.sample_stamp_ns, record.bag_time_s))
    stamps = [record.sample_stamp_ns for record in by_stamp]
    matched: list[ArucoRecord] = []
    for accepted in accepted_stamps_ns:
        index = bisect.bisect_left(stamps, accepted)
        candidates: list[ArucoRecord] = []
        for candidate_index in (index - 1, index, index + 1):
            if 0 <= candidate_index < len(by_stamp):
                candidate = by_stamp[candidate_index]
                if abs(candidate.sample_stamp_ns - accepted) <= MATCH_STAMP_TOLERANCE_NS:
                    candidates.append(candidate)
        if not candidates:
            raise RuntimeError(f"no /aruco/pose sample matches accepted stamp {accepted}")
        matched.append(min(candidates, key=lambda record: record.bag_time_s))
    return matched


def bag_to_ros_time(bag_time_s: float, anchors: Sequence[tuple[float, float]]) -> float:
    """用 trajectory publish stamp 的稳健全局偏移恢复 ROS simulation receipt time。"""

    if not anchors or not math.isfinite(bag_time_s):
        raise ValueError("bag-to-ROS mapping requires finite time and anchors")
    # rosbag receipt 使用 wall time，而 node callback 的 get_clock() 使用 simulation time。
    # 两者在固定 episode 内同速推进；trajectory header 提供同一控制 tick 的 simulation time。
    # 使用全局中位数避免把 rosbag 跨 topic 的 1~2 ms recorder latency 抖动误注入 PX4 clock filter。
    offset = statistics.median(bag - ros for bag, ros in anchors)
    return bag_time_s - offset


def covariance_diagonal_std(variance: Vector3) -> Vector3:
    if any(not math.isfinite(value) or value < -1.0e-12 for value in variance):
        raise ValueError("covariance diagonal must be finite and non-negative")
    return tuple(math.sqrt(max(0.0, value)) for value in variance)  # type: ignore[return-value]


def load_episode_inputs(bag_path: Path, require_provenance: bool = False) -> dict[str, Any]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {
        ARUCO_POSE_TOPIC,
        ARUCO_ID_TOPIC,
        ACTIVE_MARKER_TOPIC,
        LANDING_STATE_TOPIC,
        STATE_TOPIC,
        TRAJECTORY_TOPIC,
        VEHICLE_ODOMETRY_TOPIC,
    }
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("bag is missing required replay topics: " + ", ".join(sorted(missing)))
    provenance_topics = {ODOMETRY_TIMING_TOPIC, UPDATE_INPUT_TOPIC, TRAJECTORY_ORIGIN_TOPIC}
    provenance_available = {ODOMETRY_TIMING_TOPIC, UPDATE_INPUT_TOPIC} <= topic_types.keys()
    event_order_provenance_available = provenance_topics <= topic_types.keys()
    if require_provenance and not event_order_provenance_available:
        missing_provenance = provenance_topics - topic_types.keys()
        raise RuntimeError(
            "bag is missing required replay provenance topics: "
            + ", ".join(sorted(missing_provenance))
        )
    selected_topics = required | (provenance_topics & topic_types.keys())
    message_types = {topic: get_message(topic_types[topic]) for topic in selected_topics}

    aruco: list[ArucoRecord] = []
    odometry: list[OdomRecord] = []
    odometry_timing: list[OdomTimingRecord] = []
    estimator_inputs: list[EstimatorInputRecord] = []
    trajectory_order_records: list[TrajectoryOriginOrderRecord] = []
    marker_events: list[tuple[float, int]] = []
    active_marker_count = 0
    landing_state_events: list[tuple[float, str]] = []
    state_stamps: list[tuple[float, int]] = []
    raw_trajectories: list[tuple[float, float, Any]] = []

    odom_type = message_types[VEHICLE_ODOMETRY_TOPIC]
    pose_frame_ned = int(getattr(odom_type, "POSE_FRAME_NED"))
    velocity_frame_ned = int(getattr(odom_type, "VELOCITY_FRAME_NED"))

    while reader.has_next():
        topic, serialized, bag_timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        bag_time_s = bag_timestamp_ns * 1.0e-9
        if topic == ARUCO_POSE_TOPIC:
            pose = message.pose
            values = (
                pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z,
            )
            if all(math.isfinite(value) for value in values):
                aruco.append(
                    ArucoRecord(
                        bag_time_s,
                        stamp_ns(message.header.stamp),
                        (pose.position.x, pose.position.y, pose.position.z),
                        (
                            pose.orientation.w, pose.orientation.x,
                            pose.orientation.y, pose.orientation.z,
                        ),
                    )
                )
        elif topic == ARUCO_ID_TOPIC:
            marker_events.append((bag_time_s, int(message.data)))
        elif topic == ACTIVE_MARKER_TOPIC:
            active_marker_count += 1
        elif topic == LANDING_STATE_TOPIC:
            landing_state_events.append((bag_time_s, str(message.data)))
        elif topic == STATE_TOPIC:
            state_stamps.append((bag_time_s, stamp_ns(message.header.stamp)))
        elif topic == TRAJECTORY_TOPIC:
            origin = None
            for point in message.points:
                if abs(duration_seconds(point.time_from_start)) <= POINT_TIME_TOLERANCE_S:
                    origin = point
                    break
            if (
                origin is not None
                and len(origin.transforms) == 1
                and len(origin.velocities) == 1
                and len(origin.accelerations) == 1
            ):
                raw_trajectories.append((bag_time_s, stamp_seconds(message.header.stamp), origin))
        elif topic == VEHICLE_ODOMETRY_TOPIC:
            pose_values = tuple(float(value) for value in message.position)
            q = tuple(float(value) for value in message.q)
            if (
                int(message.pose_frame) != pose_frame_ned
                or not all(math.isfinite(value) for value in pose_values)
                or not all(math.isfinite(value) for value in q)
            ):
                continue
            sample_timestamp_us = int(message.timestamp_sample or message.timestamp)
            sync_timestamp_us = int(message.timestamp or sample_timestamp_us)
            velocity = tuple(float(value) for value in message.velocity)
            velocity_valid = (
                int(message.velocity_frame) == velocity_frame_ned
                and all(math.isfinite(value) for value in velocity)
            )
            odometry.append(
                OdomRecord(
                    bag_time_s,
                    sample_timestamp_us,
                    sync_timestamp_us,
                    pose_values,  # type: ignore[arg-type]
                    q,  # type: ignore[arg-type]
                    velocity if velocity_valid else (0.0, 0.0, 0.0),  # type: ignore[arg-type]
                    velocity_valid,
                )
            )
        elif topic == ODOMETRY_TIMING_TOPIC:
            values = [float(value) for value in message.data]
            if len(values) not in (6, 13) or not all(math.isfinite(value) for value in values):
                raise RuntimeError("invalid odometry_timing provenance payload")
            if len(values) == 6:
                sample_timestamp_us = int(round(values[1]))
                sync_timestamp_us = int(round(values[2]))
                if (
                    abs(values[1] - sample_timestamp_us) > 1.0e-6
                    or abs(values[2] - sync_timestamp_us) > 1.0e-6
                    or values[5] not in (0.0, 1.0)
                ):
                    raise RuntimeError("invalid legacy odometry_timing provenance field")
                odometry_timing.append(
                    OdomTimingRecord(
                        bag_time_s=bag_time_s,
                        callback_receipt_time_s=values[0],
                        sample_timestamp_us=sample_timestamp_us,
                        sync_timestamp_us=sync_timestamp_us,
                        mapped_sample_time_s=values[3],
                        filtered_offset_s=values[4],
                        history_inserted=values[5] == 1.0,
                    )
                )
            else:
                sequence = int(round(values[0]))
                sample_timestamp_us = int(round(values[2]))
                sync_timestamp_us = int(round(values[3]))
                pre_last_sync_timestamp_us = int(round(values[10]))
                boolean_indices = (6, 7, 11, 12)
                if (
                    sequence < 0
                    or abs(values[0] - sequence) > 1.0e-6
                    or abs(values[2] - sample_timestamp_us) > 1.0e-6
                    or abs(values[3] - sync_timestamp_us) > 1.0e-6
                    or abs(values[10] - pre_last_sync_timestamp_us) > 1.0e-6
                    or any(values[index] not in (0.0, 1.0) for index in boolean_indices)
                ):
                    raise RuntimeError("invalid checkpointed odometry_timing provenance field")
                odometry_timing.append(
                    OdomTimingRecord(
                        bag_time_s=bag_time_s,
                        callback_receipt_time_s=values[1],
                        sample_timestamp_us=sample_timestamp_us,
                        sync_timestamp_us=sync_timestamp_us,
                        mapped_sample_time_s=values[4],
                        filtered_offset_s=values[5],
                        history_inserted=values[7] == 1.0,
                        sequence=sequence,
                        history_reset_required=values[6] == 1.0,
                        pre_filtered_offset_s=values[8],
                        pre_last_receipt_time_s=values[9],
                        pre_last_sync_timestamp_us=pre_last_sync_timestamp_us,
                        pre_have_filtered_offset=values[11] == 1.0,
                        pre_have_last_observation=values[12] == 1.0,
                    )
                )
        elif topic == UPDATE_INPUT_TOPIC:
            values = [float(value) for value in message.data]
            estimator_inputs.append(parse_estimator_input_provenance(values, bag_time_s))
        elif topic == TRAJECTORY_ORIGIN_TOPIC:
            values = [float(value) for value in message.data]
            trajectory_order_records.append(
                parse_trajectory_origin_order_provenance(values, bag_time_s)
            )

    state_stamps.sort(key=lambda item: item[0])
    aruco.sort(key=lambda item: item.bag_time_s)
    odometry.sort(key=lambda item: item.bag_time_s)
    if odometry_timing and all(item.sequence is not None for item in odometry_timing):
        odometry_timing.sort(key=lambda item: int(item.sequence))
    else:
        odometry_timing.sort(key=lambda item: (item.callback_receipt_time_s, item.bag_time_s))
    if estimator_inputs and all(item.sequence is not None for item in estimator_inputs):
        estimator_inputs.sort(key=lambda item: int(item.sequence))
    else:
        estimator_inputs.sort(key=lambda item: (item.callback_receipt_time_s, item.bag_time_s))
    trajectory_order_records.sort(key=lambda item: item.sequence)
    marker_events.sort()
    landing_state_events.sort()
    raw_trajectories.sort(key=lambda item: item[0])

    state_pairs_s = [(bag_time, sample_ns * 1.0e-9) for bag_time, sample_ns in state_stamps]
    trajectories: list[TrajectoryOrigin] = []
    for index, (bag_time_s, publish_time_s, origin) in enumerate(raw_trajectories):
        sample_time_s = nearest_state_sample_time(
            state_pairs_s, bag_time_s, STATE_TRAJECTORY_PAIR_TOLERANCE_S
        )
        if sample_time_s is None:
            raise RuntimeError(f"trajectory {index} has no paired shadow state")
        transform = origin.transforms[0]
        velocity = origin.velocities[0]
        acceleration = origin.accelerations[0]
        values = (
            transform.translation.x, transform.translation.y, transform.translation.z,
            transform.rotation.w, transform.rotation.x, transform.rotation.y, transform.rotation.z,
            velocity.linear.x, velocity.linear.y, velocity.linear.z,
            acceleration.linear.x, acceleration.linear.y, acceleration.linear.z,
            velocity.angular.x, velocity.angular.y, velocity.angular.z,
            acceleration.angular.x, acceleration.angular.y, acceleration.angular.z,
        )
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError(f"trajectory {index} origin contains nonfinite values")
        trajectories.append(
            TrajectoryOrigin(
                index=index,
                bag_time_s=bag_time_s,
                publish_time_s=publish_time_s,
                sample_time_s=sample_time_s,
                relative_position=(
                    transform.translation.x, transform.translation.y, transform.translation.z
                ),
                orientation_wxyz=(
                    transform.rotation.w, transform.rotation.x,
                    transform.rotation.y, transform.rotation.z,
                ),
                linear_velocity=(velocity.linear.x, velocity.linear.y, velocity.linear.z),
                linear_acceleration=(
                    acceleration.linear.x, acceleration.linear.y, acceleration.linear.z
                ),
                angular_velocity=(velocity.angular.x, velocity.angular.y, velocity.angular.z),
                angular_acceleration=(
                    acceleration.angular.x, acceleration.angular.y, acceleration.angular.z
                ),
            )
        )

    trajectory_order = match_trajectory_order_provenance(
        trajectories,
        trajectory_order_records,
        require_provenance=require_provenance,
    )

    accepted_stamps = accepted_sample_schedule([sample for _, sample in state_stamps])
    accepted_aruco = match_accepted_aruco(accepted_stamps, aruco)
    if require_provenance and (not odometry_timing or not estimator_inputs or not trajectory_order):
        raise RuntimeError("replay provenance topics exist but contain no usable records")
    if require_provenance:
        checkpointed = all(
            item.sequence is not None
            and item.history_reset_required is not None
            and item.pre_filtered_offset_s is not None
            and item.pre_last_receipt_time_s is not None
            and item.pre_last_sync_timestamp_us is not None
            and item.pre_have_filtered_offset is not None
            and item.pre_have_last_observation is not None
            for item in odometry_timing
        )
        if not checkpointed:
            raise RuntimeError(
                "formal replay requires checkpointed odometry timing provenance with production order"
            )
        sequences = [int(item.sequence) for item in odometry_timing if item.sequence is not None]
        if any(current != previous + 1 for previous, current in zip(sequences, sequences[1:])):
            raise RuntimeError("odometry timing provenance contains a production sequence gap")
    return {
        "aruco": aruco,
        "accepted_aruco": accepted_aruco,
        "accepted_stamps_ns": accepted_stamps,
        "odometry": odometry,
        "odometry_timing": odometry_timing,
        "estimator_inputs": estimator_inputs,
        "trajectory_order": trajectory_order,
        "trajectory_order_records": trajectory_order_records,
        "provenance_available": provenance_available,
        "event_order_provenance_available": event_order_provenance_available,
        "marker_events": marker_events,
        "landing_state_events": landing_state_events,
        "trajectories": trajectories,
        "anchors": [(record.bag_time_s, record.publish_time_s) for record in trajectories],
        "topic_counts": {
            ARUCO_POSE_TOPIC: len(aruco),
            ARUCO_ID_TOPIC: len(marker_events),
            ACTIVE_MARKER_TOPIC: active_marker_count,
            LANDING_STATE_TOPIC: len(landing_state_events),
            STATE_TOPIC: len(state_stamps),
            TRAJECTORY_TOPIC: len(trajectories),
            VEHICLE_ODOMETRY_TOPIC: len(odometry),
            ODOMETRY_TIMING_TOPIC: len(odometry_timing),
            UPDATE_INPUT_TOPIC: len(estimator_inputs),
            TRAJECTORY_ORIGIN_TOPIC: len(trajectory_order_records),
        },
    }

def latest_marker_id(marker_events: Sequence[tuple[float, int]], bag_time_s: float) -> int:
    if not marker_events:
        return -1
    bag_times = [item[0] for item in marker_events]
    index = bisect.bisect_right(bag_times, bag_time_s) - 1
    return marker_events[index][1] if index >= 0 else -1


def latest_landing_state(
    state_events: Sequence[tuple[float, str]], bag_time_s: float
) -> Optional[str]:
    if not state_events:
        return None
    bag_times = [item[0] for item in state_events]
    index = bisect.bisect_right(bag_times, bag_time_s) - 1
    return state_events[index][1] if index >= 0 else None


def clamp_aruco_event_time(
    record_bag_time_s: float,
    first_index: int,
    trajectories: Sequence[TrajectoryOrigin],
) -> float:
    """将 ArUco callback 排在第一个已反映该 sample 的 production control tick 之前。"""

    if first_index < 0 or first_index >= len(trajectories):
        raise ValueError("first_index is outside trajectory range")
    upper = trajectories[first_index].bag_time_s - 1.0e-4
    lower = (
        trajectories[first_index - 1].bag_time_s + 1.0e-4
        if first_index > 0 else -math.inf
    )
    return min(max(record_bag_time_s, lower), upper)


def config_line(controller_config: Path) -> str:
    params = yaml.safe_load(controller_config.read_text(encoding="utf-8"))[
        "px4_aruco_landing_node"
    ]["ros__parameters"]
    t = params["camera_extrinsic.translation_frd_m"]
    q = params["camera_extrinsic.rotation_wxyz"]
    names = (
        "deck_motion_shadow.linear_jerk_std_mps3",
        "deck_motion_shadow.angular_jerk_std_radps3",
        "deck_motion_shadow.measurement_horizontal_std_m",
        "deck_motion_shadow.measurement_vertical_std_m",
        "deck_motion_shadow.measurement_orientation_std_rad",
        "deck_motion_shadow.initial_position_std_m",
        "deck_motion_shadow.initial_velocity_std_mps",
        "deck_motion_shadow.initial_acceleration_std_mps2",
        "deck_motion_shadow.initial_orientation_std_rad",
        "deck_motion_shadow.initial_angular_velocity_std_radps",
        "deck_motion_shadow.initial_angular_acceleration_std_radps2",
        "deck_motion_shadow.minimum_sample_dt_s",
        "deck_motion_shadow.maximum_sample_dt_s",
        "deck_motion_shadow.reinitialize_gap_s",
        "deck_motion_shadow.position_innovation_gate_mahalanobis",
        "deck_motion_shadow.orientation_innovation_gate_mahalanobis",
        "deck_motion_shadow.minimum_upward_normal_component",
        "deck_motion_shadow.prediction_sample_period_s",
        "deck_motion_shadow.trusted_prediction_horizon_s",
        "deck_motion_shadow.maximum_prediction_horizon_s",
        "deck_motion_shadow.kinematic_fit_window_s",
    )
    values = [
        params["vehicle_pose_history.history_duration_s"],
        params["vehicle_pose_history.max_endpoint_hold_s"],
        params["vehicle_pose_history.clock_offset_filter_gain"],
        params["vehicle_pose_history.max_clock_offset_jump_s"],
        *t,
        *q,
        *(params[name] for name in names),
    ]
    return "CONFIG " + " ".join(format(float(value), ".17g") for value in values)


def build_replay_input(
    episode_dir: Path,
    inputs: dict[str, Any],
    require_provenance: bool = False,
) -> str:
    lines = [config_line(episode_dir / "controller_config.yaml")]
    trajectories = inputs["trajectories"]
    if not trajectories:
        raise RuntimeError("episode has no production trajectory origins")

    if inputs["provenance_available"]:
        timing_records: list[OdomTimingRecord] = inputs["odometry_timing"]
        checkpointed = bool(timing_records) and all(
            record.sequence is not None
            and record.pre_filtered_offset_s is not None
            and record.pre_last_receipt_time_s is not None
            and record.pre_last_sync_timestamp_us is not None
            and record.pre_have_filtered_offset is not None
            and record.pre_have_last_observation is not None
            for record in timing_records
        )
        if checkpointed:
            first = timing_records[0]
            lines.append(
                "TIMING_STATE "
                + " ".join(
                    format(float(value), ".17g")
                    for value in (
                        first.pre_filtered_offset_s,
                        first.pre_last_receipt_time_s,
                        first.pre_last_sync_timestamp_us,
                        int(bool(first.pre_have_filtered_offset)),
                        int(bool(first.pre_have_last_observation)),
                    )
                )
            )
            # timing audit 独立于 estimator INPUT/PREDICT；严格按 production callback sequence
            # 重放，禁止 ROS receipt rollback 或 rosbag timestamp tie 改写 mapper 的有状态顺序。
            for index, timing in enumerate(timing_records):
                lines.append(
                    "TIMING "
                    + " ".join(
                        str(value)
                        for value in (
                            index,
                            timing.callback_receipt_time_s,
                            timing.sample_timestamp_us,
                            timing.sync_timestamp_us,
                        )
                    )
                )
            if inputs.get("event_order_provenance_available", False):
                estimator_events, ordering_audit = build_estimator_event_order(
                    inputs["estimator_inputs"],
                    trajectories,
                    inputs["trajectory_order"],
                    require_provenance=require_provenance,
                )
                inputs["estimator_event_ordering"] = ordering_audit
                for event in estimator_events:
                    if event["event_type"] == "INPUT":
                        record = event["record"]
                        values = (
                            record.sample_time_s,
                            record.marker_id,
                            *record.relative_position,
                            *record.orientation_wxyz,
                            *record.uav_velocity_ned_mps,
                        )
                        lines.append(
                            "INPUT "
                            + " ".join(format(float(value), ".17g") for value in values)
                        )
                    else:
                        trajectory = event["trajectory"]
                        lines.append(
                            f"PREDICT {trajectory.index} {trajectory.publish_time_s:.17g}"
                        )
                return "\n".join(lines) + "\n"

            if require_provenance:
                raise RuntimeError("formal replay requires estimator event ordering provenance")

            estimator_events: list[tuple[float, float, int, str]] = []
            for record in inputs["estimator_inputs"]:
                values = (
                    record.sample_time_s,
                    record.marker_id,
                    *record.relative_position,
                    *record.orientation_wxyz,
                    *record.uav_velocity_ned_mps,
                )
                estimator_events.append(
                    (
                        record.callback_receipt_time_s,
                        record.bag_time_s,
                        0,
                        "INPUT " + " ".join(format(float(value), ".17g") for value in values),
                    )
                )
            for trajectory in trajectories:
                estimator_events.append(
                    (
                        trajectory.publish_time_s,
                        trajectory.bag_time_s,
                        1,
                        f"PREDICT {trajectory.index} {trajectory.publish_time_s:.17g}",
                    )
                )
            estimator_events.sort(key=lambda item: (item[0], item[1], item[2]))
            lines.extend(event[3] for event in estimator_events)
            return "\n".join(lines) + "\n"

        events: list[tuple[float, float, int, str]] = []
        for index, timing in enumerate(timing_records):
            events.append(
                (
                    timing.callback_receipt_time_s,
                    timing.bag_time_s,
                    0,
                    "TIMING "
                    + " ".join(
                        str(value)
                        for value in (
                            index,
                            timing.callback_receipt_time_s,
                            timing.sample_timestamp_us,
                            timing.sync_timestamp_us,
                        )
                    ),
                )
            )
        for record in inputs["estimator_inputs"]:
            values = (
                record.sample_time_s,
                record.marker_id,
                *record.relative_position,
                *record.orientation_wxyz,
                *record.uav_velocity_ned_mps,
            )
            events.append(
                (
                    record.callback_receipt_time_s,
                    record.bag_time_s,
                    1,
                    "INPUT " + " ".join(format(float(value), ".17g") for value in values),
                )
            )
        for trajectory in trajectories:
            events.append(
                (
                    trajectory.publish_time_s,
                    trajectory.bag_time_s,
                    2,
                    f"PREDICT {trajectory.index} {trajectory.publish_time_s:.17g}",
                )
            )
        events.sort(key=lambda item: (item[0], item[1], item[2]))
        lines.extend(event[3] for event in events)
        return "\n".join(lines) + "\n"

    if require_provenance:
        raise RuntimeError("formal replay requires recorded provenance")

    marker_events = inputs["marker_events"]
    landing_state_events = inputs["landing_state_events"]
    events_legacy: list[tuple[float, int, str]] = []
    for odom in inputs["odometry"]:
        receipt_ros_time_s = bag_to_ros_time(odom.bag_time_s, inputs["anchors"])
        values = (
            receipt_ros_time_s,
            odom.sample_timestamp_us,
            odom.sync_timestamp_us,
            *odom.position,
            *odom.orientation_wxyz,
            *odom.velocity,
            int(odom.velocity_valid),
        )
        events_legacy.append(
            (odom.bag_time_s, 0, "ODOM " + " ".join(str(value) for value in values))
        )

    final_sample_ns = int(round(trajectories[-1].sample_time_s * 1.0e9))
    for record in inputs["aruco"]:
        if record.sample_stamp_ns > final_sample_ns + MATCH_STAMP_TOLERANCE_NS:
            continue
        if latest_landing_state(landing_state_events, record.bag_time_s) not in VISUAL_STATES:
            continue
        marker_id = latest_marker_id(marker_events, record.bag_time_s)
        values = (
            record.sample_stamp_ns * 1.0e-9,
            marker_id,
            *record.position,
            *record.orientation_wxyz,
        )
        first_index = next(
            (
                index for index, trajectory in enumerate(trajectories)
                if int(round(trajectory.sample_time_s * 1.0e9))
                >= record.sample_stamp_ns - MATCH_STAMP_TOLERANCE_NS
            ),
            None,
        )
        if first_index is None:
            continue
        sort_time = clamp_aruco_event_time(record.bag_time_s, first_index, trajectories)
        events_legacy.append(
            (sort_time, 1, "ARUCO " + " ".join(str(value) for value in values))
        )

    for trajectory in trajectories:
        events_legacy.append(
            (
                trajectory.bag_time_s,
                2,
                f"PREDICT {trajectory.index} {trajectory.publish_time_s:.17g}",
            )
        )
    events_legacy.sort(key=lambda item: (item[0], item[1]))
    lines.extend(event[2] for event in events_legacy)
    return "\n".join(lines) + "\n"


def parse_replay_output(
    text: str,
) -> tuple[dict[int, ReplayPrediction], list[dict[str, Any]], dict[int, dict[str, Any]]]:
    predictions: dict[int, ReplayPrediction] = {}
    updates: list[dict[str, Any]] = []
    timings: dict[int, dict[str, Any]] = {}
    for line in text.splitlines():
        fields = line.split("\t")
        if not fields:
            continue
        if fields[0] == "U":
            updates.append({"sample_time_s": float(fields[1]), "status": fields[2]})
            continue
        if fields[0] == "T":
            index = int(fields[1])
            valid = fields[2] == "1"
            timings[index] = {"valid": valid}
            if valid:
                if len(fields) not in (6, 11):
                    raise RuntimeError("unexpected replay timing field count")
                timings[index].update(
                    {
                        "mapped_sample_time_s": float(fields[3]),
                        "filtered_offset_s": float(fields[4]),
                        "history_reset_required": fields[5] == "1",
                    }
                )
                if len(fields) == 11:
                    timings[index].update(
                        {
                            "pre_filtered_offset_s": float(fields[6]),
                            "pre_last_receipt_time_s": float(fields[7]),
                            "pre_last_sync_timestamp_us": int(fields[8]),
                            "pre_have_filtered_offset": fields[9] == "1",
                            "pre_have_last_observation": fields[10] == "1",
                        }
                    )
            continue
        if fields[0] != "P":
            continue
        index = int(fields[1])
        valid = fields[2] == "1"
        if not valid:
            predictions[index] = ReplayPrediction(
                index, False, None, None, None, None, None, None, None
            )
            continue
        values = [float(value) for value in fields[3:]]
        if len(values) != 20:
            raise RuntimeError(f"unexpected replay prediction field count: {len(values)}")
        predictions[index] = ReplayPrediction(
            index=index,
            valid=True,
            sample_time_s=values[0],
            relative_position=tuple(values[1:4]),  # type: ignore[arg-type]
            orientation_wxyz=tuple(values[4:8]),  # type: ignore[arg-type]
            linear_velocity=tuple(values[8:11]),  # type: ignore[arg-type]
            linear_acceleration=tuple(values[11:14]),  # type: ignore[arg-type]
            angular_velocity=tuple(values[14:17]),  # type: ignore[arg-type]
            angular_acceleration=tuple(values[17:20]),  # type: ignore[arg-type]
        )
    return predictions, updates, timings

def error_distribution(values: Sequence[float]) -> dict[str, float | int | None]:
    clean = [value for value in values if math.isfinite(value)]
    return {
        "count": len(clean),
        "rmse": math.sqrt(sum(value * value for value in clean) / len(clean)) if clean else None,
        "p95": percentile(clean, 0.95),
        "max": max(clean) if clean else None,
    }


def _timing_event_context(
    records: Sequence[OdomTimingRecord],
    timings: dict[int, dict[str, Any]],
    index: int,
) -> dict[str, Any]:
    production = records[index]
    replay = timings.get(index)
    previous = records[index - 1] if index > 0 else None
    next_record = records[index + 1] if index + 1 < len(records) else None

    def compact(record: Optional[OdomTimingRecord]) -> Optional[dict[str, Any]]:
        if record is None:
            return None
        return {
            "sequence": record.sequence,
            "bag_time_s": record.bag_time_s,
            "callback_receipt_time_s": record.callback_receipt_time_s,
            "sample_timestamp_us": record.sample_timestamp_us,
            "sync_timestamp_us": record.sync_timestamp_us,
            "observed_offset_s": (
                record.callback_receipt_time_s - record.sync_timestamp_us * 1.0e-6
            ),
            "filtered_offset_s": record.filtered_offset_s,
            "mapped_sample_time_s": record.mapped_sample_time_s,
            "history_reset_required": record.history_reset_required,
            "history_inserted": record.history_inserted,
        }

    current = compact(production)
    assert current is not None
    current.update(
        {
            "receipt_time_delta_from_previous_s": None
            if previous is None
            else production.callback_receipt_time_s - previous.callback_receipt_time_s,
            "sample_timestamp_delta_from_previous_us": None
            if previous is None
            else production.sample_timestamp_us - previous.sample_timestamp_us,
            "sync_timestamp_delta_from_previous_us": None
            if previous is None
            else production.sync_timestamp_us - previous.sync_timestamp_us,
            "pre_filtered_offset_s": production.pre_filtered_offset_s,
            "pre_last_receipt_time_s": production.pre_last_receipt_time_s,
            "pre_last_sync_timestamp_us": production.pre_last_sync_timestamp_us,
            "pre_have_filtered_offset": production.pre_have_filtered_offset,
            "pre_have_last_observation": production.pre_have_last_observation,
        }
    )
    return {
        "previous_event": compact(previous),
        "current_event": current,
        "next_event": compact(next_record),
        "replay": replay,
    }


def compare_timing_provenance(
    records: Sequence[OdomTimingRecord], timings: dict[int, dict[str, Any]]
) -> dict[str, Any]:
    mapped_errors: list[float] = []
    offset_errors: list[float] = []
    valid_count = 0
    first_invalid_index: Optional[int] = None
    first_divergence: Optional[dict[str, Any]] = None
    reset_mismatch_count = 0
    pre_state_mismatch_count = 0
    sequence_gap_indices: list[int] = []

    for index in range(1, len(records)):
        previous = records[index - 1].sequence
        current = records[index].sequence
        if previous is not None and current is not None and current != previous + 1:
            sequence_gap_indices.append(index)

    for index, production in enumerate(records):
        replay = timings.get(index)
        if replay is None or not replay.get("valid", False):
            if first_invalid_index is None:
                first_invalid_index = index
            if first_divergence is None:
                first_divergence = {
                    "first_divergence_index": index,
                    "first_divergence_time_s": production.callback_receipt_time_s,
                    "first_divergence_field": "valid_mapping",
                    "production_value": True,
                    "replay_value": False,
                    "absolute_error": None,
                    "root_cause_classification": "replay_rejected_recorded_valid_event",
                    **_timing_event_context(records, timings, index),
                }
            continue

        valid_count += 1
        mapped_error = abs(
            float(replay["mapped_sample_time_s"]) - production.mapped_sample_time_s
        )
        offset_error = abs(
            float(replay["filtered_offset_s"]) - production.filtered_offset_s
        )
        mapped_errors.append(mapped_error)
        offset_errors.append(offset_error)

        reset_mismatch = (
            production.history_reset_required is not None
            and bool(replay.get("history_reset_required"))
            != production.history_reset_required
        )
        if reset_mismatch:
            reset_mismatch_count += 1

        pre_state_mismatch = False
        if production.pre_have_last_observation is not None:
            pre_state_mismatch = any(
                (
                    replay.get("pre_have_filtered_offset")
                    != production.pre_have_filtered_offset,
                    replay.get("pre_have_last_observation")
                    != production.pre_have_last_observation,
                    replay.get("pre_last_sync_timestamp_us")
                    != production.pre_last_sync_timestamp_us,
                    replay.get("pre_filtered_offset_s")
                    is None
                    or abs(
                        float(replay["pre_filtered_offset_s"])
                        - float(production.pre_filtered_offset_s)
                    )
                    > 1.0e-12,
                    replay.get("pre_last_receipt_time_s")
                    is None
                    or abs(
                        float(replay["pre_last_receipt_time_s"])
                        - float(production.pre_last_receipt_time_s)
                    )
                    > 1.0e-12,
                )
            )
        if pre_state_mismatch:
            pre_state_mismatch_count += 1

        divergence_field: Optional[str] = None
        production_value: Any = None
        replay_value: Any = None
        absolute_error: Optional[float] = None
        classification: Optional[str] = None
        if pre_state_mismatch:
            divergence_field = "mapper_pre_state"
            production_value = {
                "filtered_offset_s": production.pre_filtered_offset_s,
                "last_receipt_time_s": production.pre_last_receipt_time_s,
                "last_sync_timestamp_us": production.pre_last_sync_timestamp_us,
                "have_filtered_offset": production.pre_have_filtered_offset,
                "have_last_observation": production.pre_have_last_observation,
            }
            replay_value = {
                key: replay.get(key)
                for key in (
                    "pre_filtered_offset_s",
                    "pre_last_receipt_time_s",
                    "pre_last_sync_timestamp_us",
                    "pre_have_filtered_offset",
                    "pre_have_last_observation",
                )
            }
            classification = "event_order_or_missing_timing_event"
        elif reset_mismatch:
            divergence_field = "history_reset_required"
            production_value = production.history_reset_required
            replay_value = replay.get("history_reset_required")
            classification = "history_reset_semantics"
        elif mapped_error > SAMPLE_TIME_MAX_ERROR_S:
            divergence_field = "mapped_sample_time_s"
            production_value = production.mapped_sample_time_s
            replay_value = replay["mapped_sample_time_s"]
            absolute_error = mapped_error
            classification = (
                "missing_initial_mapper_state_provenance"
                if index == 0 and production.pre_have_last_observation is None
                else "mapper_math_or_state_divergence"
            )
        elif offset_error > SAMPLE_TIME_MAX_ERROR_S:
            divergence_field = "filtered_offset_s"
            production_value = production.filtered_offset_s
            replay_value = replay["filtered_offset_s"]
            absolute_error = offset_error
            classification = (
                "missing_initial_mapper_state_provenance"
                if index == 0 and production.pre_have_last_observation is None
                else "mapper_math_or_state_divergence"
            )

        if first_divergence is None and divergence_field is not None:
            first_divergence = {
                "first_divergence_index": index,
                "first_divergence_time_s": production.callback_receipt_time_s,
                "first_divergence_field": divergence_field,
                "production_value": production_value,
                "replay_value": replay_value,
                "absolute_error": absolute_error,
                "root_cause_classification": classification,
                **_timing_event_context(records, timings, index),
            }

    coverage = valid_count / len(records) if records else 0.0
    mapped = error_distribution(mapped_errors)
    offset = error_distribution(offset_errors)
    max_mapped = float(mapped["max"]) if mapped["max"] is not None else math.inf
    max_offset = float(offset["max"]) if offset["max"] is not None else math.inf
    return {
        "record_count": len(records),
        "replayed_count": valid_count,
        "coverage": coverage,
        "mapped_sample_time_abs_error_s": mapped,
        "filtered_offset_abs_error_s": offset,
        "first_invalid_index": first_invalid_index,
        "production_sequence_gap_indices": sequence_gap_indices,
        "history_reset_mismatch_count": reset_mismatch_count,
        "pre_state_mismatch_count": pre_state_mismatch_count,
        "first_divergence": first_divergence,
        "pass": bool(
            records
            and coverage >= 0.99
            and not sequence_gap_indices
            and reset_mismatch_count == 0
            and pre_state_mismatch_count == 0
            and max_mapped <= SAMPLE_TIME_MAX_ERROR_S
            and max_offset <= SAMPLE_TIME_MAX_ERROR_S
        ),
    }


def compare_replay(
    trajectories: Sequence[TrajectoryOrigin], predictions: dict[int, ReplayPrediction]
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    errors: dict[str, list[float]] = {
        "sample_time_abs_error_s": [],
        "relative_position_vector_error_m": [],
        "orientation_angle_error_rad": [],
        "linear_velocity_vector_error_mps": [],
        "linear_acceleration_vector_error_mps2": [],
        "angular_velocity_vector_error_radps": [],
        "angular_acceleration_vector_error_radps2": [],
    }
    frames: list[dict[str, Any]] = []
    worst: Optional[dict[str, Any]] = None

    for production in trajectories:
        replay = predictions.get(production.index)
        if replay is None or not replay.valid:
            continue
        assert replay.sample_time_s is not None
        assert replay.relative_position is not None
        assert replay.orientation_wxyz is not None
        assert replay.linear_velocity is not None
        assert replay.linear_acceleration is not None
        assert replay.angular_velocity is not None
        assert replay.angular_acceleration is not None
        frame_errors = {
            "sample_time_abs_error_s": abs(replay.sample_time_s - production.sample_time_s),
            "relative_position_vector_error_m": vector_error(
                replay.relative_position, production.relative_position
            ),
            "orientation_angle_error_rad": quaternion_angle_error(
                replay.orientation_wxyz, production.orientation_wxyz
            ),
            "linear_velocity_vector_error_mps": vector_error(
                replay.linear_velocity, production.linear_velocity
            ),
            "linear_acceleration_vector_error_mps2": vector_error(
                replay.linear_acceleration, production.linear_acceleration
            ),
            "angular_velocity_vector_error_radps": vector_error(
                replay.angular_velocity, production.angular_velocity
            ),
            "angular_acceleration_vector_error_radps2": vector_error(
                replay.angular_acceleration, production.angular_acceleration
            ),
        }
        for key, value in frame_errors.items():
            errors[key].append(value)
        for key, value in frame_errors.items():
            threshold = SAMPLE_TIME_MAX_ERROR_S if key == "sample_time_abs_error_s" else VECTOR_MAX_ERROR
            violation_ratio = value / threshold
            if worst is None or violation_ratio > worst["threshold_ratio"]:
                worst = {
                    "index": production.index,
                    "publish_time_s": production.publish_time_s,
                    "field": key,
                    "error": value,
                    "threshold_ratio": violation_ratio,
                }
        frames.append(
            {
                "index": production.index,
                "publish_time_s": production.publish_time_s,
                "production_sample_time_s": production.sample_time_s,
                "replay_sample_time_s": replay.sample_time_s,
                "relative_position_ned_m": replay.relative_position,
                "orientation_wxyz": replay.orientation_wxyz,
                "linear_velocity_ned_mps": replay.linear_velocity,
                "linear_acceleration_ned_mps2": replay.linear_acceleration,
                "angular_velocity_ned_radps": replay.angular_velocity,
                "angular_acceleration_ned_radps2": replay.angular_acceleration,
                "errors": frame_errors,
            }
        )

    coverage = len(frames) / len(trajectories) if trajectories else 0.0
    metrics: dict[str, Any] = {
        "paired_origin_count": len(frames),
        "production_origin_count": len(trajectories),
        "paired_origin_coverage": coverage,
        **{key: error_distribution(values) for key, values in errors.items()},
        "worst_origin": worst,
    }

    def value_or_inf(summary: dict[str, float | int | None], key: str) -> float:
        value = summary[key]
        return float(value) if value is not None else math.inf

    state_error_keys = tuple(key for key in errors if key != "sample_time_abs_error_s")
    metrics["strict_equivalence_pass"] = bool(
        coverage >= 0.99
        and value_or_inf(metrics["sample_time_abs_error_s"], "max") <= SAMPLE_TIME_MAX_ERROR_S
        and all(
            value_or_inf(metrics[key], "p95") <= VECTOR_P95_ERROR
            and value_or_inf(metrics[key], "max") <= VECTOR_MAX_ERROR
            for key in state_error_keys
        )
    )
    return metrics, frames


def run_episode(
    episode_dir: Path,
    executable: Path,
    require_provenance: bool = False,
) -> dict[str, Any]:
    inputs = load_episode_inputs(episode_dir / "bag", require_provenance=require_provenance)
    replay_input = build_replay_input(
        episode_dir, inputs, require_provenance=require_provenance
    )
    completed = subprocess.run(
        [str(executable)],
        input=replay_input,
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"replay executable failed for {episode_dir.name}: {completed.stderr.strip()}"
        )
    predictions, updates, timings = parse_replay_output(completed.stdout)
    metrics, frames = compare_replay(inputs["trajectories"], predictions)
    timing_metrics: Optional[dict[str, Any]] = None
    if inputs["provenance_available"]:
        timing_metrics = compare_timing_provenance(inputs["odometry_timing"], timings)
        metrics["strict_equivalence_pass"] = bool(
            metrics["strict_equivalence_pass"] and timing_metrics["pass"]
        )
    ordering_metrics = inputs.get("estimator_event_ordering")
    if ordering_metrics is not None:
        metrics["strict_equivalence_pass"] = bool(
            metrics["strict_equivalence_pass"] and ordering_metrics["pass"]
        )

    result: dict[str, Any] = {
        "episode": episode_dir.name,
        "replay_input_mode": (
            "recorded_provenance" if inputs["provenance_available"] else "legacy_receipt_approximation"
        ),
        "legacy_receipt_approximation_used": not inputs["provenance_available"],
        "topic_counts": inputs["topic_counts"],
        "accepted_sample_count": len(inputs["accepted_stamps_ns"]),
        "matched_accepted_aruco_count": len(inputs["accepted_aruco"]),
        "update_status_counts": {
            status: sum(1 for item in updates if item["status"] == status)
            for status in sorted({item["status"] for item in updates})
        },
        "timing_provenance_replay": timing_metrics,
        "estimator_event_ordering": ordering_metrics,
        "equivalence": metrics,
        "frames": frames,
    }
    if not inputs["provenance_available"]:
        result["bag_to_ros_offset_s"] = {
            "median": statistics.median(bag - ros for bag, ros in inputs["anchors"]),
            "min": min(bag - ros for bag, ros in inputs["anchors"]),
            "max": max(bag - ros for bag, ros in inputs["anchors"]),
        }
    return result


def aggregate_equivalence(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    total = sum(item["equivalence"]["production_origin_count"] for item in episodes)
    paired = sum(item["equivalence"]["paired_origin_count"] for item in episodes)
    keys = (
        "sample_time_abs_error_s",
        "relative_position_vector_error_m",
        "orientation_angle_error_rad",
        "linear_velocity_vector_error_mps",
        "linear_acceleration_vector_error_mps2",
        "angular_velocity_vector_error_radps",
        "angular_acceleration_vector_error_radps2",
    )
    aggregate: dict[str, Any] = {
        "paired_origin_count": paired,
        "production_origin_count": total,
        "paired_origin_coverage": paired / total if total else 0.0,
    }
    for key in keys:
        all_values = [
            frame["errors"][key]
            for episode in episodes
            for frame in episode["frames"]
            if math.isfinite(frame["errors"][key])
        ]
        aggregate[key] = error_distribution(all_values)
    worst_candidates = [
        (episode["episode"], episode["equivalence"].get("worst_origin"))
        for episode in episodes
        if episode["equivalence"].get("worst_origin") is not None
    ]
    if worst_candidates:
        worst_episode, worst_origin = max(
            worst_candidates, key=lambda item: item[1]["threshold_ratio"]
        )
        aggregate["worst_episode"] = worst_episode
        aggregate["worst_origin"] = worst_origin
    else:
        aggregate["worst_episode"] = None
        aggregate["worst_origin"] = None
    aggregate["strict_equivalence_pass"] = bool(
        episodes and all(item["equivalence"]["strict_equivalence_pass"] for item in episodes)
    )
    return aggregate


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--matrix-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--require-provenance",
        action="store_true",
        help="fail closed unless recorded production timing/update-input provenance is present",
    )
    parser.add_argument(
        "--replay-executable",
        type=Path,
        default=Path(
            "install/aruco_precision_landing_cpp/lib/aruco_precision_landing_cpp/"
            "deck_motion_estimator_replay"
        ),
    )
    args = parser.parse_args()
    if not args.replay_executable.is_file():
        raise SystemExit(f"replay executable not found: {args.replay_executable}")

    episode_dirs = sorted(
        path for path in args.matrix_dir.iterdir()
        if path.is_dir() and (path / "bag" / "metadata.yaml").is_file()
    )
    if not episode_dirs:
        raise SystemExit("no replay episodes with rosbag metadata found")

    episodes = [
        run_episode(
            episode_dir,
            args.replay_executable,
            require_provenance=args.require_provenance,
        )
        for episode_dir in episode_dirs
    ]
    result = {
        "matrix_dir": str(args.matrix_dir),
        "require_provenance": args.require_provenance,
        "causal_topics": [
            UPDATE_INPUT_TOPIC + " (formal estimator update input and production sequence)",
            TRAJECTORY_ORIGIN_TOPIC + " (formal PREDICT production sequence and origin pairing)",
            ODOMETRY_TIMING_TOPIC + " (formal receipt/mapped-time audit when present)",
            STATE_TOPIC + " (production accepted sample stamp for origin pairing)",
            TRAJECTORY_TOPIC + " (publish time and production origin for equivalence)",
            ARUCO_POSE_TOPIC + " (legacy replay only)",
            ARUCO_ID_TOPIC + " (legacy replay only)",
            VEHICLE_ODOMETRY_TOPIC + " (legacy replay and provenance audit source)",
        ],
        "production_math": {
            "deck_motion_estimator": True,
            "px4_ros_time_mapper": True,
            "vehicle_pose_history_legacy_path": True,
            "coordinate_transform_legacy_path": True,
            "production_estimator_modified": False,
        },
        "equivalence_thresholds": {
            "paired_origin_coverage_min": 0.99,
            "sample_time_max_abs_error_s": SAMPLE_TIME_MAX_ERROR_S,
            "each_state_field_p95_error": VECTOR_P95_ERROR,
            "each_state_field_max_error": VECTOR_MAX_ERROR,
        },
        "episodes": episodes,
        "aggregate_equivalence": aggregate_equivalence(episodes),
    }
    output = args.output or args.matrix_dir / "future_twist_estimator_replay.json"
    output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(result["aggregate_equivalence"], indent=2, allow_nan=False))
    print(f"wrote {output}")
    return 0 if result["aggregate_equivalence"]["strict_equivalence_pass"] else 3


if __name__ == "__main__":
    raise SystemExit(main())
