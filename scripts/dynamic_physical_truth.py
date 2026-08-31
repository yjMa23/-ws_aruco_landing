#!/usr/bin/env python3
"""Shared offline physical Ground Truth for dynamic landing authorization.

The landing controller never imports this module. It reads Gazebo-only truth topics
from a recorded bag and intentionally avoids PX4 VehicleLocalPosition so a PX4 local
frame/common-mode estimator offset cannot masquerade as physical deck-relative error.

Timing semantics:
- landing state/window messages are aligned by rosbag receipt time;
- UAV velocity is computed from `/simulation/uav/ground_truth_pose` header stamps,
  then attached back to the corresponding receipt-time pose sample;
- deck velocity comes from `/simulation/deck/ground_truth` and is converted ENU->NED.
"""

from __future__ import annotations

import bisect
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from evaluate_deck_motion_shadow import (
    DEFAULT_UAV_MODEL_NAME,
    GROUND_TRUTH_TOPIC,
    UAV_GROUND_TRUTH_TOPIC,
    finite,
    load_ros_modules,
    stamp_seconds,
)


@dataclass(frozen=True)
class PhysicalDeckTruth:
    receipt_time_s: float
    header_time_s: float
    east_m: float
    north_m: float
    velocity_north_mps: float
    velocity_east_mps: float


@dataclass(frozen=True)
class PhysicalUavTruth:
    receipt_time_s: float
    header_time_s: float
    east_m: float
    north_m: float
    velocity_north_mps: float
    velocity_east_mps: float


@dataclass(frozen=True)
class RelativePhysicalTruth:
    receipt_time_s: float
    relative_north_m: float
    relative_east_m: float
    relative_velocity_north_mps: float
    relative_velocity_east_mps: float
    horizontal_error_m: float
    relative_speed_mps: float


def _interpolate_scalar(a: float, b: float, ratio: float) -> float:
    return (1.0 - ratio) * a + ratio * b


def _interpolate_by_receipt(samples: Sequence[Any], time_s: float) -> Any | None:
    if not samples or time_s < samples[0].receipt_time_s or time_s > samples[-1].receipt_time_s:
        return None
    times = [sample.receipt_time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].receipt_time_s - time_s) <= 1.0e-9:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    lower = samples[upper - 1]
    higher = samples[upper]
    span = higher.receipt_time_s - lower.receipt_time_s
    if span <= 0.0:
        return None
    ratio = (time_s - lower.receipt_time_s) / span
    if isinstance(lower, PhysicalDeckTruth):
        return PhysicalDeckTruth(
            time_s,
            _interpolate_scalar(lower.header_time_s, higher.header_time_s, ratio),
            _interpolate_scalar(lower.east_m, higher.east_m, ratio),
            _interpolate_scalar(lower.north_m, higher.north_m, ratio),
            _interpolate_scalar(
                lower.velocity_north_mps, higher.velocity_north_mps, ratio
            ),
            _interpolate_scalar(
                lower.velocity_east_mps, higher.velocity_east_mps, ratio
            ),
        )
    return PhysicalUavTruth(
        time_s,
        _interpolate_scalar(lower.header_time_s, higher.header_time_s, ratio),
        _interpolate_scalar(lower.east_m, higher.east_m, ratio),
        _interpolate_scalar(lower.north_m, higher.north_m, ratio),
        _interpolate_scalar(lower.velocity_north_mps, higher.velocity_north_mps, ratio),
        _interpolate_scalar(lower.velocity_east_mps, higher.velocity_east_mps, ratio),
    )


def with_uav_finite_difference_velocity(
    raw: Sequence[tuple[float, float, float, float]],
) -> list[PhysicalUavTruth]:
    """Compute centered UAV GT velocity using simulation header time, not receipt time.

    Each raw row is `(receipt_time_s, header_time_s, east_m, north_m)`.
    Duplicate header stamps retain the latest receipt-time row.
    """

    unique = {row[1]: row for row in raw if finite(row)}
    ordered = [unique[time_s] for time_s in sorted(unique)]
    if len(ordered) < 2:
        return []
    output: list[PhysicalUavTruth] = []
    for index, sample in enumerate(ordered):
        lower = ordered[max(0, index - 1)]
        upper = ordered[min(len(ordered) - 1, index + 1)]
        dt_s = upper[1] - lower[1]
        if dt_s <= 0.0:
            continue
        velocity_east = (upper[2] - lower[2]) / dt_s
        velocity_north = (upper[3] - lower[3]) / dt_s
        if not finite((velocity_north, velocity_east)):
            continue
        output.append(
            PhysicalUavTruth(
                receipt_time_s=sample[0],
                header_time_s=sample[1],
                east_m=sample[2],
                north_m=sample[3],
                velocity_north_mps=velocity_north,
                velocity_east_mps=velocity_east,
            )
        )
    output.sort(key=lambda sample: sample.receipt_time_s)
    return output


def load_physical_truth(
    bag: Path, uav_model_name: str = DEFAULT_UAV_MODEL_NAME
) -> tuple[list[PhysicalDeckTruth], list[PhysicalUavTruth]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {GROUND_TRUTH_TOPIC, UAV_GROUND_TRUTH_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"{bag}: missing physical Ground Truth topics {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    deck: list[PhysicalDeckTruth] = []
    raw_uav: list[tuple[float, float, float, float]] = []
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        receipt_time_s = timestamp_ns * 1.0e-9
        if topic == GROUND_TRUTH_TOPIC:
            pose = message.pose.pose.position
            twist = message.twist.twist.linear
            values = (
                receipt_time_s,
                stamp_seconds(message.header.stamp),
                pose.x,
                pose.y,
                twist.x,
                twist.y,
            )
            if not finite(values):
                continue
            deck.append(
                PhysicalDeckTruth(
                    receipt_time_s=receipt_time_s,
                    header_time_s=values[1],
                    east_m=float(pose.x),
                    north_m=float(pose.y),
                    velocity_north_mps=float(twist.y),
                    velocity_east_mps=float(twist.x),
                )
            )
        else:
            if message.child_frame_id != uav_model_name + "/base_link":
                continue
            pose = message.pose.pose.position
            row = (
                receipt_time_s,
                stamp_seconds(message.header.stamp),
                float(pose.x),
                float(pose.y),
            )
            if finite(row):
                raw_uav.append(row)

    deck.sort(key=lambda sample: sample.receipt_time_s)
    uav = with_uav_finite_difference_velocity(raw_uav)
    if not deck or not uav:
        raise RuntimeError(f"{bag}: no usable deck/UAV physical Ground Truth")
    return deck, uav


def physical_relative_truth(
    deck: Sequence[PhysicalDeckTruth],
    uav: Sequence[PhysicalUavTruth],
    receipt_time_s: float,
) -> RelativePhysicalTruth | None:
    deck_sample = _interpolate_by_receipt(deck, receipt_time_s)
    uav_sample = _interpolate_by_receipt(uav, receipt_time_s)
    if deck_sample is None or uav_sample is None:
        return None
    relative_north = deck_sample.north_m - uav_sample.north_m
    relative_east = deck_sample.east_m - uav_sample.east_m
    relative_velocity_north = (
        deck_sample.velocity_north_mps - uav_sample.velocity_north_mps
    )
    relative_velocity_east = (
        deck_sample.velocity_east_mps - uav_sample.velocity_east_mps
    )
    horizontal_error = math.hypot(relative_north, relative_east)
    relative_speed = math.hypot(relative_velocity_north, relative_velocity_east)
    if not finite((horizontal_error, relative_speed)):
        return None
    return RelativePhysicalTruth(
        receipt_time_s,
        relative_north,
        relative_east,
        relative_velocity_north,
        relative_velocity_east,
        horizontal_error,
        relative_speed,
    )
