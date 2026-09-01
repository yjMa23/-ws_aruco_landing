#!/usr/bin/env python3
"""Validate raw-camera evidence captured by start_sitl.sh --record-camera-debug."""
from __future__ import annotations

import argparse
import bisect
import json
import math
from pathlib import Path
from typing import Any, Sequence

from evaluate_deck_motion_shadow import load_ros_modules, stamp_seconds

RAW_IMAGE_TOPIC = "/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image"
CAMERA_INFO_TOPIC = "/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/camera_info"
DEBUG_IMAGE_TOPIC = "/aruco/debug_image"
PAIRING_TOLERANCE_S = 0.05
MIN_CAMERA_INFO_COVERAGE = 0.99
MIN_DEBUG_IMAGE_COVERAGE = 0.95
MIN_RAW_IMAGE_RATE_HZ = 20.0
TIME_EPSILON_S = 1.0e-12

PASS = "RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_PASS"
FAIL = "RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL"


def percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(float(value) for value in values)
    position = probability * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    fraction = position - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


def numeric_summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def stamp_sequence_diagnostics(times: Sequence[float]) -> dict[str, Any]:
    finite = [float(value) for value in times if math.isfinite(float(value))]
    invalid_count = len(times) - len(finite)
    nonpositive_count = sum(1 for value in finite if value <= 0.0)
    backward_count = 0
    duplicate_count = 0
    for previous, current in zip(finite, finite[1:]):
        delta = current - previous
        if delta < -TIME_EPSILON_S:
            backward_count += 1
        elif abs(delta) <= TIME_EPSILON_S:
            duplicate_count += 1
    duration_s = finite[-1] - finite[0] if len(finite) >= 2 else 0.0
    effective_rate_hz = (
        (len(finite) - 1) / duration_s if len(finite) >= 2 and duration_s > 0.0 else None
    )
    return {
        "count": len(times),
        "finite_count": len(finite),
        "invalid_count": invalid_count,
        "nonpositive_count": nonpositive_count,
        "backward_count": backward_count,
        "duplicate_count": duplicate_count,
        "first_stamp_s": finite[0] if finite else None,
        "last_stamp_s": finite[-1] if finite else None,
        "duration_s": duration_s if finite else None,
        "effective_rate_hz": effective_rate_hz,
        "pass": bool(
            len(times) > 0
            and invalid_count == 0
            and nonpositive_count == 0
            and backward_count == 0
        ),
    }


def nearest_pairing_diagnostics(
    reference_times: Sequence[float],
    candidate_times: Sequence[float],
    tolerance_s: float = PAIRING_TOLERANCE_S,
) -> dict[str, Any]:
    if not math.isfinite(tolerance_s) or tolerance_s < 0.0:
        raise ValueError("pairing tolerance must be finite and nonnegative")
    candidates = sorted(
        float(value) for value in candidate_times if math.isfinite(float(value))
    )
    paired_dts: list[float] = []
    missing_count = 0
    for raw_reference in reference_times:
        reference = float(raw_reference)
        if not math.isfinite(reference) or not candidates:
            missing_count += 1
            continue
        upper = bisect.bisect_left(candidates, reference)
        indices: list[int] = []
        if upper < len(candidates):
            indices.append(upper)
        if upper > 0:
            indices.append(upper - 1)
        if not indices:
            missing_count += 1
            continue
        best = min(indices, key=lambda index: abs(candidates[index] - reference))
        delta = abs(candidates[best] - reference)
        if delta <= tolerance_s + TIME_EPSILON_S:
            paired_dts.append(delta)
        else:
            missing_count += 1
    count = len(reference_times)
    return {
        "reference_count": count,
        "candidate_count": len(candidate_times),
        "paired_count": len(paired_dts),
        "missing_count": missing_count,
        "coverage": len(paired_dts) / count if count else 0.0,
        "absolute_dt_s": numeric_summary(paired_dts),
        "tolerance_s": tolerance_s,
    }


def classify_capture(
    image_sequence: dict[str, Any],
    camera_info_sequence: dict[str, Any],
    debug_sequence: dict[str, Any],
    camera_info_pairing: dict[str, Any],
    debug_pairing: dict[str, Any],
) -> tuple[str, dict[str, bool]]:
    image_rate = image_sequence.get("effective_rate_hz")
    gates = {
        "raw_image_sequence": bool(image_sequence.get("pass")),
        "camera_info_sequence": bool(camera_info_sequence.get("pass")),
        "debug_image_sequence": bool(debug_sequence.get("pass")),
        "raw_image_rate": bool(
            image_rate is not None and float(image_rate) >= MIN_RAW_IMAGE_RATE_HZ - 1.0e-12
        ),
        "camera_info_pairing": bool(
            float(camera_info_pairing.get("coverage", 0.0))
            >= MIN_CAMERA_INFO_COVERAGE - 1.0e-12
        ),
        "debug_image_pairing": bool(
            float(debug_pairing.get("coverage", 0.0))
            >= MIN_DEBUG_IMAGE_COVERAGE - 1.0e-12
        ),
    }
    return (PASS if all(gates.values()) else FAIL), gates


def load_header_times(bag_path: Path) -> tuple[dict[str, list[float]], list[str]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = (RAW_IMAGE_TOPIC, CAMERA_INFO_TOPIC, DEBUG_IMAGE_TOPIC)
    missing = [topic for topic in required if topic not in topic_types]
    message_types = {
        topic: get_message(topic_types[topic]) for topic in required if topic in topic_types
    }
    times = {topic: [] for topic in required}
    while reader.has_next():
        topic, serialized, _timestamp_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        times[topic].append(stamp_seconds(message.header.stamp))
    return times, missing


def evaluate_bag(bag_path: Path) -> dict[str, Any]:
    times, missing_topics = load_header_times(bag_path)
    image_sequence = stamp_sequence_diagnostics(times[RAW_IMAGE_TOPIC])
    info_sequence = stamp_sequence_diagnostics(times[CAMERA_INFO_TOPIC])
    debug_sequence = stamp_sequence_diagnostics(times[DEBUG_IMAGE_TOPIC])
    info_pairing = nearest_pairing_diagnostics(
        times[RAW_IMAGE_TOPIC], times[CAMERA_INFO_TOPIC]
    )
    debug_pairing = nearest_pairing_diagnostics(
        times[RAW_IMAGE_TOPIC], times[DEBUG_IMAGE_TOPIC]
    )
    conclusion, gates = classify_capture(
        image_sequence, info_sequence, debug_sequence, info_pairing, debug_pairing
    )
    return {
        "schema_version": 1,
        "bag": str(bag_path),
        "ground_truth_usage": "none",
        "topics": {
            "raw_image": RAW_IMAGE_TOPIC,
            "camera_info": CAMERA_INFO_TOPIC,
            "debug_image": DEBUG_IMAGE_TOPIC,
        },
        "missing_topics": missing_topics,
        "gate_thresholds": {
            "pairing_tolerance_s": PAIRING_TOLERANCE_S,
            "minimum_camera_info_coverage": MIN_CAMERA_INFO_COVERAGE,
            "minimum_debug_image_coverage": MIN_DEBUG_IMAGE_COVERAGE,
            "minimum_raw_image_rate_hz": MIN_RAW_IMAGE_RATE_HZ,
        },
        "raw_image_sequence": image_sequence,
        "camera_info_sequence": info_sequence,
        "debug_image_sequence": debug_sequence,
        "raw_image_to_camera_info": info_pairing,
        "raw_image_to_debug_image": debug_pairing,
        "gates": gates,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    args = parser.parse_args()
    if not (args.bag / "metadata.yaml").is_file():
        raise FileNotFoundError(f"missing rosbag metadata: {args.bag / 'metadata.yaml'}")
    result = evaluate_bag(args.bag)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["conclusion"] == PASS else 2


if __name__ == "__main__":
    raise SystemExit(main())
