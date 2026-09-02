#!/usr/bin/env python3
"""Audit recorded causal PX4 rotational sources for historical relative-attitude work."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
from typing import Any, Iterable, Sequence

from evaluate_deck_motion_shadow import load_ros_modules, resolve_bag_uri

KNOWN_ROTATIONAL_TOPICS = {
    "/fmu/out/vehicle_odometry": "vehicle_odometry_baseline",
    "/fmu/out/vehicle_attitude": "orientation",
    "/fmu/out/vehicle_angular_velocity": "angular_rate_or_gyro",
    "/fmu/out/sensor_combined": "angular_rate_or_gyro",
}
MIN_RATE_HZ = 20.0
MIN_VALID_TIMESTAMP_COVERAGE = 0.99

PROVENANCE_MISMATCH = "RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_AUDIT_PROVENANCE_MISMATCH"
ORIENTATION_AVAILABLE = "RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION"
RATE_AVAILABLE = "RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_RATE_SOURCE_AVAILABLE_FOR_QUALIFICATION"
PRESENT_NOT_QUALIFIED = "RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_PRESENT_BUT_NOT_CAUSALLY_QUALIFIED"
ALTERNATE_NOT_RECORDED = "RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED"


@dataclass(frozen=True)
class SourceSpec:
    topic: str
    ros_type: str
    source_class: str
    timestamp_field: str
    payload_field: str
    quaternion_field: str | None
    frame_semantics: str
    alternate: bool


def parse_recorder_topics(script_text: str) -> list[str]:
    match = re.search(r"declare\s+-a\s+bag_topics=\((.*?)\n\s*\)", script_text, flags=re.DOTALL)
    if match is None:
        raise ValueError("could not locate static bag_topics array")
    topics = []
    for line in match.group(1).splitlines():
        stripped = line.strip()
        if stripped.startswith("/"):
            topics.append(stripped.split()[0])
    if not topics:
        raise ValueError("static bag_topics array is empty")
    return topics


def classify_source_spec(topic: str, ros_type: str) -> SourceSpec | None:
    type_name = ros_type.rsplit("/", 1)[-1].lower()
    topic_lower = topic.lower()
    if type_name == "vehicleodometry" or "vehicle_odometry" in topic_lower:
        return SourceSpec(
            topic,
            ros_type,
            "vehicle_odometry_baseline",
            "timestamp_sample",
            "angular_velocity",
            "q",
            "q: body FRD -> pose frame; require POSE_FRAME_NED; angular_velocity: body-fixed FRD rad/s",
            False,
        )
    if type_name == "vehicleattitude" or "vehicle_attitude" in topic_lower:
        return SourceSpec(
            topic,
            ros_type,
            "orientation",
            "timestamp_sample",
            "q",
            "q",
            "Hamilton wxyz quaternion rotating FRD body frame to NED earth frame",
            True,
        )
    if type_name == "vehicleangularvelocity" or "vehicle_angular_velocity" in topic_lower:
        return SourceSpec(
            topic,
            ros_type,
            "angular_rate_or_gyro",
            "timestamp_sample",
            "xyz",
            None,
            "bias-corrected angular velocity about FRD body XYZ axes in rad/s",
            True,
        )
    if type_name == "sensorcombined" or "sensor_combined" in topic_lower:
        return SourceSpec(
            topic,
            ros_type,
            "angular_rate_or_gyro",
            "timestamp",
            "gyro_rad",
            None,
            "average angular rate measured in FRD body XYZ axes in rad/s",
            True,
        )
    if topic.startswith("/fmu/out/") and (
        "attitude" in type_name
        or "angularvelocity" in type_name
        or "angular_velocity" in topic_lower
        or "gyro" in type_name
        or "gyro" in topic_lower
    ):
        return SourceSpec(
            topic,
            ros_type,
            "unknown_rotational",
            "timestamp_sample",
            "",
            None,
            "",
            True,
        )
    return None


def _finite_values(values: Iterable[Any]) -> bool:
    try:
        sequence = [float(value) for value in values]
    except (TypeError, ValueError):
        return False
    return bool(sequence) and all(math.isfinite(value) for value in sequence)


def quaternion_valid(values: Sequence[Any]) -> bool:
    if len(values) != 4 or not _finite_values(values):
        return False
    norm = math.sqrt(sum(float(value) * float(value) for value in values))
    return norm > 1.0e-9


def percentile(values: Sequence[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = fraction * (len(ordered) - 1)
    lower = int(math.floor(index))
    upper = int(math.ceil(index))
    if lower == upper:
        return ordered[lower]
    ratio = index - lower
    return ordered[lower] + ratio * (ordered[upper] - ordered[lower])


def summarize_source_messages(spec: SourceSpec, messages: Sequence[Any]) -> dict[str, Any]:
    sample_timestamps_us: list[int] = []
    nonpositive_timestamp_count = 0
    nonfinite_payload_count = 0
    invalid_quaternion_count = 0
    reset_distribution: dict[str, int] = {}

    for message in messages:
        raw_timestamp = getattr(message, spec.timestamp_field, 0)
        timestamp_us = int(raw_timestamp) if raw_timestamp is not None else 0
        if timestamp_us <= 0:
            nonpositive_timestamp_count += 1
        else:
            sample_timestamps_us.append(timestamp_us)

        if spec.source_class == "vehicle_odometry_baseline":
            payload = getattr(message, "angular_velocity", ())
            quaternion = getattr(message, "q", ())
            if not _finite_values(payload):
                nonfinite_payload_count += 1
            if not quaternion_valid(quaternion):
                invalid_quaternion_count += 1
            reset_value = getattr(message, "reset_counter", None)
        elif spec.quaternion_field is not None:
            quaternion = getattr(message, spec.quaternion_field, ())
            if not _finite_values(quaternion):
                nonfinite_payload_count += 1
            if not quaternion_valid(quaternion):
                invalid_quaternion_count += 1
            reset_value = getattr(message, "quat_reset_counter", None)
        elif spec.payload_field:
            payload = getattr(message, spec.payload_field, ())
            if not _finite_values(payload):
                nonfinite_payload_count += 1
            reset_value = getattr(message, "gyro_calibration_count", None)
        else:
            nonfinite_payload_count += 1
            reset_value = None

        if reset_value is not None:
            key = str(int(reset_value))
            reset_distribution[key] = reset_distribution.get(key, 0) + 1

    monotonicity_violations = sum(
        1 for first, second in zip(sample_timestamps_us, sample_timestamps_us[1:]) if second < first
    )
    positive_periods_s = [
        (second - first) * 1.0e-6
        for first, second in zip(sample_timestamps_us, sample_timestamps_us[1:])
        if second > first
    ]
    p50_period_s = percentile(positive_periods_s, 0.50)
    p95_period_s = percentile(positive_periods_s, 0.95)
    rate_hz = 1.0 / p50_period_s if p50_period_s is not None and p50_period_s > 0.0 else None
    count = len(messages)
    timestamp_coverage = len(sample_timestamps_us) / count if count else 0.0
    finite_coverage = (count - nonfinite_payload_count) / count if count else 0.0
    quaternion_coverage = (
        (count - invalid_quaternion_count) / count
        if count and spec.quaternion_field is not None
        else None
    )
    diagnostics = {
        "topic": spec.topic,
        "ros_type": spec.ros_type,
        "source_class": spec.source_class,
        "alternate": spec.alternate,
        "timestamp_field": spec.timestamp_field,
        "payload_field": spec.payload_field,
        "quaternion_field": spec.quaternion_field,
        "frame_semantics": spec.frame_semantics,
        "message_count": count,
        "valid_sample_timestamp_count": len(sample_timestamps_us),
        "valid_sample_timestamp_coverage": timestamp_coverage,
        "nonpositive_sample_timestamp_count": nonpositive_timestamp_count,
        "sample_time_monotonicity_violation_count": monotonicity_violations,
        "first_sample_timestamp_us": sample_timestamps_us[0] if sample_timestamps_us else None,
        "last_sample_timestamp_us": sample_timestamps_us[-1] if sample_timestamps_us else None,
        "sample_period_p50_s": p50_period_s,
        "sample_period_p95_s": p95_period_s,
        "approximate_rate_hz": rate_hz,
        "nonfinite_rotational_payload_count": nonfinite_payload_count,
        "finite_rotational_payload_coverage": finite_coverage,
        "invalid_quaternion_count": invalid_quaternion_count,
        "valid_quaternion_coverage": quaternion_coverage,
        "reset_or_calibration_distribution": reset_distribution,
    }
    diagnostics["eligibility_gates"] = technical_eligibility_gates(diagnostics)
    diagnostics["technically_eligible"] = all(diagnostics["eligibility_gates"].values())
    return diagnostics


def technical_eligibility_gates(diagnostics: dict[str, Any]) -> dict[str, bool]:
    rate_hz = diagnostics.get("approximate_rate_hz")
    quaternion_coverage = diagnostics.get("valid_quaternion_coverage")
    quaternion_required = diagnostics.get("quaternion_field") is not None
    return {
        "messages_present": int(diagnostics.get("message_count", 0)) > 0,
        "timestamp_coverage": float(diagnostics.get("valid_sample_timestamp_coverage", 0.0))
        >= MIN_VALID_TIMESTAMP_COVERAGE - 1.0e-12,
        "sample_time_monotonic": int(diagnostics.get("sample_time_monotonicity_violation_count", 0)) == 0,
        "finite_payload": float(diagnostics.get("finite_rotational_payload_coverage", 0.0)) >= 1.0 - 1.0e-12,
        "quaternion_valid": (not quaternion_required)
        or (quaternion_coverage is not None and float(quaternion_coverage) >= 1.0 - 1.0e-12),
        "rate": rate_hz is not None and float(rate_hz) >= MIN_RATE_HZ - 1.0e-12,
        "frame_semantics": bool(diagnostics.get("frame_semantics")),
    }


def classify_audit(provenance_ok: bool, diagnostics: Sequence[dict[str, Any]]) -> str:
    if not provenance_ok:
        return PROVENANCE_MISMATCH
    alternate = [item for item in diagnostics if item.get("alternate")]
    eligible_orientation = [
        item for item in alternate if item.get("source_class") == "orientation" and item.get("technically_eligible")
    ]
    if eligible_orientation:
        return ORIENTATION_AVAILABLE
    eligible_rate = [
        item
        for item in alternate
        if item.get("source_class") == "angular_rate_or_gyro" and item.get("technically_eligible")
    ]
    if eligible_rate:
        return RATE_AVAILABLE
    if alternate:
        return PRESENT_NOT_QUALIFIED
    return ALTERNATE_NOT_RECORDED


def audit(episode_root: Path, recorder_script: Path) -> dict[str, Any]:
    recorder_topics = parse_recorder_topics(recorder_script.read_text(encoding="utf-8"))
    configured_rotational = [topic for topic in recorder_topics if topic in KNOWN_ROTATIONAL_TOPICS]

    bag_path = resolve_bag_uri(episode_root / "bag")
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    specs = {
        topic: spec
        for topic, ros_type in topic_types.items()
        if (spec := classify_source_spec(topic, ros_type)) is not None
    }
    message_types = {topic: get_message(spec.ros_type) for topic, spec in specs.items()}
    all_topic_counts = {topic: 0 for topic in topic_types}
    candidate_messages: dict[str, list[Any]] = {topic: [] for topic in specs}
    while reader.has_next():
        topic, serialized, _bag_timestamp_ns = reader.read_next()
        all_topic_counts[topic] = all_topic_counts.get(topic, 0) + 1
        if topic in message_types:
            candidate_messages[topic].append(deserialize_message(serialized, message_types[topic]))

    diagnostics = [
        summarize_source_messages(specs[topic], candidate_messages[topic]) for topic in sorted(specs)
    ]
    actual_rotational_topics = [item["topic"] for item in diagnostics]
    configured_but_missing = sorted(set(configured_rotational) - set(actual_rotational_topics))
    bag_only_rotational = sorted(set(actual_rotational_topics) - set(configured_rotational))
    provenance_ok = "/fmu/out/vehicle_odometry" in recorder_topics and any(
        item["topic"] == "/fmu/out/vehicle_odometry" for item in diagnostics
    )
    conclusion = classify_audit(provenance_ok, diagnostics)
    eligible_independent = [
        item["topic"] for item in diagnostics if item.get("alternate") and item.get("technically_eligible")
    ]
    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "frozen_parameters": {
            "minimum_rate_hz": MIN_RATE_HZ,
            "minimum_valid_timestamp_coverage": MIN_VALID_TIMESTAMP_COVERAGE,
        },
        "recorder_contract": {
            "script": str(recorder_script),
            "configured_rotational_topics": configured_rotational,
            "known_rotational_topic_configuration": {
                topic: topic in recorder_topics for topic in KNOWN_ROTATIONAL_TOPICS
            },
        },
        "bag_inventory": {
            "topic_count": len(topic_types),
            "topic_message_counts": all_topic_counts,
            "actual_rotational_topics": actual_rotational_topics,
            "configured_but_missing_rotational_topics": configured_but_missing,
            "bag_only_rotational_topics": bag_only_rotational,
        },
        "rotational_source_diagnostics": diagnostics,
        "eligible_independent_sources": eligible_independent,
        "provenance_ok": provenance_ok,
        "ground_truth_accessed": False,
        "held_out_accessed": False,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    parser.add_argument(
        "--recorder-script",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "scripts" / "start_sitl.sh",
    )
    args = parser.parse_args()
    result = audit(args.episode, args.recorder_script)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 2 if result["conclusion"] == PROVENANCE_MISMATCH else 0


if __name__ == "__main__":
    raise SystemExit(main())
