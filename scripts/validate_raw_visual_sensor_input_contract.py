#!/usr/bin/env python3
"""Validate irreducible raw visual sensor/runtime/config evidence for one episode."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

from evaluate_deck_motion_shadow import stamp_seconds
from validate_raw_visual_evidence_capture import (
    CAMERA_INFO_TOPIC,
    DEBUG_IMAGE_TOPIC,
    MIN_CAMERA_INFO_COVERAGE,
    MIN_RAW_IMAGE_RATE_HZ,
    PAIRING_TOLERANCE_S,
    RAW_IMAGE_TOPIC,
    load_ros_modules,
    nearest_pairing_diagnostics,
    stamp_sequence_diagnostics,
)

VEHICLE_ODOMETRY_TOPIC = "/fmu/out/vehicle_odometry"
POSE_TOPIC = "/aruco/pose"
PASS = "RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS"
FAIL = "RAW_VISUAL_SENSOR_INPUT_CONTRACT_FAIL"


def _zero_count(evaluation: dict[str, Any], key: str) -> bool:
    value = evaluation.get("counts", {}).get(key)
    return isinstance(value, int) and value == 0


def classify_sensor_input_contract(
    image_sequence: dict[str, Any],
    camera_info_sequence: dict[str, Any],
    camera_info_pairing: dict[str, Any],
    topic_counts: dict[str, int],
    config_status: dict[str, bool],
    manifest: dict[str, Any],
    evaluation: dict[str, Any],
) -> tuple[str, dict[str, bool]]:
    """Classify the frozen sensor-input evidence contract without derived debug gates."""
    image_rate = image_sequence.get("effective_rate_hz")
    gates = {
        "raw_image_sequence": bool(image_sequence.get("pass")),
        "camera_info_sequence": bool(camera_info_sequence.get("pass")),
        "raw_image_rate": bool(
            image_rate is not None and float(image_rate) >= MIN_RAW_IMAGE_RATE_HZ - 1.0e-12
        ),
        "camera_info_pairing": bool(
            float(camera_info_pairing.get("coverage", 0.0))
            >= MIN_CAMERA_INFO_COVERAGE - 1.0e-12
        ),
        "vehicle_odometry_present": topic_counts.get(VEHICLE_ODOMETRY_TOPIC, 0) > 0,
        "detector_config_present": bool(config_status.get("detector_config")),
        "controller_config_present": bool(config_status.get("controller_config")),
        "git_clean": manifest.get("git_dirty") is False,
        "safety_gate_passed": manifest.get("safety_passed") is True,
        "planar_gate_passed": manifest.get("planar_board_passed") is True,
        "gt_false_open_gate_passed": (
            manifest.get("dynamic_landing_window_truth_gate_passed") is True
        ),
        "no_descent_state": _zero_count(evaluation, "descent_state"),
        "no_contact": _zero_count(evaluation, "contact"),
        "no_nav_land": _zero_count(evaluation, "nav_land"),
        "no_disarm": _zero_count(evaluation, "disarm"),
    }
    return (PASS if all(gates.values()) else FAIL), gates


def load_bag_sensor_evidence(bag_path: Path) -> tuple[dict[str, list[float]], dict[str, int], list[str]]:
    """Read camera header times and mandatory/optional topic counts without Ground Truth."""
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    header_topics = (RAW_IMAGE_TOPIC, CAMERA_INFO_TOPIC)
    counted_topics = header_topics + (VEHICLE_ODOMETRY_TOPIC, DEBUG_IMAGE_TOPIC, POSE_TOPIC)
    missing = [topic for topic in header_topics + (VEHICLE_ODOMETRY_TOPIC,) if topic not in topic_types]
    message_types = {
        topic: get_message(topic_types[topic]) for topic in header_topics if topic in topic_types
    }
    times = {topic: [] for topic in header_topics}
    counts = {topic: 0 for topic in counted_topics}
    while reader.has_next():
        topic, serialized, _timestamp_ns = reader.read_next()
        if topic in counts:
            counts[topic] += 1
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        times[topic].append(stamp_seconds(message.header.stamp))
    return times, counts, missing


def _load_json(path: Path) -> dict[str, Any]:
    if not path.is_file():
        return {}
    with path.open("r", encoding="utf-8") as stream:
        value = json.load(stream)
    return value if isinstance(value, dict) else {}


def _nonempty_file(path: Path) -> bool:
    return path.is_file() and path.stat().st_size > 0


def evaluate_episode(episode: Path) -> dict[str, Any]:
    bag_path = episode / "bag"
    manifest_path = episode / "manifest.json"
    evaluation_path = episode / "evaluation.json"
    detector_config = episode / "detector_config.yaml"
    controller_config = episode / "controller_config.yaml"

    manifest = _load_json(manifest_path)
    evaluation = _load_json(evaluation_path)
    config_status = {
        "detector_config": _nonempty_file(detector_config),
        "controller_config": _nonempty_file(controller_config),
    }

    times, topic_counts, missing_topics = load_bag_sensor_evidence(bag_path)
    image_sequence = stamp_sequence_diagnostics(times[RAW_IMAGE_TOPIC])
    camera_info_sequence = stamp_sequence_diagnostics(times[CAMERA_INFO_TOPIC])
    camera_info_pairing = nearest_pairing_diagnostics(
        times[RAW_IMAGE_TOPIC], times[CAMERA_INFO_TOPIC], PAIRING_TOLERANCE_S
    )
    conclusion, gates = classify_sensor_input_contract(
        image_sequence,
        camera_info_sequence,
        camera_info_pairing,
        topic_counts,
        config_status,
        manifest,
        evaluation,
    )

    return {
        "schema_version": 1,
        "episode": str(episode),
        "bag": str(bag_path),
        "ground_truth_usage": "none; only precomputed safety/GT-false-open gate booleans are read",
        "topics": {
            "raw_image": RAW_IMAGE_TOPIC,
            "camera_info": CAMERA_INFO_TOPIC,
            "vehicle_odometry": VEHICLE_ODOMETRY_TOPIC,
            "optional_debug_image": DEBUG_IMAGE_TOPIC,
            "optional_pose": POSE_TOPIC,
        },
        "missing_mandatory_topics": missing_topics,
        "gate_thresholds": {
            "pairing_tolerance_s": PAIRING_TOLERANCE_S,
            "minimum_camera_info_coverage": MIN_CAMERA_INFO_COVERAGE,
            "minimum_raw_image_rate_hz": MIN_RAW_IMAGE_RATE_HZ,
            "debug_image_gate": None,
            "pose_gate": None,
        },
        "raw_image_sequence": image_sequence,
        "camera_info_sequence": camera_info_sequence,
        "raw_image_to_camera_info": camera_info_pairing,
        "topic_counts": topic_counts,
        "optional_diagnostics": {
            "debug_image_count": topic_counts.get(DEBUG_IMAGE_TOPIC, 0),
            "pose_count": topic_counts.get(POSE_TOPIC, 0),
            "mandatory_gate": False,
        },
        "config_status": config_status,
        "manifest_provenance": {
            "git_commit": manifest.get("git_commit"),
            "git_dirty": manifest.get("git_dirty"),
            "safety_passed": manifest.get("safety_passed"),
            "planar_board_passed": manifest.get("planar_board_passed"),
            "dynamic_landing_window_truth_gate_passed": manifest.get(
                "dynamic_landing_window_truth_gate_passed"
            ),
        },
        "safety_counts": {
            key: evaluation.get("counts", {}).get(key)
            for key in ("descent_state", "contact", "nav_land", "disarm")
        },
        "gates": gates,
        "conclusion": conclusion,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    if not (args.episode / "bag" / "metadata.yaml").is_file():
        raise FileNotFoundError(
            f"missing rosbag metadata: {args.episode / 'bag' / 'metadata.yaml'}"
        )
    result = evaluate_episode(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["conclusion"] == PASS else 2


if __name__ == "__main__":
    raise SystemExit(main())
