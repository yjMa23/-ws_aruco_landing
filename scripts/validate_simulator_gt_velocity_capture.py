#!/usr/bin/env python3
"""Validate simulator-native UAV Ground-Truth odometry capture evidence."""
from __future__ import annotations

import argparse
import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from evaluate_deck_motion_shadow import (
    evaluate as evaluate_shadow,
    load_ros_modules,
    percentile,
    resolve_bag_uri,
    stamp_seconds,
)
from evaluate_dynamic_landing_window_truth_gate import evaluate_episode as evaluate_dynamic_truth

GT_TOPIC = "/simulation/uav/ground_truth_odometry"
RAW_IMAGE_TOPIC = "/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image"
EXPECTED_FRAME = "world"
EXPECTED_CHILD = "x500_mono_cam_down_0/base_link"
MAX_DERIVATIVE_SPAN_S = 0.030
MIN_SOURCE_RATE_HZ = 50.0
MAX_PERIOD_P95_S = 0.025
MIN_VISUAL_COVERAGE = 0.99
LINEAR_RMSE_GATE_MPS = 0.05
LINEAR_P95_GATE_MPS = 0.10
ANGULAR_RMSE_GATE_RADPS = 0.05
ANGULAR_P95_GATE_RADPS = 0.10
WORST_BLOCK_LINEAR_RMSE_GATE_MPS = 0.08
BLOCK_COUNT = 5
TIME_TOLERANCE_S = 1.0e-12

CONTRACT_SUPPORTED = (
    "EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING"
)
CONTRACT_NOT_SUPPORTED = "EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED"


@dataclass(frozen=True)
class PoseSample:
    time_s: float
    position: np.ndarray
    rotation: np.ndarray


@dataclass(frozen=True)
class DerivativeSample:
    linear_velocity: np.ndarray
    angular_velocity: np.ndarray


@dataclass(frozen=True)
class OdomSample:
    time_s: float
    position: np.ndarray
    rotation: np.ndarray
    linear_raw: np.ndarray
    angular_raw: np.ndarray
    frame_id: str
    child_frame_id: str


def _finite(values: Sequence[float]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def quaternion_to_rotation_xyzw(values: Sequence[float]) -> np.ndarray:
    x, y, z, w = (float(value) for value in values)
    if not _finite((x, y, z, w)):
        raise ValueError("quaternion must be finite")
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1.0e-12:
        raise ValueError("quaternion norm is too small")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def so3_log(rotation: np.ndarray) -> np.ndarray:
    value = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    cosine = min(1.0, max(-1.0, (float(np.trace(value)) - 1.0) * 0.5))
    angle = math.acos(cosine)
    vee = 0.5 * np.array(
        [value[2, 1] - value[1, 2], value[0, 2] - value[2, 0], value[1, 0] - value[0, 1]],
        dtype=np.float64,
    )
    if angle <= 1.0e-9:
        return vee
    sine = math.sin(angle)
    if abs(sine) <= 1.0e-12:
        raise ValueError("SO(3) logarithm singular")
    return vee * (angle / sine)


def central_pose_derivative(
    lower: PoseSample, current: PoseSample, upper: PoseSample
) -> DerivativeSample | None:
    if not (lower.time_s < current.time_s < upper.time_s):
        return None
    span = upper.time_s - lower.time_s
    if span <= 0.0 or span > MAX_DERIVATIVE_SPAN_S + TIME_TOLERANCE_S:
        return None
    linear = (np.asarray(upper.position) - np.asarray(lower.position)) / span
    try:
        angular_body = so3_log(np.asarray(lower.rotation).T @ np.asarray(upper.rotation)) / span
    except ValueError:
        return None
    if not np.all(np.isfinite(linear)) or not np.all(np.isfinite(angular_body)):
        return None
    return DerivativeSample(linear, angular_body)


def _rmse(values: Sequence[float]) -> float | None:
    if not values:
        return None
    array = np.asarray(values, dtype=np.float64)
    return float(math.sqrt(float(np.mean(array * array))))


def _summary(values: Sequence[float]) -> dict[str, Any]:
    if not values:
        return {"count": 0, "rmse": None, "p50": None, "p95": None, "max": None}
    array = [float(value) for value in values]
    return {
        "count": len(array),
        "rmse": _rmse(array),
        "p50": percentile(array, 0.50),
        "p95": percentile(array, 0.95),
        "max": max(array),
    }


def contract_gates(
    *,
    finite_ratio: float,
    source_rate_hz: float,
    period_p95_s: float,
    latest_coverage: float,
    bracket_coverage: float,
    semantic_pass: bool,
    linear_rmse: float,
    linear_p95: float,
    angular_rmse: float,
    angular_p95: float,
    block_count: int,
    worst_block_linear_rmse: float,
    safety_pass: bool,
    nondegenerate_linear: bool = True,
    nondegenerate_angular: bool = True,
) -> dict[str, bool]:
    return {
        "finite": finite_ratio >= 1.0,
        "nondegenerate_linear": bool(nondegenerate_linear),
        "nondegenerate_angular": bool(nondegenerate_angular),
        "source_rate": source_rate_hz >= MIN_SOURCE_RATE_HZ,
        "period_p95": period_p95_s <= MAX_PERIOD_P95_S,
        "latest_coverage": latest_coverage >= MIN_VISUAL_COVERAGE,
        "bracket_coverage": bracket_coverage >= MIN_VISUAL_COVERAGE,
        "semantic": bool(semantic_pass),
        "linear_rmse": linear_rmse <= LINEAR_RMSE_GATE_MPS,
        "linear_p95": linear_p95 <= LINEAR_P95_GATE_MPS,
        "angular_rmse": angular_rmse <= ANGULAR_RMSE_GATE_RADPS,
        "angular_p95": angular_p95 <= ANGULAR_P95_GATE_RADPS,
        "block_count": block_count == BLOCK_COUNT,
        "worst_block_linear_rmse": worst_block_linear_rmse <= WORST_BLOCK_LINEAR_RMSE_GATE_MPS,
        "safety": bool(safety_pass),
    }


def classify_contract(gates: dict[str, bool]) -> str:
    return CONTRACT_SUPPORTED if gates and all(gates.values()) else CONTRACT_NOT_SUPPORTED


def _load_capture(episode_root: Path) -> tuple[list[OdomSample], list[float]]:
    bag_root = episode_root / "bag" if (episode_root / "bag").exists() else episode_root
    bag_uri = resolve_bag_uri(bag_root)
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_uri), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    required = {GT_TOPIC, RAW_IMAGE_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError("missing GT velocity capture topics: " + ", ".join(sorted(missing)))
    types = {topic: get_message(topic_types[topic]) for topic in required}
    odometry: list[OdomSample] = []
    image_times: list[float] = []
    while reader.has_next():
        topic, serialized, _receipt_ns = reader.read_next()
        if topic not in types:
            continue
        message = deserialize_message(serialized, types[topic])
        if topic == RAW_IMAGE_TOPIC:
            image_times.append(stamp_seconds(message.header.stamp))
            continue
        pose = message.pose.pose
        twist = message.twist.twist
        raw_values = (
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w,
            twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z,
        )
        if not _finite(raw_values):
            rotation = np.full((3, 3), np.nan)
        else:
            rotation = quaternion_to_rotation_xyzw(raw_values[3:7])
        odometry.append(
            OdomSample(
                stamp_seconds(message.header.stamp),
                np.asarray(raw_values[0:3], dtype=np.float64),
                rotation,
                np.asarray(raw_values[7:10], dtype=np.float64),
                np.asarray(raw_values[10:13], dtype=np.float64),
                str(message.header.frame_id),
                str(message.child_frame_id),
            )
        )
    odometry.sort(key=lambda item: item.time_s)
    image_times.sort()
    return odometry, image_times


def _period_metrics(times: Sequence[float]) -> dict[str, Any]:
    periods = [b - a for a, b in zip(times, times[1:]) if b > a]
    duration = times[-1] - times[0] if len(times) >= 2 else 0.0
    rate = (len(times) - 1) / duration if duration > 0.0 else 0.0
    return {"rate_hz": rate, "period_s": _summary(periods)}


def _visual_coverage(gt_times: Sequence[float], image_times: Sequence[float]) -> dict[str, Any]:
    latest = 0
    bracket = 0
    ages: list[float] = []
    spans: list[float] = []
    for query in image_times:
        index = bisect.bisect_right(gt_times, query)
        if index > 0:
            latest += 1
            ages.append(query - gt_times[index - 1])
        if 0 < index < len(gt_times):
            bracket += 1
            spans.append(gt_times[index] - gt_times[index - 1])
    denominator = len(image_times)
    return {
        "image_count": denominator,
        "latest_coverage": latest / denominator if denominator else 0.0,
        "bracket_coverage": bracket / denominator if denominator else 0.0,
        "latest_age_s": _summary(ages),
        "bracket_span_s": _summary(spans),
    }


def _score_semantics(samples: Sequence[OdomSample]) -> dict[str, Any]:
    world_linear: list[float] = []
    body_linear: list[float] = []
    world_angular: list[float] = []
    body_angular: list[float] = []
    branch_linear_vectors: dict[str, list[float]] = {"world": [], "body": []}
    support_spans: list[float] = []
    for index in range(1, len(samples) - 1):
        lower, current, upper = samples[index - 1], samples[index], samples[index + 1]
        derivative = central_pose_derivative(
            PoseSample(lower.time_s, lower.position, lower.rotation),
            PoseSample(current.time_s, current.position, current.rotation),
            PoseSample(upper.time_s, upper.position, upper.rotation),
        )
        if derivative is None:
            continue
        if not (
            np.all(np.isfinite(current.linear_raw))
            and np.all(np.isfinite(current.angular_raw))
            and np.all(np.isfinite(current.rotation))
        ):
            continue
        support_spans.append(upper.time_s - lower.time_s)
        fd_world_linear = derivative.linear_velocity
        fd_body_angular = derivative.angular_velocity
        fd_world_angular = current.rotation @ fd_body_angular
        world_linear_error = float(np.linalg.norm(current.linear_raw - fd_world_linear))
        body_linear_error = float(
            np.linalg.norm(current.rotation @ current.linear_raw - fd_world_linear)
        )
        world_angular_error = float(np.linalg.norm(current.angular_raw - fd_world_angular))
        body_angular_error = float(np.linalg.norm(current.angular_raw - fd_body_angular))
        world_linear.append(world_linear_error)
        body_linear.append(body_linear_error)
        world_angular.append(world_angular_error)
        body_angular.append(body_angular_error)
        branch_linear_vectors["world"].append(world_linear_error)
        branch_linear_vectors["body"].append(body_linear_error)

    scores = {
        "world": {
            "linear": _summary(world_linear),
            "angular": _summary(world_angular),
        },
        "body": {
            "linear": _summary(body_linear),
            "angular": _summary(body_angular),
        },
    }
    passes: dict[str, bool] = {}
    for name, score in scores.items():
        passes[name] = bool(
            score["linear"]["rmse"] is not None
            and score["linear"]["rmse"] <= LINEAR_RMSE_GATE_MPS
            and score["linear"]["p95"] <= LINEAR_P95_GATE_MPS
            and score["angular"]["rmse"] <= ANGULAR_RMSE_GATE_RADPS
            and score["angular"]["p95"] <= ANGULAR_P95_GATE_RADPS
        )
    if passes["world"] and not passes["body"]:
        selected = "world"
    elif passes["body"] and not passes["world"]:
        selected = "body"
    elif passes["world"] and passes["body"]:
        world_total = float(scores["world"]["linear"]["rmse"]) + float(scores["world"]["angular"]["rmse"])
        body_total = float(scores["body"]["linear"]["rmse"]) + float(scores["body"]["angular"]["rmse"])
        selected = "world" if world_total <= body_total else "body"
    else:
        selected = None

    blocks: list[dict[str, Any]] = []
    if selected is not None and len(branch_linear_vectors[selected]) >= BLOCK_COUNT:
        index_blocks = np.array_split(np.arange(len(branch_linear_vectors[selected])), BLOCK_COUNT)
        for block_index, indices in enumerate(index_blocks):
            values = [branch_linear_vectors[selected][int(i)] for i in indices]
            blocks.append({"block": block_index, "count": len(values), "rmse": _rmse(values)})
    worst_block = max((float(item["rmse"]) for item in blocks if item["rmse"] is not None), default=math.inf)
    return {
        "selected_twist_frame": selected,
        "semantic_pass": selected is not None,
        "hypothesis_pass": passes,
        "scores": scores,
        "derivative_support_count": len(support_spans),
        "derivative_span_s": _summary(support_spans),
        "chronological_blocks": blocks,
        "worst_block_linear_rmse": worst_block,
    }


def evaluate_episode(episode_root: Path) -> dict[str, Any]:
    odometry, image_times = _load_capture(episode_root)
    if not odometry:
        raise RuntimeError("GT odometry topic contains no samples")
    gt_times = [item.time_s for item in odometry]
    finite_count = sum(
        1
        for item in odometry
        if _finite((*item.position, *item.linear_raw, *item.angular_raw))
        and np.all(np.isfinite(item.rotation))
    )
    finite_ratio = finite_count / len(odometry)
    frame_exact = all(
        item.frame_id == EXPECTED_FRAME and item.child_frame_id == EXPECTED_CHILD
        for item in odometry
    )
    monotonic = all(b > a for a, b in zip(gt_times, gt_times[1:]))
    period = _period_metrics(gt_times)
    visual = _visual_coverage(gt_times, image_times)
    semantic = _score_semantics(odometry)
    selected = semantic["selected_twist_frame"]
    selected_score = semantic["scores"].get(selected, {}) if selected is not None else {}
    linear_score = selected_score.get("linear", {})
    angular_score = selected_score.get("angular", {})

    linear_norms = [float(np.linalg.norm(item.linear_raw)) for item in odometry]
    angular_norms = [float(np.linalg.norm(item.angular_raw)) for item in odometry]
    nondegenerate_linear = max(linear_norms, default=0.0) > 1.0e-3
    nondegenerate_angular = max(angular_norms, default=0.0) > 1.0e-3

    bag_root = episode_root / "bag" if (episode_root / "bag").exists() else episode_root
    shadow = evaluate_shadow(bag_root, planar_board=True)
    dynamic = evaluate_dynamic_truth(bag_root)
    safety_pass = bool(
        shadow.get("safety_passed")
        and shadow.get("planar_board_passed")
        and dynamic.get("false_open_gate_passed")
    )
    safety_gates = shadow.get("safety_gates", {})
    safety_pass = bool(
        safety_pass
        and safety_gates.get("no_nav_land") is True
        and safety_gates.get("no_disarm") is True
    )

    gate_inputs_valid = bool(
        frame_exact
        and monotonic
        and linear_score.get("rmse") is not None
        and angular_score.get("rmse") is not None
        and period["period_s"]["p95"] is not None
    )
    gates = contract_gates(
        finite_ratio=finite_ratio,
        source_rate_hz=float(period["rate_hz"]),
        period_p95_s=float(period["period_s"]["p95"] or math.inf),
        latest_coverage=float(visual["latest_coverage"]),
        bracket_coverage=float(visual["bracket_coverage"]),
        semantic_pass=bool(semantic["semantic_pass"] and frame_exact and monotonic),
        linear_rmse=float(linear_score.get("rmse", math.inf)),
        linear_p95=float(linear_score.get("p95", math.inf)),
        angular_rmse=float(angular_score.get("rmse", math.inf)),
        angular_p95=float(angular_score.get("p95", math.inf)),
        block_count=len(semantic["chronological_blocks"]),
        worst_block_linear_rmse=float(semantic["worst_block_linear_rmse"]),
        safety_pass=safety_pass,
        nondegenerate_linear=nondegenerate_linear,
        nondegenerate_angular=nondegenerate_angular,
    ) if gate_inputs_valid else {"structural_inputs": False}

    return {
        "schema_version": 1,
        "episode": str(episode_root),
        "held_out_accessed": False,
        "runtime_source_accuracy_scored": False,
        "topic": GT_TOPIC,
        "raw_count": len(odometry),
        "finite_ratio": finite_ratio,
        "frame_exact": frame_exact,
        "timestamp_strictly_monotonic": monotonic,
        "source_timing": period,
        "visual_origin_coverage": visual,
        "twist_semantics": semantic,
        "nondegenerate_linear": nondegenerate_linear,
        "nondegenerate_angular": nondegenerate_angular,
        "safety": {
            "passed": safety_pass,
            "shadow_safety_passed": shadow.get("safety_passed"),
            "planar_board_passed": shadow.get("planar_board_passed"),
            "dynamic_false_open_gate_passed": dynamic.get("false_open_gate_passed"),
            "nav_land_count": shadow.get("counts", {}).get("nav_land"),
            "disarm_count": shadow.get("counts", {}).get("disarm"),
        },
        "gates": gates,
        "conclusion": classify_contract(gates),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    args = parser.parse_args()
    result = evaluate_episode(args.episode)
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["conclusion"] == CONTRACT_SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
