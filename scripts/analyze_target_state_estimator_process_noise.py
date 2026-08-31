#!/usr/bin/env python3
"""Replay TargetStateEstimator provenance and sweep only process acceleration noise.

Selection rule is pre-registered:
- fixed process-acceleration grid {0.5, 1.0, 1.5, 2.0, 3.0, 4.0} m/s^2;
- per-episode horizontal position P95 must be <= 0.15 m;
- outlier fraction may not exceed baseline by more than 0.01 absolute;
- among eligible candidates minimize worst-episode horizontal velocity P95;
- candidate is supported only if that worst P95 improves by at least 15% vs baseline.

Ground Truth is used offline only.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from evaluate_deck_motion_shadow import WORLD_ORIGIN, finite, load_ros_modules
from evaluate_horizontal_tracking import GeodeticPosition, world_enu_to_local_ned

PROVENANCE_TOPIC = "/landing/target_state_estimator/replay_provenance/update"
GROUND_TRUTH_TOPIC = "/simulation/deck/ground_truth"
LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position_v1"
PROCESS_NOISE_GRID = (0.5, 1.0, 1.5, 2.0, 3.0, 4.0)
POSITION_P95_LIMIT_M = 0.15
MAX_OUTLIER_FRACTION_INCREASE = 0.01
MIN_VELOCITY_P95_IMPROVEMENT = 0.15
TIME_TOLERANCE_S = 1.0e-6

STATUS_INITIALIZED = 0
STATUS_UPDATED = 1
STATUS_REINITIALIZED = 2
STATUS_REJECTED_INVALID_INPUT = 3
STATUS_REJECTED_NON_MONOTONIC_TIME = 4
STATUS_REJECTED_OUTLIER = 5


@dataclass(frozen=True)
class ReplayRecord:
    sequence: int
    receipt_time_s: float
    sample_time_s: float
    measurement: np.ndarray
    recorded_status: int
    recorded_estimate_valid: bool
    recorded_position: np.ndarray
    recorded_velocity: np.ndarray


@dataclass(frozen=True)
class TruthSample:
    time_s: float
    position: np.ndarray
    velocity: np.ndarray


def percentile(values: Sequence[float], probability: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = probability * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return float(ordered[lower])
    weight = position - lower
    return float(ordered[lower] * (1.0 - weight) + ordered[upper] * weight)


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "rmse": None, "mean": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "rmse": math.sqrt(sum(value * value for value in values) / len(values)),
        "mean": sum(values) / len(values),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def stamp_seconds(stamp: Any) -> float:
    return float(stamp.sec) + 1.0e-9 * float(stamp.nanosec)


def interpolate_truth(samples: Sequence[TruthSample], time_s: float) -> TruthSample | None:
    if not samples or time_s < samples[0].time_s or time_s > samples[-1].time_s:
        return None
    times = [sample.time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= TIME_TOLERANCE_S:
        return samples[upper]
    if upper == 0 or upper >= len(samples):
        return None
    before = samples[upper - 1]
    after = samples[upper]
    span = after.time_s - before.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - before.time_s) / span
    return TruthSample(
        time_s,
        before.position + ratio * (after.position - before.position),
        before.velocity + ratio * (after.velocity - before.velocity),
    )


class TargetEstimatorReplay:
    def __init__(self, process_accel_std: float) -> None:
        self.process_accel_std = process_accel_std
        self.measurement_horizontal_std = 0.08
        self.measurement_vertical_std = 0.12
        self.initial_position_std = 0.20
        self.initial_velocity_std = 1.0
        self.minimum_sample_dt = 0.001
        self.maximum_sample_dt = 0.50
        self.reinitialize_gap = 2.0
        self.innovation_gate = 5.0
        self.state = np.zeros(6, dtype=float)
        self.covariance = np.zeros((6, 6), dtype=float)
        self.state_time = 0.0
        self.initialized = False

    def initialize(self, position: np.ndarray, sample_time_s: float) -> None:
        self.state[:] = 0.0
        self.state[:3] = position
        self.covariance[:, :] = 0.0
        self.covariance[np.diag_indices(6)] = np.array([
            self.initial_position_std**2,
            self.initial_position_std**2,
            self.initial_position_std**2,
            self.initial_velocity_std**2,
            self.initial_velocity_std**2,
            self.initial_velocity_std**2,
        ])
        self.state_time = sample_time_s
        self.initialized = True

    def predict_in_place(self, dt_s: float) -> None:
        transition = np.eye(6)
        transition[:3, 3:] = dt_s * np.eye(3)
        q = np.zeros((6, 6), dtype=float)
        acceleration_variance = self.process_accel_std**2
        position_gain = 0.5 * dt_s * dt_s
        velocity_gain = dt_s
        for axis in range(3):
            q[axis, axis] = acceleration_variance * position_gain * position_gain
            q[axis, axis + 3] = acceleration_variance * position_gain * velocity_gain
            q[axis + 3, axis] = q[axis, axis + 3]
            q[axis + 3, axis + 3] = acceleration_variance * velocity_gain * velocity_gain
        self.state = transition @ self.state
        self.covariance = transition @ self.covariance @ transition.T + q
        self.covariance = 0.5 * (self.covariance + self.covariance.T)

    def update(self, position: np.ndarray, sample_time_s: float) -> tuple[int, np.ndarray, np.ndarray]:
        if not np.isfinite(position).all() or not math.isfinite(sample_time_s):
            return STATUS_REJECTED_INVALID_INPUT, self.state[:3].copy(), self.state[3:].copy()
        if not self.initialized:
            self.initialize(position, sample_time_s)
            return STATUS_INITIALIZED, self.state[:3].copy(), self.state[3:].copy()
        dt_s = sample_time_s - self.state_time
        if not math.isfinite(dt_s) or dt_s < self.minimum_sample_dt:
            return STATUS_REJECTED_NON_MONOTONIC_TIME, self.state[:3].copy(), self.state[3:].copy()
        if dt_s > self.reinitialize_gap:
            self.initialize(position, sample_time_s)
            return STATUS_REINITIALIZED, self.state[:3].copy(), self.state[3:].copy()
        remaining = dt_s
        while remaining > 0.0:
            step = min(remaining, self.maximum_sample_dt)
            self.predict_in_place(step)
            remaining = max(0.0, remaining - step)
        self.state_time = sample_time_s

        h = np.zeros((3, 6), dtype=float)
        h[:, :3] = np.eye(3)
        r = np.diag([
            self.measurement_horizontal_std**2,
            self.measurement_horizontal_std**2,
            self.measurement_vertical_std**2,
        ])
        innovation = position - h @ self.state
        s = h @ self.covariance @ h.T + r
        try:
            normalized = np.linalg.solve(s, innovation)
        except np.linalg.LinAlgError:
            return STATUS_REJECTED_INVALID_INPUT, self.state[:3].copy(), self.state[3:].copy()
        nis = float(innovation @ normalized)
        if not math.isfinite(nis) or nis > self.innovation_gate**2:
            return STATUS_REJECTED_OUTLIER, self.state[:3].copy(), self.state[3:].copy()
        gain = self.covariance @ h.T @ np.linalg.solve(s, np.eye(3))
        self.state = self.state + gain @ innovation
        identity = np.eye(6)
        correction = identity - gain @ h
        self.covariance = correction @ self.covariance @ correction.T + gain @ r @ gain.T
        self.covariance = 0.5 * (self.covariance + self.covariance.T)
        return STATUS_UPDATED, self.state[:3].copy(), self.state[3:].copy()


def load_bag(bag_path: Path) -> tuple[list[ReplayRecord], list[TruthSample]]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    required = {PROVENANCE_TOPIC, GROUND_TRUTH_TOPIC, LOCAL_POSITION_TOPIC}
    missing = required - topic_types.keys()
    if missing:
        raise RuntimeError(f"missing required topics: {sorted(missing)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in required}

    records: list[ReplayRecord] = []
    raw_truth: list[tuple[float, tuple[float, float, float], tuple[float, float, float]]] = []
    local_messages: list[Any] = []
    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == PROVENANCE_TOPIC:
            data = [float(value) for value in message.data]
            if len(data) != 14 or not finite(data):
                raise RuntimeError("invalid target-estimator provenance schema")
            records.append(
                ReplayRecord(
                    sequence=int(round(data[0])),
                    receipt_time_s=data[1],
                    sample_time_s=data[2],
                    measurement=np.asarray(data[3:6], dtype=float),
                    recorded_status=int(round(data[6])),
                    recorded_estimate_valid=bool(round(data[7])),
                    recorded_position=np.asarray(data[8:11], dtype=float),
                    recorded_velocity=np.asarray(data[11:14], dtype=float),
                )
            )
        elif topic == GROUND_TRUTH_TOPIC:
            position = message.pose.pose.position
            velocity = message.twist.twist.linear
            raw_truth.append(
                (
                    stamp_seconds(message.header.stamp),
                    (float(position.x), float(position.y), float(position.z)),
                    (float(velocity.y), float(velocity.x), -float(velocity.z)),
                )
            )
        else:
            local_messages.append(message)

    reference = next(
        (
            message for message in local_messages
            if bool(message.xy_global) and bool(message.z_global)
            and finite((message.ref_lat, message.ref_lon, message.ref_alt))
        ),
        None,
    )
    if reference is None:
        raise RuntimeError("no valid PX4 local geodetic reference")
    local_origin = GeodeticPosition(
        float(reference.ref_lat), float(reference.ref_lon), float(reference.ref_alt)
    )
    truth = [
        TruthSample(
            time_s,
            np.asarray(world_enu_to_local_ned(position, WORLD_ORIGIN, local_origin), dtype=float),
            np.asarray(velocity, dtype=float),
        )
        for time_s, position, velocity in raw_truth
    ]
    truth.sort(key=lambda sample: sample.time_s)
    records.sort(key=lambda record: record.sequence)
    if not records:
        raise RuntimeError("no target-estimator provenance records")
    for index, record in enumerate(records):
        if record.sequence != records[0].sequence + index:
            raise RuntimeError("target-estimator provenance sequence gap")
    return records, truth


def replay_metrics(records: Sequence[ReplayRecord], truth: Sequence[TruthSample], q: float) -> dict[str, Any]:
    estimator = TargetEstimatorReplay(q)
    position_errors: list[float] = []
    velocity_errors: list[float] = []
    status_counts: dict[int, int] = {}
    status_mismatch_count = 0
    recorded_position_max_abs_error = 0.0
    recorded_velocity_max_abs_error = 0.0
    truth_unavailable = 0
    for record in records:
        status, position, velocity = estimator.update(record.measurement, record.sample_time_s)
        status_counts[status] = status_counts.get(status, 0) + 1
        if abs(q - 1.0) <= 1.0e-12:
            if status != record.recorded_status:
                status_mismatch_count += 1
            if record.recorded_estimate_valid:
                recorded_position_max_abs_error = max(
                    recorded_position_max_abs_error,
                    float(np.max(np.abs(position - record.recorded_position))),
                )
                recorded_velocity_max_abs_error = max(
                    recorded_velocity_max_abs_error,
                    float(np.max(np.abs(velocity - record.recorded_velocity))),
                )
        sample_truth = interpolate_truth(truth, record.sample_time_s)
        if sample_truth is None:
            truth_unavailable += 1
            continue
        position_errors.append(float(np.linalg.norm(position[:2] - sample_truth.position[:2])))
        velocity_errors.append(float(np.linalg.norm(velocity[:2] - sample_truth.velocity[:2])))
    total = len(records)
    return {
        "process_acceleration_std_mps2": q,
        "record_count": total,
        "horizontal_position_error_m": summary(position_errors),
        "horizontal_velocity_error_mps": summary(velocity_errors),
        "outlier_count": status_counts.get(STATUS_REJECTED_OUTLIER, 0),
        "outlier_fraction": status_counts.get(STATUS_REJECTED_OUTLIER, 0) / total,
        "status_counts": {str(key): value for key, value in sorted(status_counts.items())},
        "truth_unavailable": truth_unavailable,
        "baseline_replay_equivalence": {
            "status_mismatch_count": status_mismatch_count,
            "recorded_position_max_abs_error": recorded_position_max_abs_error,
            "recorded_velocity_max_abs_error": recorded_velocity_max_abs_error,
        } if abs(q - 1.0) <= 1.0e-12 else None,
    }


def select_candidate(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    baseline = [episode["results"]["1.0"] for episode in episodes]
    baseline_worst_velocity_p95 = max(
        float(result["horizontal_velocity_error_mps"]["p95"]) for result in baseline
    )
    candidates: list[dict[str, Any]] = []
    for q in PROCESS_NOISE_GRID:
        key = str(q)
        per_episode = [episode["results"][key] for episode in episodes]
        position_ok = all(
            float(result["horizontal_position_error_m"]["p95"]) <= POSITION_P95_LIMIT_M
            for result in per_episode
        )
        outlier_ok = all(
            float(result["outlier_fraction"])
            <= float(base["outlier_fraction"]) + MAX_OUTLIER_FRACTION_INCREASE
            for result, base in zip(per_episode, baseline)
        )
        worst_velocity_p95 = max(
            float(result["horizontal_velocity_error_mps"]["p95"]) for result in per_episode
        )
        candidates.append({
            "process_acceleration_std_mps2": q,
            "position_gate_passed": position_ok,
            "outlier_gate_passed": outlier_ok,
            "worst_episode_velocity_p95_mps": worst_velocity_p95,
            "eligible": position_ok and outlier_ok,
        })
    eligible = [candidate for candidate in candidates if candidate["eligible"]]
    selected = min(
        eligible,
        key=lambda candidate: (
            float(candidate["worst_episode_velocity_p95_mps"]),
            float(candidate["process_acceleration_std_mps2"]),
        ),
    ) if eligible else None
    if selected is None:
        supported = False
        improvement = None
    else:
        improvement = 1.0 - (
            float(selected["worst_episode_velocity_p95_mps"]) / baseline_worst_velocity_p95
        )
        supported = improvement >= MIN_VELOCITY_P95_IMPROVEMENT
    return {
        "baseline_worst_episode_velocity_p95_mps": baseline_worst_velocity_p95,
        "candidate_table": candidates,
        "selected_process_acceleration_std_mps2": (
            selected["process_acceleration_std_mps2"] if selected is not None else None
        ),
        "selected_worst_episode_velocity_p95_mps": (
            selected["worst_episode_velocity_p95_mps"] if selected is not None else None
        ),
        "selected_velocity_p95_improvement_fraction": improvement,
        "minimum_required_improvement_fraction": MIN_VELOCITY_P95_IMPROVEMENT,
        "supported": supported,
        "conclusion": "PROCESS_NOISE_CANDIDATE_SUPPORTED" if supported else "PROCESS_NOISE_ONLY_NOT_SUPPORTED",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()
    episodes = []
    for bag in args.bags:
        records, truth = load_bag(bag)
        results = {str(q): replay_metrics(records, truth, q) for q in PROCESS_NOISE_GRID}
        episodes.append({"bag": str(bag), "results": results})
    baseline_equivalence_passed = all(
        episode["results"]["1.0"]["baseline_replay_equivalence"]["status_mismatch_count"] == 0
        and episode["results"]["1.0"]["baseline_replay_equivalence"]["recorded_position_max_abs_error"] <= 1.0e-6
        and episode["results"]["1.0"]["baseline_replay_equivalence"]["recorded_velocity_max_abs_error"] <= 1.0e-6
        for episode in episodes
    )
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "selection_rule": {
            "process_acceleration_grid_mps2": list(PROCESS_NOISE_GRID),
            "horizontal_position_p95_limit_m": POSITION_P95_LIMIT_M,
            "maximum_outlier_fraction_increase": MAX_OUTLIER_FRACTION_INCREASE,
            "minimum_velocity_p95_improvement_fraction": MIN_VELOCITY_P95_IMPROVEMENT,
            "selection_objective": "minimize worst-episode horizontal velocity P95 among eligible candidates; lower q breaks ties",
        },
        "baseline_replay_equivalence_passed": baseline_equivalence_passed,
        "episodes": episodes,
        "selection": select_candidate(episodes) if baseline_equivalence_passed else {
            "supported": False,
            "conclusion": "BASELINE_REPLAY_EQUIVALENCE_FAILED",
        },
    }
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0 if baseline_equivalence_passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
