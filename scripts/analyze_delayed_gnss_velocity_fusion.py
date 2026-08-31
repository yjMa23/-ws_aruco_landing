#!/usr/bin/env python3
"""Offline fixed-lag replay of delayed noisy GNSS velocity fused with ArUco position.

The candidate keeps the existing 6-state constant-velocity TargetStateEstimator model and
position noise/process noise unchanged. It adds 3-D GNSS velocity updates with the sensor's
configured 0.1 m/s standard deviation. A GNSS sample becomes available only after its
configured 100 ms latency. Once it arrives, the replay inserts it at its header sample time
and replays all already-received measurements up to the current ArUco position sample.
This is an offline model of a fixed-lag out-of-sequence update; it never uses a measurement
before its release time and Ground Truth is used only for scoring.

Pre-registered development gate:
- fused coverage >= 95% in every episode;
- worst-episode horizontal velocity P95 <= 0.20 m/s;
- worst-episode P95 improves >= 20% over the recorded production TargetStateEstimator.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from analyze_target_state_estimator_process_noise import (
    STATUS_INITIALIZED,
    STATUS_REINITIALIZED,
    STATUS_REJECTED_OUTLIER,
    STATUS_UPDATED,
    ReplayRecord,
    TargetEstimatorReplay,
    interpolate_truth,
    load_bag,
    summary,
)
from evaluate_deck_motion_shadow import load_ros_modules

GNSS_TOPIC = "/deck/gps/velocity"
GNSS_LATENCY_S = 0.100
GNSS_VELOCITY_STD_MPS = 0.100
GNSS_INNOVATION_GATE = 5.0
MINIMUM_COVERAGE = 0.95
MAXIMUM_WORST_P95_MPS = 0.20
MINIMUM_WORST_P95_IMPROVEMENT = 0.20
TIME_EPS = 1.0e-9


@dataclass(frozen=True)
class GnssVelocityRecord:
    sample_time_s: float
    release_time_s: float
    velocity_ned: np.ndarray


class DelayedVelocityFusionReplay(TargetEstimatorReplay):
    def propagate_to(self, sample_time_s: float) -> bool:
        """Propagate the fused state to a measurement time; zero dt is a valid multimodal update."""
        if not math.isfinite(sample_time_s) or not self.initialized:
            return False
        dt_s = sample_time_s - self.state_time
        if dt_s < -TIME_EPS:
            return False
        if dt_s <= TIME_EPS:
            self.state_time = max(self.state_time, sample_time_s)
            return True
        remaining = dt_s
        while remaining > 0.0:
            step = min(remaining, self.maximum_sample_dt)
            self.predict_in_place(step)
            remaining = max(0.0, remaining - step)
        self.state_time = sample_time_s
        return True

    def update_position_fused(self, position_ned: np.ndarray, sample_time_s: float) -> bool:
        """Apply the original position measurement model without a cross-modality minimum-dt gate."""
        if not np.isfinite(position_ned).all() or not math.isfinite(sample_time_s):
            return False
        if not self.initialized:
            self.initialize(position_ned, sample_time_s)
            return True
        if not self.propagate_to(sample_time_s):
            return False
        h = np.zeros((3, 6), dtype=float)
        h[:, :3] = np.eye(3)
        r = np.diag([
            self.measurement_horizontal_std**2,
            self.measurement_horizontal_std**2,
            self.measurement_vertical_std**2,
        ])
        innovation = position_ned - h @ self.state
        s = h @ self.covariance @ h.T + r
        try:
            normalized = np.linalg.solve(s, innovation)
        except np.linalg.LinAlgError:
            return False
        nis = float(innovation @ normalized)
        if not math.isfinite(nis):
            return False
        if nis > self.innovation_gate**2:
            # Match production semantics: rejected observation, predicted state remains valid.
            return True
        gain = self.covariance @ h.T @ np.linalg.solve(s, np.eye(3))
        self.state = self.state + gain @ innovation
        identity = np.eye(6)
        correction = identity - gain @ h
        self.covariance = correction @ self.covariance @ correction.T + gain @ r @ gain.T
        self.covariance = 0.5 * (self.covariance + self.covariance.T)
        return True

    def update_velocity(self, velocity_ned: np.ndarray, sample_time_s: float) -> bool:
        if not np.isfinite(velocity_ned).all() or not math.isfinite(sample_time_s):
            return False
        if not self.initialized or not self.propagate_to(sample_time_s):
            return False

        h = np.zeros((3, 6), dtype=float)
        h[:, 3:] = np.eye(3)
        r = (GNSS_VELOCITY_STD_MPS**2) * np.eye(3)
        innovation = velocity_ned - h @ self.state
        s = h @ self.covariance @ h.T + r
        try:
            normalized = np.linalg.solve(s, innovation)
        except np.linalg.LinAlgError:
            return False
        nis = float(innovation @ normalized)
        if not math.isfinite(nis) or nis > GNSS_INNOVATION_GATE**2:
            return False
        gain = self.covariance @ h.T @ np.linalg.solve(s, np.eye(3))
        self.state = self.state + gain @ innovation
        identity = np.eye(6)
        correction = identity - gain @ h
        self.covariance = correction @ self.covariance @ correction.T + gain @ r @ gain.T
        self.covariance = 0.5 * (self.covariance + self.covariance.T)
        return True


def stamp_seconds(stamp: Any) -> float:
    return float(stamp.sec) + 1.0e-9 * float(stamp.nanosec)


def load_gnss_velocity(bag_path: Path) -> list[GnssVelocityRecord]:
    rosbag2_py, deserialize_message, get_message, StorageOptions, ConverterOptions = load_ros_modules()
    reader = rosbag2_py.SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if GNSS_TOPIC not in topic_types:
        raise RuntimeError(f"missing required topic: {GNSS_TOPIC}")
    message_type = get_message(topic_types[GNSS_TOPIC])
    records: list[GnssVelocityRecord] = []
    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic != GNSS_TOPIC:
            continue
        message = deserialize_message(serialized, message_type)
        sample_time_s = stamp_seconds(message.header.stamp)
        velocity_ned = np.asarray(
            [
                float(message.twist.linear.y),
                float(message.twist.linear.x),
                -float(message.twist.linear.z),
            ],
            dtype=float,
        )
        if not math.isfinite(sample_time_s) or not np.isfinite(velocity_ned).all():
            continue
        records.append(
            GnssVelocityRecord(
                sample_time_s=sample_time_s,
                release_time_s=sample_time_s + GNSS_LATENCY_S,
                velocity_ned=velocity_ned,
            )
        )
    records.sort(key=lambda record: record.sample_time_s)
    return records


def replay_available_measurements(
    positions: Sequence[ReplayRecord],
    gnss: Sequence[GnssVelocityRecord],
    current_position_index: int,
) -> tuple[np.ndarray | None, int, int]:
    current = positions[current_position_index]
    available_positions = positions[: current_position_index + 1]
    available_gnss = [record for record in gnss if record.release_time_s <= current.receipt_time_s + TIME_EPS]

    events: list[tuple[float, int, Any]] = []
    for record in available_positions:
        events.append((record.sample_time_s, 0, record))
    for record in available_gnss:
        # Position first at an exactly equal sample time, then velocity update at dt=0.
        events.append((record.sample_time_s, 1, record))
    events.sort(key=lambda event: (event[0], event[1]))

    replay = DelayedVelocityFusionReplay(process_accel_std=1.0)
    velocity_updates_used = 0
    velocity_updates_rejected = 0
    for _, kind, event in events:
        if kind == 0:
            if not replay.update_position_fused(event.measurement, event.sample_time_s):
                return None, velocity_updates_used, velocity_updates_rejected
        else:
            if not replay.initialized:
                # Measurements older than the first available visual position cannot initialize position.
                continue
            if replay.update_velocity(event.velocity_ned, event.sample_time_s):
                velocity_updates_used += 1
            else:
                velocity_updates_rejected += 1
    if not replay.initialized or abs(replay.state_time - current.sample_time_s) > 1.0e-6:
        return None, velocity_updates_used, velocity_updates_rejected
    return replay.state[3:].copy(), velocity_updates_used, velocity_updates_rejected


def evaluate_episode(bag_path: Path) -> dict[str, Any]:
    positions, truth = load_bag(bag_path)
    gnss = load_gnss_velocity(bag_path)
    if not positions or not gnss:
        raise RuntimeError("missing position provenance or GNSS velocity records")

    baseline_errors: list[float] = []
    fused_errors: list[float] = []
    fused_available = 0
    updates_used: list[float] = []
    updates_rejected: list[float] = []
    gnss_age_at_position_s: list[float] = []

    for index, position_record in enumerate(positions):
        truth_sample = interpolate_truth(truth, position_record.sample_time_s)
        if truth_sample is None or not position_record.recorded_estimate_valid:
            continue
        baseline_errors.append(
            float(np.linalg.norm(position_record.recorded_velocity[:2] - truth_sample.velocity[:2]))
        )
        fused_velocity, used, rejected = replay_available_measurements(positions, gnss, index)
        if fused_velocity is None:
            continue
        fused_available += 1
        fused_errors.append(float(np.linalg.norm(fused_velocity[:2] - truth_sample.velocity[:2])))
        updates_used.append(float(used))
        updates_rejected.append(float(rejected))
        available = [record for record in gnss if record.release_time_s <= position_record.receipt_time_s + TIME_EPS]
        if available:
            latest = available[-1]
            gnss_age_at_position_s.append(position_record.sample_time_s - latest.sample_time_s)

    coverage = fused_available / len(baseline_errors) if baseline_errors else 0.0
    return {
        "bag": str(bag_path),
        "position_record_count": len(positions),
        "gnss_record_count": len(gnss),
        "fused_coverage": coverage,
        "baseline_velocity_error_mps": summary(baseline_errors),
        "fixed_lag_fused_velocity_error_mps": summary(fused_errors),
        "gnss_measurement_age_at_position_s": summary(gnss_age_at_position_s),
        "velocity_updates_used_per_replay": summary(updates_used),
        "velocity_updates_rejected_per_replay": summary(updates_rejected),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    episodes = [evaluate_episode(path) for path in args.bags]
    baseline_worst_p95 = max(float(ep["baseline_velocity_error_mps"]["p95"]) for ep in episodes)
    fused_worst_p95 = max(float(ep["fixed_lag_fused_velocity_error_mps"]["p95"]) for ep in episodes)
    improvement = (baseline_worst_p95 - fused_worst_p95) / baseline_worst_p95
    gates = {
        "coverage_ge_95pct_each_episode": all(float(ep["fused_coverage"]) >= MINIMUM_COVERAGE for ep in episodes),
        "worst_episode_p95_le_0p20_mps": fused_worst_p95 <= MAXIMUM_WORST_P95_MPS,
        "worst_episode_p95_improves_ge_20pct": improvement >= MINIMUM_WORST_P95_IMPROVEMENT,
    }
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "candidate": "fixed-lag out-of-sequence GNSS velocity update into the existing CV TargetStateEstimator",
        "candidate_parameters": {
            "process_acceleration_std_mps2": 1.0,
            "position_horizontal_std_m": 0.08,
            "position_vertical_std_m": 0.12,
            "gnss_velocity_std_mps": GNSS_VELOCITY_STD_MPS,
            "gnss_latency_s": GNSS_LATENCY_S,
            "innovation_gate_mahalanobis": GNSS_INNOVATION_GATE,
        },
        "pre_registered_gates": {
            "minimum_coverage": MINIMUM_COVERAGE,
            "maximum_worst_p95_mps": MAXIMUM_WORST_P95_MPS,
            "minimum_worst_p95_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT,
        },
        "episodes": episodes,
        "baseline_worst_episode_p95_mps": baseline_worst_p95,
        "fused_worst_episode_p95_mps": fused_worst_p95,
        "improvement_fraction": improvement,
        "gates": gates,
        "supported": all(gates.values()),
    }
    result["conclusion"] = (
        "FIXED_LAG_GNSS_VELOCITY_FUSION_SUPPORTED"
        if result["supported"]
        else "FIXED_LAG_GNSS_VELOCITY_FUSION_NOT_SUPPORTED"
    )
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if result["supported"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
