#!/usr/bin/env python3
"""Evaluate an absolute-position constant-acceleration KF as current deck-velocity source.

The candidate consumes exactly the recorded TargetStateEstimator absolute local-NED
position measurements and sample timestamps. Ground Truth is used offline only for
scoring; no Ground Truth enters the estimator.

Pre-registered development rule:
- jerk std grid: {0.5, 1.0, 2.0, 3.0, 4.0, 6.0} m/s^3;
- initial p/v/a std: 0.20 m / 1.0 m/s / 1.0 m/s^2;
- measurement std: 0.08 m horizontal / 0.12 m vertical;
- Mahalanobis position innovation gate: 5.0;
- valid estimate coverage >= 95% per development episode;
- outlier fraction <= production TargetStateEstimator outlier fraction + 0.01;
- choose one global jerk std minimizing worst-episode horizontal velocity P95;
- require >= 20% reduction of worst velocity P95 vs production TargetStateEstimator.

The candidate is evaluated only as a replacement current-velocity source. Production
TargetStateEstimator position remains untouched at this stage.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from analyze_target_state_estimator_process_noise import (
    ReplayRecord,
    TruthSample,
    interpolate_truth,
    load_bag,
    percentile,
    summary,
)

JERK_STD_GRID_MPS3 = (0.5, 1.0, 2.0, 3.0, 4.0, 6.0)
MINIMUM_VALID_COVERAGE = 0.95
MAX_OUTLIER_FRACTION_INCREASE = 0.01
MINIMUM_WORST_P95_IMPROVEMENT = 0.20

STATUS_INITIALIZED = 0
STATUS_UPDATED = 1
STATUS_REINITIALIZED = 2
STATUS_REJECTED_INVALID_INPUT = 3
STATUS_REJECTED_NON_MONOTONIC_TIME = 4
STATUS_REJECTED_OUTLIER = 5


class ConstantAccelerationEstimator:
    """Minimal NumPy replay of the DeckMotion translation CA math, without kinematic-fit override."""

    def __init__(self, jerk_std_mps3: float) -> None:
        self.jerk_std_mps3 = float(jerk_std_mps3)
        self.measurement_horizontal_std_m = 0.08
        self.measurement_vertical_std_m = 0.12
        self.initial_position_std_m = 0.20
        self.initial_velocity_std_mps = 1.0
        self.initial_acceleration_std_mps2 = 1.0
        self.minimum_sample_dt_s = 0.001
        self.maximum_sample_dt_s = 0.25
        self.reinitialize_gap_s = 2.0
        self.innovation_gate_mahalanobis = 5.0
        self.state = np.zeros(9, dtype=float)
        self.covariance = np.zeros((9, 9), dtype=float)
        self.state_time_s = 0.0
        self.initialized = False

    def initialize(self, position_ned: np.ndarray, sample_time_s: float) -> None:
        self.state[:] = 0.0
        self.state[:3] = position_ned
        self.covariance[:, :] = 0.0
        diagonal = np.array(
            [
                self.initial_position_std_m**2,
                self.initial_position_std_m**2,
                self.initial_position_std_m**2,
                self.initial_velocity_std_mps**2,
                self.initial_velocity_std_mps**2,
                self.initial_velocity_std_mps**2,
                self.initial_acceleration_std_mps2**2,
                self.initial_acceleration_std_mps2**2,
                self.initial_acceleration_std_mps2**2,
            ],
            dtype=float,
        )
        self.covariance[np.diag_indices(9)] = diagonal
        self.state_time_s = sample_time_s
        self.initialized = True

    def transition(self, dt_s: float) -> np.ndarray:
        matrix = np.eye(9, dtype=float)
        matrix[:3, 3:6] = dt_s * np.eye(3)
        matrix[:3, 6:9] = 0.5 * dt_s * dt_s * np.eye(3)
        matrix[3:6, 6:9] = dt_s * np.eye(3)
        return matrix

    def process_covariance(self, dt_s: float) -> np.ndarray:
        q = self.jerk_std_mps3**2
        dt2 = dt_s * dt_s
        dt3 = dt2 * dt_s
        dt4 = dt3 * dt_s
        dt5 = dt4 * dt_s
        block = np.asarray(
            [
                [dt5 / 20.0, dt4 / 8.0, dt3 / 6.0],
                [dt4 / 8.0, dt3 / 3.0, dt2 / 2.0],
                [dt3 / 6.0, dt2 / 2.0, dt_s],
            ],
            dtype=float,
        )
        covariance = np.zeros((9, 9), dtype=float)
        for row_block in range(3):
            for column_block in range(3):
                covariance[
                    3 * row_block : 3 * row_block + 3,
                    3 * column_block : 3 * column_block + 3,
                ] = q * block[row_block, column_block] * np.eye(3)
        return covariance

    def predict_in_place(self, dt_s: float) -> None:
        transition = self.transition(dt_s)
        self.state = transition @ self.state
        self.covariance = (
            transition @ self.covariance @ transition.T
            + self.process_covariance(dt_s)
        )
        self.covariance = 0.5 * (self.covariance + self.covariance.T)

    def update(
        self, position_ned: np.ndarray, sample_time_s: float
    ) -> tuple[int, np.ndarray, np.ndarray, np.ndarray]:
        if not np.isfinite(position_ned).all() or not math.isfinite(sample_time_s):
            return (
                STATUS_REJECTED_INVALID_INPUT,
                self.state[:3].copy(),
                self.state[3:6].copy(),
                self.state[6:9].copy(),
            )
        if not self.initialized:
            self.initialize(position_ned, sample_time_s)
            return (
                STATUS_INITIALIZED,
                self.state[:3].copy(),
                self.state[3:6].copy(),
                self.state[6:9].copy(),
            )
        dt_s = sample_time_s - self.state_time_s
        if not math.isfinite(dt_s) or dt_s < self.minimum_sample_dt_s:
            return (
                STATUS_REJECTED_NON_MONOTONIC_TIME,
                self.state[:3].copy(),
                self.state[3:6].copy(),
                self.state[6:9].copy(),
            )
        if dt_s > self.reinitialize_gap_s:
            self.initialize(position_ned, sample_time_s)
            return (
                STATUS_REINITIALIZED,
                self.state[:3].copy(),
                self.state[3:6].copy(),
                self.state[6:9].copy(),
            )

        remaining_dt_s = dt_s
        while remaining_dt_s > 0.0:
            step_dt_s = min(remaining_dt_s, self.maximum_sample_dt_s)
            self.predict_in_place(step_dt_s)
            remaining_dt_s = max(0.0, remaining_dt_s - step_dt_s)
        self.state_time_s = sample_time_s

        observation = np.zeros((3, 9), dtype=float)
        observation[:, :3] = np.eye(3)
        measurement_covariance = np.diag(
            [
                self.measurement_horizontal_std_m**2,
                self.measurement_horizontal_std_m**2,
                self.measurement_vertical_std_m**2,
            ]
        )
        innovation = position_ned - observation @ self.state
        innovation_covariance = (
            observation @ self.covariance @ observation.T + measurement_covariance
        )
        try:
            normalized_innovation = np.linalg.solve(
                innovation_covariance, innovation
            )
        except np.linalg.LinAlgError:
            return (
                STATUS_REJECTED_INVALID_INPUT,
                self.state[:3].copy(),
                self.state[3:6].copy(),
                self.state[6:9].copy(),
            )
        nis = float(innovation @ normalized_innovation)
        if (
            not math.isfinite(nis)
            or nis > self.innovation_gate_mahalanobis**2
        ):
            return (
                STATUS_REJECTED_OUTLIER,
                self.state[:3].copy(),
                self.state[3:6].copy(),
                self.state[6:9].copy(),
            )

        kalman_gain = (
            self.covariance
            @ observation.T
            @ np.linalg.solve(innovation_covariance, np.eye(3))
        )
        self.state = self.state + kalman_gain @ innovation
        identity = np.eye(9)
        correction = identity - kalman_gain @ observation
        self.covariance = (
            correction @ self.covariance @ correction.T
            + kalman_gain @ measurement_covariance @ kalman_gain.T
        )
        self.covariance = 0.5 * (self.covariance + self.covariance.T)
        return (
            STATUS_UPDATED,
            self.state[:3].copy(),
            self.state[3:6].copy(),
            self.state[6:9].copy(),
        )


def production_velocity_metrics(
    records: Sequence[ReplayRecord], truth: Sequence[TruthSample]
) -> dict[str, Any]:
    errors: list[float] = []
    valid = 0
    outliers = 0
    for record in records:
        if record.recorded_status == STATUS_REJECTED_OUTLIER:
            outliers += 1
        if not record.recorded_estimate_valid:
            continue
        sample_truth = interpolate_truth(truth, record.sample_time_s)
        if sample_truth is None:
            continue
        valid += 1
        errors.append(
            float(
                np.linalg.norm(
                    record.recorded_velocity[:2] - sample_truth.velocity[:2]
                )
            )
        )
    return {
        "valid_count": valid,
        "record_count": len(records),
        "valid_coverage": valid / len(records) if records else 0.0,
        "outlier_count": outliers,
        "outlier_fraction": outliers / len(records) if records else 0.0,
        "horizontal_velocity_error_mps": summary(errors),
    }


def evaluate_candidate(
    records: Sequence[ReplayRecord], truth: Sequence[TruthSample], jerk_std_mps3: float
) -> dict[str, Any]:
    estimator = ConstantAccelerationEstimator(jerk_std_mps3)
    velocity_errors: list[float] = []
    position_errors: list[float] = []
    acceleration_magnitudes: list[float] = []
    valid_count = 0
    outlier_count = 0
    status_counts: dict[int, int] = {}
    truth_unavailable = 0
    for record in records:
        status, position, velocity, acceleration = estimator.update(
            record.measurement, record.sample_time_s
        )
        status_counts[status] = status_counts.get(status, 0) + 1
        if status == STATUS_REJECTED_OUTLIER:
            outlier_count += 1
        if status in {
            STATUS_REJECTED_INVALID_INPUT,
            STATUS_REJECTED_NON_MONOTONIC_TIME,
        }:
            continue
        sample_truth = interpolate_truth(truth, record.sample_time_s)
        if sample_truth is None:
            truth_unavailable += 1
            continue
        valid_count += 1
        velocity_errors.append(
            float(np.linalg.norm(velocity[:2] - sample_truth.velocity[:2]))
        )
        position_errors.append(
            float(np.linalg.norm(position[:2] - sample_truth.position[:2]))
        )
        acceleration_magnitudes.append(float(np.linalg.norm(acceleration[:2])))
    record_count = len(records)
    return {
        "jerk_std_mps3": jerk_std_mps3,
        "record_count": record_count,
        "valid_count": valid_count,
        "valid_coverage": valid_count / record_count if record_count else 0.0,
        "outlier_count": outlier_count,
        "outlier_fraction": outlier_count / record_count if record_count else 0.0,
        "horizontal_velocity_error_mps": summary(velocity_errors),
        "horizontal_position_error_m_diagnostic": summary(position_errors),
        "horizontal_acceleration_magnitude_mps2_diagnostic": summary(
            acceleration_magnitudes
        ),
        "status_counts": {
            str(status): count for status, count in sorted(status_counts.items())
        },
        "truth_unavailable": truth_unavailable,
    }


def select_candidate(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    baseline_worst_p95 = max(
        float(
            episode["production_target_kf"]["horizontal_velocity_error_mps"]["p95"]
        )
        for episode in episodes
    )
    table: list[dict[str, Any]] = []
    for jerk_std in JERK_STD_GRID_MPS3:
        key = str(jerk_std)
        candidates = [episode["candidate_results"][key] for episode in episodes]
        baselines = [episode["production_target_kf"] for episode in episodes]
        coverage_ok = all(
            float(candidate["valid_coverage"]) >= MINIMUM_VALID_COVERAGE
            for candidate in candidates
        )
        outlier_ok = all(
            float(candidate["outlier_fraction"])
            <= float(baseline["outlier_fraction"]) + MAX_OUTLIER_FRACTION_INCREASE
            for candidate, baseline in zip(candidates, baselines)
        )
        worst_p95 = max(
            float(candidate["horizontal_velocity_error_mps"]["p95"])
            for candidate in candidates
        )
        table.append(
            {
                "jerk_std_mps3": jerk_std,
                "coverage_gate_passed": coverage_ok,
                "outlier_gate_passed": outlier_ok,
                "worst_episode_velocity_p95_mps": worst_p95,
                "eligible": coverage_ok and outlier_ok,
            }
        )
    eligible = [row for row in table if row["eligible"]]
    selected = (
        min(
            eligible,
            key=lambda row: (
                float(row["worst_episode_velocity_p95_mps"]),
                float(row["jerk_std_mps3"]),
            ),
        )
        if eligible
        else None
    )
    if selected is None:
        improvement = None
        supported = False
    else:
        improvement = 1.0 - (
            float(selected["worst_episode_velocity_p95_mps"])
            / baseline_worst_p95
        )
        supported = improvement >= MINIMUM_WORST_P95_IMPROVEMENT
    return {
        "baseline_worst_episode_velocity_p95_mps": baseline_worst_p95,
        "candidate_table": table,
        "selected_jerk_std_mps3": (
            selected["jerk_std_mps3"] if selected is not None else None
        ),
        "selected_worst_episode_velocity_p95_mps": (
            selected["worst_episode_velocity_p95_mps"]
            if selected is not None
            else None
        ),
        "selected_improvement_fraction": improvement,
        "minimum_required_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT,
        "supported": supported,
        "conclusion": (
            "ABSOLUTE_CA_VELOCITY_ESTIMATOR_SUPPORTED"
            if supported
            else "ABSOLUTE_CA_VELOCITY_ESTIMATOR_NOT_SUPPORTED"
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    episodes: list[dict[str, Any]] = []
    for bag in args.bags:
        records, truth = load_bag(bag)
        episodes.append(
            {
                "bag": str(bag),
                "production_target_kf": production_velocity_metrics(records, truth),
                "candidate_results": {
                    str(jerk_std): evaluate_candidate(records, truth, jerk_std)
                    for jerk_std in JERK_STD_GRID_MPS3
                },
            }
        )

    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "candidate_semantics": (
            "absolute local-NED CA KF driven by the exact TargetStateEstimator position "
            "measurement/sample-time provenance; candidate replaces current velocity only"
        ),
        "selection_rule": {
            "jerk_std_grid_mps3": list(JERK_STD_GRID_MPS3),
            "minimum_valid_coverage": MINIMUM_VALID_COVERAGE,
            "maximum_outlier_fraction_increase": MAX_OUTLIER_FRACTION_INCREASE,
            "minimum_worst_p95_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT,
            "objective": "minimize worst development-episode horizontal velocity P95; lower jerk breaks ties",
        },
        "episodes": episodes,
        "selection": select_candidate(episodes),
    }
    payload = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output_json is not None:
        args.output_json.write_text(payload, encoding="utf-8")
    print(payload, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
