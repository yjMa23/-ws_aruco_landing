#!/usr/bin/env python3
"""Offline upper bound for a harmonic deck-motion estimator family.

This script deliberately uses the frozen simulator XY periods as *oracle frequencies*.
It is therefore not a production estimator and must never feed online control.  Its only
purpose is to answer whether a causal trailing harmonic fit, with amplitude/phase/bias
estimated solely from recorded visual absolute-position measurements, has enough headroom
to justify implementing online frequency identification.

The Marine combined/rigid profiles use ENU periods [10, 6] s.  PX4 local NED swaps the
horizontal axes, so the oracle NED periods are [6, 10] s.  No simulator phase or amplitude
is supplied to the fit.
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

ORACLE_PERIOD_NED_S = (6.0, 10.0)
WINDOW_GRID_S = (4.0, 6.0, 8.0, 10.0, 12.0)
MINIMUM_SAMPLES = 40
MINIMUM_COVERAGE = 0.90
MAXIMUM_ORACLE_WORST_VELOCITY_P95_MPS = 0.15
MINIMUM_ORACLE_VELOCITY_P95_IMPROVEMENT = 0.30
MAXIMUM_ORACLE_WORST_ACCELERATION_P95_MPS2 = 0.30
TRUTH_ACCEL_DT_S = 0.02


def horizontal_truth_acceleration(
    truth: Sequence[TruthSample], time_s: float
) -> np.ndarray | None:
    before = interpolate_truth(truth, time_s - TRUTH_ACCEL_DT_S)
    after = interpolate_truth(truth, time_s + TRUTH_ACCEL_DT_S)
    if before is None or after is None:
        return None
    return (after.velocity[:2] - before.velocity[:2]) / (2.0 * TRUTH_ACCEL_DT_S)


def harmonic_fit_at_current(
    history: Sequence[ReplayRecord], current_time_s: float
) -> tuple[np.ndarray, np.ndarray] | None:
    if len(history) < MINIMUM_SAMPLES:
        return None
    velocity = np.zeros(2, dtype=float)
    acceleration = np.zeros(2, dtype=float)
    relative_times = np.asarray(
        [record.sample_time_s - current_time_s for record in history], dtype=float
    )
    for axis, period_s in enumerate(ORACLE_PERIOD_NED_S):
        omega = 2.0 * math.pi / period_s
        design = np.column_stack(
            (
                np.ones(len(history), dtype=float),
                np.sin(omega * relative_times),
                np.cos(omega * relative_times),
            )
        )
        measurements = np.asarray(
            [record.measurement[axis] for record in history], dtype=float
        )
        try:
            coefficients, _, rank, _ = np.linalg.lstsq(design, measurements, rcond=None)
        except np.linalg.LinAlgError:
            return None
        if rank < 3 or not np.isfinite(coefficients).all():
            return None
        # With time origin at the current sample: y(0)=c+B, ydot(0)=A*w,
        # yddot(0)=-B*w^2.
        velocity[axis] = coefficients[1] * omega
        acceleration[axis] = -coefficients[2] * omega * omega
    if not np.isfinite(velocity).all() or not np.isfinite(acceleration).all():
        return None
    return velocity, acceleration


def evaluate_window(
    records: Sequence[ReplayRecord], truth: Sequence[TruthSample], window_s: float
) -> dict[str, Any]:
    candidate_velocity_errors: list[float] = []
    candidate_acceleration_errors: list[float] = []
    baseline_velocity_errors: list[float] = []
    eligible_truth_count = 0
    history_start = 0

    for index, record in enumerate(records):
        sample_truth = interpolate_truth(truth, record.sample_time_s)
        truth_acceleration = horizontal_truth_acceleration(truth, record.sample_time_s)
        if sample_truth is None or truth_acceleration is None:
            continue
        eligible_truth_count += 1
        while (
            history_start < index
            and records[history_start].sample_time_s < record.sample_time_s - window_s
        ):
            history_start += 1
        history = records[history_start : index + 1]
        fit = harmonic_fit_at_current(history, record.sample_time_s)
        if fit is None:
            continue
        velocity, acceleration = fit
        candidate_velocity_errors.append(
            float(np.linalg.norm(velocity - sample_truth.velocity[:2]))
        )
        candidate_acceleration_errors.append(
            float(np.linalg.norm(acceleration - truth_acceleration))
        )
        baseline_velocity_errors.append(
            float(np.linalg.norm(record.recorded_velocity[:2] - sample_truth.velocity[:2]))
        )

    coverage = (
        len(candidate_velocity_errors) / eligible_truth_count if eligible_truth_count else 0.0
    )
    return {
        "window_s": window_s,
        "eligible_truth_count": eligible_truth_count,
        "candidate_count": len(candidate_velocity_errors),
        "coverage": coverage,
        "candidate_velocity_error_mps": summary(candidate_velocity_errors),
        "candidate_acceleration_error_mps2": summary(candidate_acceleration_errors),
        "production_velocity_error_same_samples_mps": summary(baseline_velocity_errors),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()

    loaded = [(bag, *load_bag(bag)) for bag in args.bags]
    window_results: list[dict[str, Any]] = []
    for window_s in WINDOW_GRID_S:
        episodes = []
        for bag, records, truth in loaded:
            result = evaluate_window(records, truth, window_s)
            result["bag"] = str(bag)
            episodes.append(result)
        valid = [
            item
            for item in episodes
            if item["coverage"] >= MINIMUM_COVERAGE
            and item["candidate_velocity_error_mps"]["p95"] is not None
            and item["candidate_acceleration_error_mps2"]["p95"] is not None
        ]
        if len(valid) == len(episodes):
            candidate_worst_velocity = max(
                float(item["candidate_velocity_error_mps"]["p95"]) for item in valid
            )
            baseline_worst_velocity = max(
                float(item["production_velocity_error_same_samples_mps"]["p95"])
                for item in valid
            )
            candidate_worst_acceleration = max(
                float(item["candidate_acceleration_error_mps2"]["p95"]) for item in valid
            )
            improvement = (
                (baseline_worst_velocity - candidate_worst_velocity)
                / baseline_worst_velocity
                if baseline_worst_velocity > 0.0
                else None
            )
        else:
            candidate_worst_velocity = None
            baseline_worst_velocity = None
            candidate_worst_acceleration = None
            improvement = None
        window_results.append(
            {
                "window_s": window_s,
                "episodes": episodes,
                "all_episode_coverage_passed": len(valid) == len(episodes),
                "candidate_worst_velocity_p95_mps": candidate_worst_velocity,
                "production_worst_velocity_p95_same_samples_mps": baseline_worst_velocity,
                "velocity_worst_p95_improvement_fraction": improvement,
                "candidate_worst_acceleration_p95_mps2": candidate_worst_acceleration,
            }
        )

    eligible_windows = [
        item
        for item in window_results
        if item["all_episode_coverage_passed"]
        and item["candidate_worst_velocity_p95_mps"] is not None
    ]
    best = min(
        eligible_windows,
        key=lambda item: (
            float(item["candidate_worst_velocity_p95_mps"]),
            float(item["candidate_worst_acceleration_p95_mps2"]),
            float(item["window_s"]),
        ),
    ) if eligible_windows else None
    supported = bool(
        best is not None
        and float(best["candidate_worst_velocity_p95_mps"])
        <= MAXIMUM_ORACLE_WORST_VELOCITY_P95_MPS
        and float(best["velocity_worst_p95_improvement_fraction"])
        >= MINIMUM_ORACLE_VELOCITY_P95_IMPROVEMENT
        and float(best["candidate_worst_acceleration_p95_mps2"])
        <= MAXIMUM_ORACLE_WORST_ACCELERATION_P95_MPS2
    )
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "oracle_usage": (
            "simulator XY periods only, mapped ENU->[NED x,NED y]=[6,10] s; "
            "no phase/amplitude/bias supplied"
        ),
        "production_eligibility": "NONE; upper-bound family test only",
        "window_grid_s": list(WINDOW_GRID_S),
        "pre_registered_gate": {
            "minimum_coverage": MINIMUM_COVERAGE,
            "maximum_worst_velocity_p95_mps": MAXIMUM_ORACLE_WORST_VELOCITY_P95_MPS,
            "minimum_velocity_p95_improvement_fraction": MINIMUM_ORACLE_VELOCITY_P95_IMPROVEMENT,
            "maximum_worst_acceleration_p95_mps2": MAXIMUM_ORACLE_WORST_ACCELERATION_P95_MPS2,
        },
        "windows": window_results,
        "best_window": best,
        "supported": supported,
        "conclusion": (
            "HARMONIC_ESTIMATOR_FAMILY_HAS_ORACLE_HEADROOM"
            if supported
            else "HARMONIC_ESTIMATOR_FAMILY_ORACLE_NOT_SUFFICIENT"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
