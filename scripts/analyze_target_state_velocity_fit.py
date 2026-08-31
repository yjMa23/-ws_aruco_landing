#!/usr/bin/env python3
"""Evaluate a position-history local quadratic fit as current deck-velocity source.

The fit uses only online-available absolute local-NED marker positions and their
sample timestamps from TargetStateEstimator replay provenance. Ground Truth is
used offline only for scoring.

Pre-registered development rule:
- window grid: 0.20/0.30/0.40/0.50/0.60/0.80/1.00 s;
- at least 6 samples per fit;
- valid fit coverage >= 95% per development episode;
- choose the single global window minimizing worst-episode horizontal velocity P95;
- require >=20% reduction of worst P95 vs the production TargetStateEstimator.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import deque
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

WINDOW_GRID_S = (0.20, 0.30, 0.40, 0.50, 0.60, 0.80, 1.00)
MINIMUM_FIT_SAMPLES = 6
MINIMUM_VALID_COVERAGE = 0.95
MINIMUM_WORST_P95_IMPROVEMENT = 0.20


def fit_velocity(history: Sequence[ReplayRecord], now_s: float) -> np.ndarray | None:
    if len(history) < MINIMUM_FIT_SAMPLES:
        return None
    design = np.empty((len(history), 3), dtype=float)
    measurements = np.empty((len(history), 3), dtype=float)
    for index, record in enumerate(history):
        relative_time = record.sample_time_s - now_s
        design[index, :] = (1.0, relative_time, 0.5 * relative_time * relative_time)
        measurements[index, :] = record.measurement
    coefficients, _, rank, _ = np.linalg.lstsq(design, measurements, rcond=None)
    if rank < 3 or not np.isfinite(coefficients).all():
        return None
    return coefficients[1, :].copy()


def target_kf_velocity_metrics(
    records: Sequence[ReplayRecord], truth: Sequence[TruthSample]
) -> dict[str, Any]:
    errors: list[float] = []
    for record in records:
        if not record.recorded_estimate_valid:
            continue
        sample_truth = interpolate_truth(truth, record.sample_time_s)
        if sample_truth is None:
            continue
        errors.append(
            float(np.linalg.norm(record.recorded_velocity[:2] - sample_truth.velocity[:2]))
        )
    return summary(errors)


def evaluate_window(
    records: Sequence[ReplayRecord], truth: Sequence[TruthSample], window_s: float
) -> dict[str, Any]:
    history: deque[ReplayRecord] = deque()
    errors: list[float] = []
    valid_count = 0
    truth_count = 0
    for record in records:
        history.append(record)
        minimum_time = record.sample_time_s - window_s
        while history and history[0].sample_time_s < minimum_time:
            history.popleft()
        sample_truth = interpolate_truth(truth, record.sample_time_s)
        if sample_truth is None:
            continue
        truth_count += 1
        velocity = fit_velocity(list(history), record.sample_time_s)
        if velocity is None:
            continue
        valid_count += 1
        errors.append(float(np.linalg.norm(velocity[:2] - sample_truth.velocity[:2])))
    return {
        "window_s": window_s,
        "valid_count": valid_count,
        "truth_count": truth_count,
        "valid_coverage": valid_count / truth_count if truth_count else 0.0,
        "horizontal_velocity_error_mps": summary(errors),
    }


def select_candidate(episodes: Sequence[dict[str, Any]]) -> dict[str, Any]:
    baseline_worst_p95 = max(
        float(episode["target_kf_horizontal_velocity_error_mps"]["p95"])
        for episode in episodes
    )
    table: list[dict[str, Any]] = []
    for window_s in WINDOW_GRID_S:
        key = f"{window_s:.2f}"
        results = [episode["window_results"][key] for episode in episodes]
        coverage_ok = all(
            float(result["valid_coverage"]) >= MINIMUM_VALID_COVERAGE
            for result in results
        )
        worst_p95 = max(
            float(result["horizontal_velocity_error_mps"]["p95"])
            for result in results
        )
        table.append({
            "window_s": window_s,
            "coverage_gate_passed": coverage_ok,
            "worst_episode_velocity_p95_mps": worst_p95,
            "eligible": coverage_ok,
        })
    eligible = [row for row in table if row["eligible"]]
    selected = min(
        eligible,
        key=lambda row: (float(row["worst_episode_velocity_p95_mps"]), float(row["window_s"])),
    ) if eligible else None
    if selected is None:
        improvement = None
        supported = False
    else:
        improvement = 1.0 - (
            float(selected["worst_episode_velocity_p95_mps"]) / baseline_worst_p95
        )
        supported = improvement >= MINIMUM_WORST_P95_IMPROVEMENT
    return {
        "baseline_worst_episode_velocity_p95_mps": baseline_worst_p95,
        "candidate_table": table,
        "selected_window_s": selected["window_s"] if selected is not None else None,
        "selected_worst_episode_velocity_p95_mps": (
            selected["worst_episode_velocity_p95_mps"] if selected is not None else None
        ),
        "selected_improvement_fraction": improvement,
        "minimum_required_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT,
        "supported": supported,
        "conclusion": "POSITION_HISTORY_VELOCITY_FIT_SUPPORTED" if supported else "POSITION_HISTORY_VELOCITY_FIT_NOT_SUPPORTED",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--output-json", type=Path)
    args = parser.parse_args()

    episodes: list[dict[str, Any]] = []
    for bag in args.bags:
        records, truth = load_bag(bag)
        episodes.append({
            "bag": str(bag),
            "target_kf_horizontal_velocity_error_mps": target_kf_velocity_metrics(records, truth),
            "window_results": {
                f"{window_s:.2f}": evaluate_window(records, truth, window_s)
                for window_s in WINDOW_GRID_S
            },
        })
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline scoring only",
        "fit_definition": "quadratic least squares on absolute local-NED marker-position history; coefficient c1 is current velocity",
        "selection_rule": {
            "window_grid_s": list(WINDOW_GRID_S),
            "minimum_fit_samples": MINIMUM_FIT_SAMPLES,
            "minimum_valid_coverage": MINIMUM_VALID_COVERAGE,
            "minimum_worst_p95_improvement_fraction": MINIMUM_WORST_P95_IMPROVEMENT,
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
