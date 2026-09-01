#!/usr/bin/env python3
"""Offline minimum-preview diagnosis for dynamic landing-readiness feasibility.

This evaluator reads exactly the two frozen seed1 active-control design Bags. It first
reconstructs the full-future INNER_CONSERVATIVE feasible cohort from the preceding
constrained-oracle stage, then truncates the offline Ground-Truth deck-acceleration
preview at pre-registered horizons and zero-order holds the last previewed acceleration
through the remainder of the 1 s feasibility horizon. Ground Truth never enters runtime.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    DT_S,
    HORIZON_S,
    INNER_CONSERVATIVE,
    EXPECTED_EPISODES,
    episode_name,
    future_deck_acceleration,
    solve_xy_feasibility,
)
from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records

PREVIEW_HORIZONS_S = (0.00, 0.10, 0.20, 0.30, 0.40, 0.55, 0.70, 1.00)
RECOVERY_HALF = 0.50
RECOVERY_PRIMARY = 0.80
FULL_FUTURE_PROVENANCE_MIN = 0.99

SHORT = "DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT"
WITHIN_0P55 = "DYNAMIC_READINESS_PREVIEW_WITHIN_0P55S_SUFFICIENT"
GT_0P55 = "DYNAMIC_READINESS_PREVIEW_GT_0P55S_REQUIRED"
INSUFFICIENT = "DYNAMIC_READINESS_PREVIEW_RECOVERY_INSUFFICIENT"


def validate_paths(paths: Sequence[Path]) -> None:
    names = [episode_name(path) for path in paths]
    if len(paths) != len(EXPECTED_EPISODES) or frozenset(names) != EXPECTED_EPISODES:
        raise ValueError(f"bags must be exactly {sorted(EXPECTED_EPISODES)}")
    if len({str(path.resolve()) for path in paths}) != len(paths):
        raise ValueError("bags must be unique")


def truncated_disturbance_forecast(
    full_future: Sequence[tuple[float, float]],
    preview_horizon_s: float,
    *,
    dt_s: float = DT_S,
) -> list[tuple[float, float]]:
    """Return GT prefix then ZOH tail under the pre-registered preview semantics."""
    if not full_future:
        raise ValueError("full_future must not be empty")
    if not math.isfinite(preview_horizon_s) or preview_horizon_s < 0.0:
        raise ValueError("preview_horizon_s must be finite and nonnegative")
    if not math.isfinite(dt_s) or dt_s <= 0.0:
        raise ValueError("dt_s must be finite and positive")
    if preview_horizon_s > len(full_future) * dt_s + 1.0e-9:
        raise ValueError("preview horizon exceeds available future horizon")
    values = [(float(x), float(y)) for x, y in full_future]
    if not all(math.isfinite(value) for pair in values for value in pair):
        raise ValueError("full_future must be finite")
    if preview_horizon_s <= 1.0e-12:
        return [values[0]] * len(values)

    preview_count = sum(
        1
        for step in range(len(values))
        if step * dt_s < preview_horizon_s - 1.0e-12
    )
    preview_count = max(1, min(preview_count, len(values)))
    hold = values[preview_count - 1]
    return values[:preview_count] + [hold] * (len(values) - preview_count)


def classification(h80_s: float | None, full_future_consistent: bool) -> str:
    if not full_future_consistent:
        return INSUFFICIENT
    if h80_s is None:
        return INSUFFICIENT
    if h80_s <= 0.20 + 1.0e-12:
        return SHORT
    if h80_s <= 0.55 + 1.0e-12:
        return WITHIN_0P55
    return GT_0P55


def first_common_horizon(
    episode_curves: Sequence[dict[float, float]], threshold: float
) -> float | None:
    for horizon in PREVIEW_HORIZONS_S:
        if all(curve.get(horizon, 0.0) + 1.0e-12 >= threshold for curve in episode_curves):
            return horizon
    return None


def evaluate_episode(bag: Path) -> dict[str, Any]:
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    physical_deck, _physical_uav = load_physical_truth(bag)

    full_future_cohort: list[tuple[Any, tuple[float, float], list[tuple[float, float]]]] = []
    record_pair_failures = 0
    disturbance_coverage_failures = 0
    for sample in samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            record_pair_failures += 1
            continue
        full_future = future_deck_acceleration(physical_deck, sample.time_s)
        if full_future is None:
            disturbance_coverage_failures += 1
            continue
        previous_control = (
            record.value("previous_actual_control_n_mps2"),
            record.value("previous_actual_control_e_mps2"),
        )
        full_result = solve_xy_feasibility(
            sample, previous_control, full_future, INNER_CONSERVATIVE
        )
        if bool(full_result["feasible"]):
            full_future_cohort.append((sample, previous_control, full_future))

    recovered_counts: dict[float, int] = {h: 0 for h in PREVIEW_HORIZONS_S}
    for sample, previous_control, full_future in full_future_cohort:
        for horizon in PREVIEW_HORIZONS_S:
            forecast = truncated_disturbance_forecast(full_future, horizon)
            result = solve_xy_feasibility(
                sample, previous_control, forecast, INNER_CONSERVATIVE
            )
            recovered_counts[horizon] += int(bool(result["feasible"]))

    cohort_count = len(full_future_cohort)
    curve = {
        horizon: (recovered_counts[horizon] / cohort_count if cohort_count else 0.0)
        for horizon in PREVIEW_HORIZONS_S
    }
    return {
        "bag": str(bag),
        "episode": episode_name(bag),
        "sample_count": len(samples),
        "record_pair_failure_count": record_pair_failures,
        "future_disturbance_coverage_failure_count": disturbance_coverage_failures,
        "full_future_inner_feasible_count": cohort_count,
        "preview_recovery": [
            {
                "preview_horizon_s": horizon,
                "recovered_count": recovered_counts[horizon],
                "recovery_fraction": curve[horizon],
            }
            for horizon in PREVIEW_HORIZONS_S
        ],
        "recovery_curve": curve,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs=2, type=Path)
    args = parser.parse_args()
    validate_paths(args.bags)

    episodes = [evaluate_episode(path) for path in args.bags]
    curves = [item["recovery_curve"] for item in episodes]
    full_future_consistent = all(
        curve[1.00] + 1.0e-12 >= FULL_FUTURE_PROVENANCE_MIN for curve in curves
    )
    h50 = first_common_horizon(curves, RECOVERY_HALF)
    h80 = first_common_horizon(curves, RECOVERY_PRIMARY)
    conclusion = classification(h80, full_future_consistent)

    payload = {
        "schema_version": 1,
        "ground_truth_usage": "offline future deck-acceleration preview timescale diagnosis only",
        "new_sitl_run": False,
        "horizon_s": HORIZON_S,
        "preview_horizons_s": list(PREVIEW_HORIZONS_S),
        "forecast_semantics": "GT prefix for tau < H, then ZOH of last previewed acceleration; H=0 is current acceleration ZOH",
        "episodes": [
            {key: value for key, value in item.items() if key != "recovery_curve"}
            for item in episodes
        ],
        "gate": {
            "full_future_recovery_consistent": full_future_consistent,
            "H50_s": h50,
            "H80_s": h80,
            "current_trusted_horizontal_position_horizon_s": 0.55,
        },
        "conclusion": conclusion,
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if conclusion != INSUFFICIENT else 2


if __name__ == "__main__":
    raise SystemExit(main())
