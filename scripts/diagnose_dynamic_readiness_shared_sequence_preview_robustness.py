#!/usr/bin/env python3
"""Offline shared-sequence preview robustness diagnosis for dynamic readiness.

For each frozen full-future INNER-feasible start and each pre-registered preview horizon,
this evaluator finds whether one acceleration sequence can satisfy INNER readiness under
both the actual future disturbance and the H-second GT-prefix + ZOH forecast disturbance.
Ground Truth is used offline only.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Sequence

from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_dynamic_readiness_minimum_preview_horizon import (
    PREVIEW_HORIZONS_S,
    truncated_disturbance_forecast,
)
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility import (
    EXPECTED_FULL_FUTURE_COUNTS,
    solve_xy_shared_feasibility,
)
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    EXPECTED_EPISODES,
    INNER_CONSERVATIVE,
    episode_name,
    future_deck_acceleration,
    solve_xy_feasibility,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records

EXPECTED_H0_SHARED = {
    "combined_s1_control": 83,
    "rigid_body_motion_s1_control": 75,
}
RECOVERY_HALF = 0.50
RECOVERY_PRIMARY = 0.80
RECOVERY_HIGH = 0.90

SHORT = "SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT"
WITHIN_0P55 = "SHARED_SEQUENCE_ROBUSTNESS_WITHIN_0P55S_SUFFICIENT"
GT_0P55 = "SHARED_SEQUENCE_ROBUSTNESS_GT_0P55S_REQUIRED"
PROVENANCE_FAILURE = "SHARED_SEQUENCE_ROBUSTNESS_PROVENANCE_FAILURE"


def validate_paths(paths: Sequence[Path]) -> None:
    names = [episode_name(path) for path in paths]
    if len(paths) != len(EXPECTED_EPISODES) or frozenset(names) != EXPECTED_EPISODES:
        raise ValueError(f"bags must be exactly {sorted(EXPECTED_EPISODES)}")
    if len({str(path.resolve()) for path in paths}) != len(paths):
        raise ValueError("bags must be unique")


def first_common_horizon(
    episode_curves: Sequence[dict[float, float]], threshold: float
) -> float | None:
    for horizon in PREVIEW_HORIZONS_S:
        if all(curve.get(horizon, 0.0) + 1.0e-12 >= threshold for curve in episode_curves):
            return horizon
    return None


def classify(sh80_s: float | None, provenance_ok: bool) -> str:
    if not provenance_ok or sh80_s is None:
        return PROVENANCE_FAILURE
    if sh80_s <= 0.20 + 1.0e-12:
        return SHORT
    if sh80_s <= 0.55 + 1.0e-12:
        return WITHIN_0P55
    return GT_0P55


def evaluate_episode(bag: Path) -> dict[str, Any]:
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    physical_deck, _physical_uav = load_physical_truth(bag)

    cohort: list[tuple[Any, tuple[float, float], list[tuple[float, float]]]] = []
    record_pair_failures = 0
    disturbance_coverage_failures = 0
    for sample in samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            record_pair_failures += 1
            continue
        actual = future_deck_acceleration(physical_deck, sample.time_s)
        if actual is None:
            disturbance_coverage_failures += 1
            continue
        previous_control = (
            record.value("previous_actual_control_n_mps2"),
            record.value("previous_actual_control_e_mps2"),
        )
        full_result = solve_xy_feasibility(
            sample, previous_control, actual, INNER_CONSERVATIVE
        )
        if bool(full_result["feasible"]):
            cohort.append((sample, previous_control, actual))

    shared_counts = {horizon: 0 for horizon in PREVIEW_HORIZONS_S}
    for sample, previous_control, actual in cohort:
        for horizon in PREVIEW_HORIZONS_S:
            forecast = truncated_disturbance_forecast(actual, horizon)
            shared_counts[horizon] += int(
                solve_xy_shared_feasibility(sample, previous_control, actual, forecast)
            )

    count = len(cohort)
    curve = {
        horizon: (shared_counts[horizon] / count if count else 0.0)
        for horizon in PREVIEW_HORIZONS_S
    }
    return {
        "bag": str(bag),
        "episode": episode_name(bag),
        "sample_count": len(samples),
        "record_pair_failure_count": record_pair_failures,
        "future_disturbance_coverage_failure_count": disturbance_coverage_failures,
        "full_future_inner_count": count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_name(bag)],
        "expected_h0_shared_count": EXPECTED_H0_SHARED[episode_name(bag)],
        "shared_recovery": [
            {
                "preview_horizon_s": horizon,
                "shared_feasible_count": shared_counts[horizon],
                "shared_fraction_of_full_future": curve[horizon],
            }
            for horizon in PREVIEW_HORIZONS_S
        ],
        "curve": curve,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs=2, type=Path)
    args = parser.parse_args()
    validate_paths(args.bags)

    episodes = [evaluate_episode(path) for path in args.bags]
    provenance_ok = all(
        int(item["full_future_inner_count"]) == int(item["expected_full_future_inner_count"])
        and int(item["shared_recovery"][0]["shared_feasible_count"])
        == int(item["expected_h0_shared_count"])
        and int(item["shared_recovery"][-1]["shared_feasible_count"])
        == int(item["expected_full_future_inner_count"])
        for item in episodes
    )
    curves = [item["curve"] for item in episodes]
    sh50 = first_common_horizon(curves, RECOVERY_HALF)
    sh80 = first_common_horizon(curves, RECOVERY_PRIMARY)
    sh90 = first_common_horizon(curves, RECOVERY_HIGH)
    conclusion = classify(sh80, provenance_ok)

    payload = {
        "schema_version": 1,
        "ground_truth_usage": "offline actual-vs-forecast shared-control-set preview diagnosis only",
        "new_sitl_run": False,
        "preview_horizons_s": list(PREVIEW_HORIZONS_S),
        "episodes": [
            {key: value for key, value in item.items() if key != "curve"}
            for item in episodes
        ],
        "gate": {
            "provenance_pass": provenance_ok,
            "SH50_s": sh50,
            "SH80_s": sh80,
            "SH90_s": sh90,
            "current_trusted_horizontal_position_horizon_s": 0.55,
        },
        "conclusion": conclusion,
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if conclusion != PROVENANCE_FAILURE else 2


if __name__ == "__main__":
    raise SystemExit(main())
