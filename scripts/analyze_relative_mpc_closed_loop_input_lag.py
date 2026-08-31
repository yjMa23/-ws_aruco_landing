#!/usr/bin/env python3
"""Test whether a fixed acceleration-feedforward input lag explains the Relative MPC model gap.

Ground Truth is offline-only.  Seed-1 combined/rigid episodes select one global lag from
0..0.25 s in 0.025 s increments.  The lag and linear coefficients are then frozen and
validated on seeds 2/3.  The identified model is

    v_rel_dot(t) = c + k_e e(t) + k_v v_rel(t)
                 + k_u u_mpc(t-lag) + k_d a_deck(t)

The current ideal model remains ``a_deck(t) - u_mpc(t)``.  This script does not modify
online control.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import replace
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from analyze_relative_mpc_closed_loop_model_gap import (
    DynamicsSample,
    design_matrix,
    group_metrics,
    load_episode,
)

LAG_GRID_S = tuple(0.025 * index for index in range(11))
MINIMUM_HELDOUT_RMSE_IMPROVEMENT = 0.25
MINIMUM_HELDOUT_P95_IMPROVEMENT = 0.25


def lagged_samples(samples: Sequence[DynamicsSample], lag_s: float) -> list[DynamicsSample]:
    by_axis: dict[str, list[DynamicsSample]] = {"x": [], "y": []}
    for sample in samples:
        by_axis[sample.axis].append(sample)
    result: list[DynamicsSample] = []
    for axis_samples in by_axis.values():
        axis_samples.sort(key=lambda item: item.time_s)
        times = [item.time_s for item in axis_samples]
        for current in axis_samples:
            query = current.time_s - lag_s
            index = bisect.bisect_left(times, query)
            if index == 0:
                if abs(times[0] - query) > 0.03:
                    continue
                u = axis_samples[0].u
            elif index >= len(times):
                continue
            else:
                before = axis_samples[index - 1]
                after = axis_samples[index]
                span = after.time_s - before.time_s
                if span <= 0.0 or query < before.time_s - 1.0e-9 or query > after.time_s + 1.0e-9:
                    continue
                ratio = (query - before.time_s) / span
                u = before.u + ratio * (after.u - before.u)
            result.append(replace(current, u=u))
    result.sort(key=lambda item: (item.time_s, item.axis))
    return result


def fit_beta(samples: Sequence[DynamicsSample]) -> np.ndarray:
    x, y = design_matrix(samples)
    beta, _, _, _ = np.linalg.lstsq(x, y, rcond=None)
    return beta


def score_development(samples: Sequence[DynamicsSample], beta: np.ndarray) -> tuple[float, float]:
    metrics = group_metrics(samples, beta)
    return (
        float(metrics["identified_model_abs_error_mps2"]["rmse"]),
        float(metrics["identified_model_abs_error_mps2"]["p95"]),
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()

    raw = {bag.parent.name: load_episode(bag) for bag in args.bags}
    development_names = sorted(name for name in raw if name.endswith("_s1"))
    heldout_names = sorted(name for name in raw if not name.endswith("_s1"))
    if len(development_names) < 2 or not heldout_names:
        raise RuntimeError("expected combined/rigid seed1 development plus held-out seeds2/3")

    candidates: list[dict[str, Any]] = []
    for lag_s in LAG_GRID_S:
        dev_by_episode = {
            name: lagged_samples(raw[name], lag_s) for name in development_names
        }
        development = [sample for name in development_names for sample in dev_by_episode[name]]
        beta = fit_beta(development)
        rmse, p95 = score_development(development, beta)
        candidates.append(
            {
                "lag_s": lag_s,
                "development_rmse_mps2": rmse,
                "development_p95_mps2": p95,
                "beta": beta,
            }
        )

    selected = min(candidates, key=lambda item: (item["development_p95_mps2"], item["development_rmse_mps2"], item["lag_s"]))
    lag_s = float(selected["lag_s"])
    beta = selected["beta"]

    episode_metrics: dict[str, Any] = {}
    for name, samples in raw.items():
        episode_metrics[name] = group_metrics(lagged_samples(samples, lag_s), beta)

    heldout = [
        sample
        for name in heldout_names
        for sample in lagged_samples(raw[name], lag_s)
    ]
    heldout_metrics = group_metrics(heldout, beta)
    supported = (
        float(heldout_metrics["rmse_improvement_fraction"]) >= MINIMUM_HELDOUT_RMSE_IMPROVEMENT
        and float(heldout_metrics["p95_improvement_fraction"]) >= MINIMUM_HELDOUT_P95_IMPROVEMENT
        and all(
            float(episode_metrics[name]["rmse_improvement_fraction"]) > 0.0
            and float(episode_metrics[name]["p95_improvement_fraction"]) > 0.0
            for name in heldout_names
        )
    )

    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline system-identification diagnostic only",
        "lag_grid_s": list(LAG_GRID_S),
        "selection_rule": "seed1 combined+rigid minimum development P95, then RMSE, then smaller lag",
        "development_episodes": development_names,
        "heldout_episodes": heldout_names,
        "selected_lag_s": lag_s,
        "selected_coefficients": {
            "c_mps2": float(beta[0]),
            "k_e_s2": float(beta[1]),
            "k_v_s1": float(beta[2]),
            "k_u": float(beta[3]),
            "k_deck_acceleration": float(beta[4]),
        },
        "development_candidates": [
            {
                "lag_s": float(item["lag_s"]),
                "development_rmse_mps2": float(item["development_rmse_mps2"]),
                "development_p95_mps2": float(item["development_p95_mps2"]),
            }
            for item in candidates
        ],
        "pre_registered_gate": {
            "minimum_heldout_rmse_improvement_fraction": MINIMUM_HELDOUT_RMSE_IMPROVEMENT,
            "minimum_heldout_p95_improvement_fraction": MINIMUM_HELDOUT_P95_IMPROVEMENT,
            "all_heldout_episodes_must_improve_rmse_and_p95": True,
        },
        "episodes": episode_metrics,
        "heldout_aggregate": heldout_metrics,
        "lagged_closed_loop_model_supported": supported,
        "conclusion": (
            "LAGGED_CLOSED_LOOP_MODEL_SUPPORTED"
            if supported else "LAGGED_CLOSED_LOOP_MODEL_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
