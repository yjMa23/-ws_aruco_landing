#!/usr/bin/env python3
"""Stability-constrained ridge identification for the online-input Relative MPC ARX model.

The unconstrained online-input ARX model improves one-step error but diverges over a
1 s rollout.  This script tests one pre-registered stabilization mechanism only:
Tikhonov regularization toward the current ideal discrete model.  The regularizer is
scaled by development-feature variance so the penalty is dimensionally comparable.

Only combined_s1 + rigid_body_motion_s1 select lambda.  A candidate must have the
augmented [e, v, v_prev] state matrix spectral radius < 0.995.  Among stable candidates
the development 1 s rollout P95 selects one lambda.  The frozen model is then evaluated
on seeds2/3.  Held-out one-step and 1 s rollout RMSE/P95 must all improve >=25%, with no
per-episode P95 regression.  Ground Truth remains an offline label only.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from analyze_relative_mpc_arx_online_inputs import (
    MIN_IMPROVEMENT,
    OnlineRow,
    evaluate_one_step,
    evaluate_rollout,
    feature,
    load_online_rows,
    no_episode_regression,
)

LAMBDA_GRID = (0.0, 1.0e-4, 3.0e-4, 1.0e-3, 3.0e-3, 1.0e-2, 3.0e-2, 1.0e-1, 3.0e-1, 1.0, 3.0, 10.0)
MAX_SPECTRAL_RADIUS = 0.995
NOMINAL_DT_S = 0.05


def physical_prior() -> np.ndarray:
    # Ideal discrete relation: v[k+1] = v[k] + dt * (a_est[k] - u[k]).
    return np.asarray([0.0, 0.0, 1.0, 0.0, -NOMINAL_DT_S, 0.0, NOMINAL_DT_S, 0.0], dtype=float)


def fit_ridge(rows: Sequence[OnlineRow], lambda_value: float) -> np.ndarray:
    x = np.vstack([feature(row) for row in rows])
    y = np.asarray([row.truth_next_v for row in rows], dtype=float)
    prior = physical_prior()
    std = np.std(x, axis=0)
    std[0] = 0.0  # Do not regularize the bias.
    penalty = np.diag(std * std)
    scale = float(len(rows)) * lambda_value
    lhs = x.T @ x + scale * penalty
    rhs = x.T @ y + scale * penalty @ prior
    return np.linalg.solve(lhs, rhs)


def spectral_radius(beta: np.ndarray) -> float:
    a = np.asarray(
        [
            [1.0, NOMINAL_DT_S, 0.0],
            [beta[1], beta[2], beta[3]],
            [0.0, 1.0, 0.0],
        ],
        dtype=float,
    )
    return float(max(abs(value) for value in np.linalg.eigvals(a)))


def coefficient_dict(beta: np.ndarray) -> dict[str, float]:
    names = ["bias", "e", "v_k", "v_k_minus_1", "u_k", "u_k_minus_1", "a_est_k", "a_est_k_minus_1"]
    return {name: float(value) for name, value in zip(names, beta, strict=True)}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()

    episode_rows = {bag.parent.name: load_online_rows(bag) for bag in args.bags}
    development_names = sorted(name for name in episode_rows if name.endswith("_s1"))
    heldout_names = sorted(name for name in episode_rows if not name.endswith("_s1"))
    if len(development_names) != 2 or not heldout_names:
        raise RuntimeError("expected combined/rigid seed1 development plus seeds2/3 held-out")
    development = [row for name in development_names for row in episode_rows[name]]
    heldout = [row for name in heldout_names for row in episode_rows[name]]

    candidates: list[dict[str, Any]] = []
    selected_beta: np.ndarray | None = None
    selected_lambda: float | None = None
    selected_score: tuple[float, float] | None = None
    for lambda_value in LAMBDA_GRID:
        beta = fit_ridge(development, lambda_value)
        radius = spectral_radius(beta)
        rollout = evaluate_rollout(development, beta)
        p95 = float(rollout["arx_abs_velocity_error_mps"]["p95"])
        rmse = float(rollout["arx_abs_velocity_error_mps"]["rmse"])
        stable = radius < MAX_SPECTRAL_RADIUS
        candidates.append(
            {
                "lambda": lambda_value,
                "spectral_radius": radius,
                "stable": stable,
                "development_1s_rollout_arx_p95_mps": p95,
                "development_1s_rollout_arx_rmse_mps": rmse,
                "coefficients": coefficient_dict(beta),
            }
        )
        if stable:
            score = (p95, rmse)
            if selected_score is None or score < selected_score:
                selected_score = score
                selected_beta = beta
                selected_lambda = lambda_value

    if selected_beta is None or selected_lambda is None:
        result = {
            "schema_version": 1,
            "ground_truth_usage": "offline next-state label only",
            "development_episodes": development_names,
            "heldout_episodes": heldout_names,
            "lambda_grid": list(LAMBDA_GRID),
            "maximum_spectral_radius": MAX_SPECTRAL_RADIUS,
            "candidates": candidates,
            "supported": False,
            "conclusion": "RELATIVE_MPC_STABLE_ARX_NOT_SUPPORTED_NO_STABLE_CANDIDATE",
        }
        print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
        return 1

    one_step = evaluate_one_step(heldout, selected_beta)
    rollout = evaluate_rollout(heldout, selected_beta)
    radius = spectral_radius(selected_beta)
    gates = {
        "spectral_radius_lt_0p995": radius < MAX_SPECTRAL_RADIUS,
        "one_step_rmse_improvement_ge_25pct": one_step["rmse_improvement_fraction"] >= MIN_IMPROVEMENT,
        "one_step_p95_improvement_ge_25pct": one_step["p95_improvement_fraction"] >= MIN_IMPROVEMENT,
        "one_step_each_episode_p95_not_regressed": no_episode_regression(one_step),
        "rollout_rmse_improvement_ge_25pct": rollout["rmse_improvement_fraction"] >= MIN_IMPROVEMENT,
        "rollout_p95_improvement_ge_25pct": rollout["p95_improvement_fraction"] >= MIN_IMPROVEMENT,
        "rollout_each_episode_p95_not_regressed": no_episode_regression(rollout),
    }
    supported = all(gates.values())
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline next-state label only",
        "development_episodes": development_names,
        "heldout_episodes": heldout_names,
        "lambda_grid": list(LAMBDA_GRID),
        "selection_rule": "minimum development 1s rollout P95, then RMSE, among spectral-radius<0.995 candidates",
        "maximum_spectral_radius": MAX_SPECTRAL_RADIUS,
        "candidates": candidates,
        "selected_lambda": selected_lambda,
        "selected_spectral_radius": radius,
        "selected_coefficients": coefficient_dict(selected_beta),
        "heldout_one_step": one_step,
        "heldout_1s_rollout": rollout,
        "gates": gates,
        "supported": supported,
        "conclusion": "RELATIVE_MPC_STABLE_ARX_SUPPORTED" if supported else "RELATIVE_MPC_STABLE_ARX_NOT_SUPPORTED",
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
