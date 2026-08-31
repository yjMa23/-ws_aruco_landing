#!/usr/bin/env python3
"""Held-out ARX diagnosis for the Relative MPC closed-loop dynamics.

This is offline evidence only.  Ground Truth is used to reconstruct deck-relative
position/velocity and deck acceleration.  Nothing from this script is consumed by
online control.

The current Relative MPC assumes the ideal discrete model

    e[k+1] = e[k] + dt * v_rel[k]
    v_rel[k+1] = v_rel[k] + dt * (a_deck[k] - u_mpc[k])

but ``u_mpc`` is only PX4 acceleration feedforward.  This script tests whether a
single isotropic ARX model with one sample of memory generalizes better:

    v_rel[k+1] = b0 + b_e e[k] + b_v0 v[k] + b_v1 v[k-1]
                 + b_u0 u[k] + b_u1 u[k-1]
                 + b_a0 a[k] + b_a1 a[k-1]

Development episodes are combined_s1 and rigid_body_motion_s1.  The coefficients
are frozen and evaluated unchanged on seeds 2/3.  In addition to teacher-forced
one-step error, a 1 s open-loop state rollout is evaluated while replaying only the
recorded future control/disturbance sequence.  The ARX candidate is supported only
if held-out one-step and 1 s rollout RMSE/P95 all improve by at least 25% relative
to the current ideal model, with no held-out episode P95 regression.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Sequence

import numpy as np

from analyze_relative_mpc_closed_loop_model_gap import DynamicsSample, load_episode
from analyze_direct_relative_velocity_estimator import percentile

MIN_IMPROVEMENT = 0.25
MAX_GAP_S = 0.08
MIN_GAP_S = 0.02
ROLLOUT_HORIZON_S = 1.0


@dataclass(frozen=True)
class Transition:
    episode: str
    axis: str
    time_s: float
    dt_s: float
    e: float
    v: float
    v_prev: float
    u: float
    u_prev: float
    a: float
    a_prev: float
    next_v: float


def summarize(values: Sequence[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "rmse": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(values),
        "rmse": math.sqrt(sum(value * value for value in values) / len(values)),
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "max": max(values),
    }


def group_sequences(samples: Sequence[DynamicsSample]) -> dict[tuple[str, str], list[DynamicsSample]]:
    groups: dict[tuple[str, str], list[DynamicsSample]] = {}
    for sample in samples:
        groups.setdefault((sample.episode, sample.axis), []).append(sample)
    for values in groups.values():
        values.sort(key=lambda item: item.time_s)
    return groups


def transitions(samples: Sequence[DynamicsSample]) -> list[Transition]:
    result: list[Transition] = []
    for (episode, axis), sequence in group_sequences(samples).items():
        for index in range(1, len(sequence) - 1):
            prev = sequence[index - 1]
            current = sequence[index]
            nxt = sequence[index + 1]
            dt_prev = current.time_s - prev.time_s
            dt_s = nxt.time_s - current.time_s
            if not (MIN_GAP_S <= dt_prev <= MAX_GAP_S and MIN_GAP_S <= dt_s <= MAX_GAP_S):
                continue
            result.append(
                Transition(
                    episode=episode,
                    axis=axis,
                    time_s=current.time_s,
                    dt_s=dt_s,
                    e=current.e,
                    v=current.v_rel,
                    v_prev=prev.v_rel,
                    u=current.u,
                    u_prev=prev.u,
                    a=current.a_deck,
                    a_prev=prev.a_deck,
                    next_v=nxt.v_rel,
                )
            )
    return result


def feature(row: Transition, e: float | None = None, v: float | None = None, v_prev: float | None = None) -> np.ndarray:
    return np.asarray(
        [
            1.0,
            row.e if e is None else e,
            row.v if v is None else v,
            row.v_prev if v_prev is None else v_prev,
            row.u,
            row.u_prev,
            row.a,
            row.a_prev,
        ],
        dtype=float,
    )


def fit_model(rows: Sequence[Transition]) -> tuple[np.ndarray, dict[str, float]]:
    x = np.vstack([feature(row) for row in rows])
    y = np.asarray([row.next_v for row in rows], dtype=float)
    beta, _, _, _ = np.linalg.lstsq(x, y, rcond=None)
    singular_values = np.linalg.svd(x, compute_uv=False)
    condition = float(singular_values[0] / singular_values[-1]) if singular_values[-1] > 0 else math.inf
    return beta, {"sample_count": float(len(rows)), "design_condition_number": condition}


def ideal_next(row: Transition, e: float | None = None, v: float | None = None) -> tuple[float, float]:
    current_e = row.e if e is None else e
    current_v = row.v if v is None else v
    next_e = current_e + row.dt_s * current_v
    next_v = current_v + row.dt_s * (row.a - row.u)
    return next_e, next_v


def one_step_metrics(rows: Sequence[Transition], beta: np.ndarray) -> dict[str, Any]:
    ideal_errors: list[float] = []
    arx_errors: list[float] = []
    per_episode: dict[str, dict[str, list[float]]] = {}
    for row in rows:
        _, ideal_v = ideal_next(row)
        arx_v = float(feature(row) @ beta)
        ideal_error = abs(ideal_v - row.next_v)
        arx_error = abs(arx_v - row.next_v)
        ideal_errors.append(ideal_error)
        arx_errors.append(arx_error)
        bucket = per_episode.setdefault(row.episode, {"ideal": [], "arx": []})
        bucket["ideal"].append(ideal_error)
        bucket["arx"].append(arx_error)

    ideal = summarize(ideal_errors)
    arx = summarize(arx_errors)
    output: dict[str, Any] = {
        "ideal_abs_error_mps": ideal,
        "arx_abs_error_mps": arx,
        "rmse_improvement_fraction": (float(ideal["rmse"]) - float(arx["rmse"])) / float(ideal["rmse"]),
        "p95_improvement_fraction": (float(ideal["p95"]) - float(arx["p95"])) / float(ideal["p95"]),
        "episodes": {},
    }
    for episode, values in sorted(per_episode.items()):
        ideal_ep = summarize(values["ideal"])
        arx_ep = summarize(values["arx"])
        output["episodes"][episode] = {
            "ideal_abs_error_mps": ideal_ep,
            "arx_abs_error_mps": arx_ep,
            "p95_not_regressed": float(arx_ep["p95"]) <= float(ideal_ep["p95"]),
        }
    return output


def contiguous_sequences(rows: Sequence[Transition]) -> dict[tuple[str, str], list[Transition]]:
    grouped: dict[tuple[str, str], list[Transition]] = {}
    for row in rows:
        grouped.setdefault((row.episode, row.axis), []).append(row)
    for values in grouped.values():
        values.sort(key=lambda item: item.time_s)
    return grouped


def rollout_metrics(rows: Sequence[Transition], beta: np.ndarray) -> dict[str, Any]:
    ideal_errors: list[float] = []
    arx_errors: list[float] = []
    per_episode: dict[str, dict[str, list[float]]] = {}
    horizon_steps_used: list[int] = []

    for (episode, _axis), sequence in contiguous_sequences(rows).items():
        if len(sequence) < 4:
            continue
        # Each Transition at index j predicts the next velocity.  Start from recorded
        # e/v/v_prev, then recursively propagate the model while replaying only the
        # recorded u/a sequence.
        for start in range(0, len(sequence) - 2):
            total = 0.0
            end = start
            while end < len(sequence) and total < ROLLOUT_HORIZON_S - 1.0e-9:
                if end > start:
                    gap = sequence[end].time_s - sequence[end - 1].time_s
                    if not (MIN_GAP_S <= gap <= MAX_GAP_S):
                        break
                total += sequence[end].dt_s
                end += 1
            if total < ROLLOUT_HORIZON_S - 0.05 or end > len(sequence):
                continue

            first = sequence[start]
            ideal_e = first.e
            ideal_v = first.v
            arx_e = first.e
            arx_v = first.v
            arx_v_prev = first.v_prev
            steps = 0
            for index in range(start, end):
                row = sequence[index]
                ideal_e, ideal_v = ideal_next(row, ideal_e, ideal_v)
                arx_next_v = float(feature(row, arx_e, arx_v, arx_v_prev) @ beta)
                arx_next_e = arx_e + row.dt_s * arx_v
                arx_v_prev, arx_v, arx_e = arx_v, arx_next_v, arx_next_e
                steps += 1

            # The final row's next_v is the measured target at the same horizon end.
            truth_v = sequence[end - 1].next_v
            ideal_error = abs(ideal_v - truth_v)
            arx_error = abs(arx_v - truth_v)
            ideal_errors.append(ideal_error)
            arx_errors.append(arx_error)
            horizon_steps_used.append(steps)
            bucket = per_episode.setdefault(episode, {"ideal": [], "arx": []})
            bucket["ideal"].append(ideal_error)
            bucket["arx"].append(arx_error)

    ideal = summarize(ideal_errors)
    arx = summarize(arx_errors)
    output: dict[str, Any] = {
        "horizon_s": ROLLOUT_HORIZON_S,
        "rollout_count": len(ideal_errors),
        "horizon_steps": summarize([float(value) for value in horizon_steps_used]),
        "ideal_abs_velocity_error_mps": ideal,
        "arx_abs_velocity_error_mps": arx,
        "rmse_improvement_fraction": (float(ideal["rmse"]) - float(arx["rmse"])) / float(ideal["rmse"]),
        "p95_improvement_fraction": (float(ideal["p95"]) - float(arx["p95"])) / float(ideal["p95"]),
        "episodes": {},
    }
    for episode, values in sorted(per_episode.items()):
        ideal_ep = summarize(values["ideal"])
        arx_ep = summarize(values["arx"])
        output["episodes"][episode] = {
            "ideal_abs_velocity_error_mps": ideal_ep,
            "arx_abs_velocity_error_mps": arx_ep,
            "p95_not_regressed": float(arx_ep["p95"]) <= float(ideal_ep["p95"]),
        }
    return output


def all_episode_p95_non_regressed(metrics: dict[str, Any]) -> bool:
    return all(bool(value["p95_not_regressed"]) for value in metrics["episodes"].values())


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()

    episode_samples = {bag.parent.name: load_episode(bag) for bag in args.bags}
    development_names = sorted(name for name in episode_samples if name.endswith("_s1"))
    heldout_names = sorted(name for name in episode_samples if not name.endswith("_s1"))
    if len(development_names) != 2 or not heldout_names:
        raise RuntimeError("expected exactly combined/rigid seed1 development plus held-out seeds2/3")

    development_samples = [sample for name in development_names for sample in episode_samples[name]]
    heldout_samples = [sample for name in heldout_names for sample in episode_samples[name]]
    development_rows = transitions(development_samples)
    heldout_rows = transitions(heldout_samples)
    if len(development_rows) < 100 or len(heldout_rows) < 100:
        raise RuntimeError("insufficient contiguous transition samples")

    beta, fit_info = fit_model(development_rows)
    one_step = one_step_metrics(heldout_rows, beta)
    rollout = rollout_metrics(heldout_rows, beta)

    gates = {
        "heldout_one_step_rmse_improvement_ge_25pct": one_step["rmse_improvement_fraction"] >= MIN_IMPROVEMENT,
        "heldout_one_step_p95_improvement_ge_25pct": one_step["p95_improvement_fraction"] >= MIN_IMPROVEMENT,
        "heldout_one_step_each_episode_p95_not_regressed": all_episode_p95_non_regressed(one_step),
        "heldout_1s_rollout_rmse_improvement_ge_25pct": rollout["rmse_improvement_fraction"] >= MIN_IMPROVEMENT,
        "heldout_1s_rollout_p95_improvement_ge_25pct": rollout["p95_improvement_fraction"] >= MIN_IMPROVEMENT,
        "heldout_1s_rollout_each_episode_p95_not_regressed": all_episode_p95_non_regressed(rollout),
    }
    supported = all(gates.values())
    names = [
        "bias",
        "e",
        "v_k",
        "v_k_minus_1",
        "u_k",
        "u_k_minus_1",
        "a_deck_k",
        "a_deck_k_minus_1",
    ]
    result = {
        "schema_version": 1,
        "ground_truth_usage": "offline model-identification evidence only",
        "development_episodes": development_names,
        "heldout_episodes": heldout_names,
        "candidate_model": "one-memory isotropic ARX relative-velocity dynamics",
        "coefficients": {name: float(value) for name, value in zip(names, beta, strict=True)},
        "fit": fit_info,
        "pre_registered_minimum_improvement_fraction": MIN_IMPROVEMENT,
        "heldout_one_step": one_step,
        "heldout_1s_rollout": rollout,
        "gates": gates,
        "supported": supported,
        "conclusion": (
            "RELATIVE_MPC_ARX_DYNAMICS_SUPPORTED"
            if supported
            else "RELATIVE_MPC_ARX_DYNAMICS_NOT_SUPPORTED"
        ),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if supported else 1


if __name__ == "__main__":
    raise SystemExit(main())
