#!/usr/bin/env python3
"""Diagnose temporal lag/amplitude structure of DeckMotionEstimator K0 acceleration error."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any, Callable, Sequence

from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_deck_motion_acceleration_source_architecture import (
    run_source_replay,
    select_causal_source,
    summary,
)
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility import (
    EXPECTED_FULL_FUTURE_COUNTS,
)
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    EXPECTED_EPISODES,
    INNER_CONSERVATIVE,
    future_deck_acceleration,
    solve_xy_feasibility,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records
from analyze_readiness_break_local_dynamics import physical_acceleration

LAG_GRID_S = (0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30)
BASELINE_TOLERANCE = 1.0e-9
LAG_MIN_S = 0.05
LAG_CONSISTENCY_TOLERANCE_S = 0.05
MAX_LAG_RMSE_RATIO = 0.75
MIN_DIRECTION_COSINE_MEDIAN = 0.80
MAX_GAIN_RMSE_RATIO = 0.75
VECTOR_EPSILON = 1.0e-12

EXPECTED_K0_ZERO_LAG_RMSE = {
    "combined_s1_control": 0.3971665641003438,
    "rigid_body_motion_s1_control": 0.37236721407163076,
}

LAG_DOMINANT = "KF_ACCELERATION_TEMPORAL_LAG_DOMINANT"
AMPLITUDE_DOMINANT = "KF_ACCELERATION_AMPLITUDE_ATTENUATION_DOMINANT"
LOW_ORDER_NOT_SUPPORTED = "KF_ACCELERATION_LOW_ORDER_TEMPORAL_STRUCTURE_NOT_SUPPORTED"
MIXED = "KF_ACCELERATION_TEMPORAL_STRUCTURE_MIXED"
PROVENANCE_FAILURE = "KF_ACCELERATION_TEMPORAL_STRUCTURE_PROVENANCE_FAILURE"

Vector2 = tuple[float, float]
TimedVector = tuple[float, Vector2]
TruthLookup = Callable[[float], Vector2 | None]


def validate_episode_dirs(paths: Sequence[Path]) -> None:
    names = [path.name for path in paths]
    if len(paths) != len(EXPECTED_EPISODES) or frozenset(names) != EXPECTED_EPISODES:
        raise ValueError(f"episode dirs must be exactly {sorted(EXPECTED_EPISODES)}")
    if len({str(path.resolve()) for path in paths}) != len(paths):
        raise ValueError("episode dirs must be unique")
    for path in paths:
        if not (path / "bag" / "metadata.yaml").is_file():
            raise ValueError(f"missing rosbag metadata: {path / 'bag' / 'metadata.yaml'}")
        if not (path / "controller_config.yaml").is_file():
            raise ValueError(f"missing controller config: {path / 'controller_config.yaml'}")


def direction_cosine(source: Vector2, truth: Vector2) -> float | None:
    sx, sy = source
    tx, ty = truth
    source_norm = math.hypot(sx, sy)
    truth_norm = math.hypot(tx, ty)
    if source_norm <= VECTOR_EPSILON or truth_norm <= VECTOR_EPSILON:
        return None
    value = (sx * tx + sy * ty) / (source_norm * truth_norm)
    return max(-1.0, min(1.0, value))


def diagnostic_scalar_gain(sources: Sequence[Vector2], truths: Sequence[Vector2]) -> float | None:
    if len(sources) != len(truths):
        raise ValueError("source/truth vector counts must match")
    numerator = 0.0
    denominator = 0.0
    for source, truth in zip(sources, truths):
        sx, sy = source
        tx, ty = truth
        values = (sx, sy, tx, ty)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("gain vectors must be finite")
        numerator += sx * tx + sy * ty
        denominator += sx * sx + sy * sy
    if denominator <= VECTOR_EPSILON:
        return None
    return numerator / denominator


def alignment_metrics(sources: Sequence[Vector2], truths: Sequence[Vector2]) -> dict[str, Any]:
    if len(sources) != len(truths):
        raise ValueError("source/truth vector counts must match")
    errors: list[float] = []
    cosines: list[float] = []
    norm_ratios: list[float] = []
    bias_n: list[float] = []
    bias_e: list[float] = []
    for source, truth in zip(sources, truths):
        sx, sy = source
        tx, ty = truth
        values = (sx, sy, tx, ty)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("alignment vectors must be finite")
        errors.append(math.hypot(sx - tx, sy - ty))
        cosine = direction_cosine(source, truth)
        if cosine is not None:
            cosines.append(cosine)
        truth_norm = math.hypot(tx, ty)
        if truth_norm > VECTOR_EPSILON:
            norm_ratios.append(math.hypot(sx, sy) / truth_norm)
        bias_n.append(sx - tx)
        bias_e.append(sy - ty)

    gain = diagnostic_scalar_gain(sources, truths)
    after_gain_errors: list[float] = []
    if gain is not None:
        after_gain_errors = [
            math.hypot(gain * source[0] - truth[0], gain * source[1] - truth[1])
            for source, truth in zip(sources, truths)
        ]
    before = summary(errors)
    after = summary(after_gain_errors)
    before_rmse = before["rmse"]
    after_rmse = after["rmse"]
    gain_ratio = (
        float(after_rmse) / float(before_rmse)
        if before_rmse is not None and after_rmse is not None and float(before_rmse) > 0.0
        else None
    )
    return {
        "count": len(errors),
        "vector_error_mps2": before,
        "direction_cosine": summary(cosines),
        "source_to_truth_norm_ratio": summary(norm_ratios),
        "signed_bias_n_mps2": sum(bias_n) / len(bias_n) if bias_n else None,
        "signed_bias_e_mps2": sum(bias_e) / len(bias_e) if bias_e else None,
        "diagnostic_scalar_gain": gain,
        "after_gain_vector_error_mps2": after,
        "after_gain_rmse_ratio": gain_ratio,
    }


def build_lag_profile(
    source_samples: Sequence[TimedVector],
    truth_lookup: TruthLookup,
    lag_grid_s: Sequence[float] = LAG_GRID_S,
) -> dict[float, dict[str, Any]]:
    profile: dict[float, dict[str, Any]] = {}
    for lag_s in lag_grid_s:
        if not math.isfinite(float(lag_s)) or lag_s < 0.0:
            raise ValueError("lag grid must be finite and nonnegative")
        sources: list[Vector2] = []
        truths: list[Vector2] = []
        for time_s, source in source_samples:
            truth = truth_lookup(time_s - float(lag_s))
            if truth is None:
                continue
            if not all(math.isfinite(value) for value in (*source, *truth)):
                raise ValueError("lag profile contains nonfinite vector")
            sources.append(source)
            truths.append(truth)
        profile[float(lag_s)] = alignment_metrics(sources, truths)
    return profile


def best_lag(profile: dict[float, dict[str, Any]]) -> float:
    candidates: list[tuple[float, float]] = []
    for lag_s, metrics in profile.items():
        rmse = metrics["vector_error_mps2"]["rmse"]
        if rmse is not None and math.isfinite(float(rmse)):
            candidates.append((float(rmse), float(lag_s)))
    if not candidates:
        raise ValueError("lag profile contains no valid RMSE")
    return min(candidates, key=lambda item: (item[0], item[1]))[1]


def episode_local_mechanism(episode: dict[str, Any]) -> str:
    best = episode["best_alignment"]
    cosine = best["direction_cosine"]["p50"]
    lag_local = bool(
        float(episode["best_lag_s"]) >= LAG_MIN_S - 1.0e-12
        and float(episode["best_to_zero_rmse_ratio"]) <= MAX_LAG_RMSE_RATIO + 1.0e-12
        and cosine is not None
        and float(cosine) >= MIN_DIRECTION_COSINE_MEDIAN - 1.0e-12
    )
    if lag_local:
        return "LAG"
    gain_ratio = best["after_gain_rmse_ratio"]
    amplitude_local = bool(
        gain_ratio is not None
        and float(gain_ratio) <= MAX_GAIN_RMSE_RATIO + 1.0e-12
        and cosine is not None
        and float(cosine) >= MIN_DIRECTION_COSINE_MEDIAN - 1.0e-12
    )
    return "AMPLITUDE" if amplitude_local else "UNSUPPORTED"


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    if len(episodes) != 2:
        raise ValueError("classification requires exactly two episodes")
    mechanisms = [episode_local_mechanism(item) for item in episodes]
    if mechanisms == ["LAG", "LAG"]:
        lag_delta = abs(float(episodes[0]["best_lag_s"]) - float(episodes[1]["best_lag_s"]))
        return LAG_DOMINANT if lag_delta <= LAG_CONSISTENCY_TOLERANCE_S + 1.0e-12 else MIXED
    if mechanisms == ["AMPLITUDE", "AMPLITUDE"]:
        return AMPLITUDE_DOMINANT
    if mechanisms[0] != mechanisms[1] and ("LAG" in mechanisms or "AMPLITUDE" in mechanisms):
        return MIXED
    return LOW_ORDER_NOT_SUPPORTED


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    bag = episode_dir / "bag"
    sources, replay_inputs, replay_equivalence = run_source_replay(episode_dir, executable)
    trajectories = replay_inputs["trajectories"]
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    physical_deck, _physical_uav = load_physical_truth(bag)

    cohort: list[TimedVector] = []
    source_pair_failure_count = 0
    for sample in samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            continue
        actual = future_deck_acceleration(physical_deck, sample.time_s)
        if actual is None:
            continue
        previous_control = (
            record.value("previous_actual_control_n_mps2"),
            record.value("previous_actual_control_e_mps2"),
        )
        if not bool(solve_xy_feasibility(sample, previous_control, actual, INNER_CONSERVATIVE)["feasible"]):
            continue
        selection = select_causal_source(
            trajectories,
            sources,
            sample.time_s,
            record.value("query_time_s"),
        )
        if (
            selection is None
            or selection.source.kf_acceleration_ned_mps2 is None
        ):
            source_pair_failure_count += 1
            continue
        kf = selection.source.kf_acceleration_ned_mps2
        cohort.append((float(sample.time_s), (float(kf[0]), float(kf[1]))))

    def truth_lookup(time_s: float) -> Vector2 | None:
        truth = physical_acceleration(physical_deck, time_s)
        if truth is None:
            return None
        return (float(truth[0]), float(truth[1]))

    profile = build_lag_profile(cohort, truth_lookup)
    selected_lag = best_lag(profile)
    zero = profile[0.0]
    best = profile[selected_lag]
    zero_rmse = zero["vector_error_mps2"]["rmse"]
    best_rmse = best["vector_error_mps2"]["rmse"]
    ratio = (
        float(best_rmse) / float(zero_rmse)
        if zero_rmse is not None and best_rmse is not None and float(zero_rmse) > 0.0
        else None
    )
    return {
        "episode": episode_dir.name,
        "bag": str(bag),
        "replay_equivalence": replay_equivalence,
        "full_future_inner_count": len(cohort),
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_dir.name],
        "source_pair_failure_count": source_pair_failure_count,
        "expected_zero_lag_k0_rmse_mps2": EXPECTED_K0_ZERO_LAG_RMSE[episode_dir.name],
        "lag_profile": {format(lag, ".2f"): metrics for lag, metrics in profile.items()},
        "zero_lag_alignment": zero,
        "best_lag_s": selected_lag,
        "best_alignment": best,
        "best_to_zero_rmse_ratio": ratio,
    }


def provenance_pass(episode: dict[str, Any]) -> bool:
    zero_rmse = episode["zero_lag_alignment"]["vector_error_mps2"]["rmse"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and int(episode["full_future_inner_count"])
        == int(episode["expected_full_future_inner_count"])
        and int(episode["source_pair_failure_count"]) == 0
        and zero_rmse is not None
        and abs(float(zero_rmse) - float(episode["expected_zero_lag_k0_rmse_mps2"]))
        <= BASELINE_TOLERANCE
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode_dirs", nargs=2, type=Path)
    parser.add_argument(
        "--replay-executable",
        type=Path,
        default=Path(
            "install/aruco_precision_landing_cpp/lib/aruco_precision_landing_cpp/"
            "deck_motion_estimator_replay"
        ),
    )
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    validate_episode_dirs(args.episode_dirs)
    if not args.replay_executable.is_file():
        raise SystemExit(f"replay executable not found: {args.replay_executable}")

    episodes = [evaluate_episode(path, args.replay_executable) for path in args.episode_dirs]
    provenance_ok = all(provenance_pass(item) for item in episodes)
    conclusion = classify(episodes, provenance_ok)
    payload = {
        "schema_version": 1,
        "new_sitl_run": False,
        "production_estimator_behavior_modified": False,
        "ground_truth_usage": "offline fixed-lag alignment, amplitude/direction scoring, and classification only",
        "lag_grid_s": list(LAG_GRID_S),
        "episodes": episodes,
        "gate": {
            "lag_min_s": LAG_MIN_S,
            "lag_consistency_tolerance_s": LAG_CONSISTENCY_TOLERANCE_S,
            "maximum_lag_rmse_ratio": MAX_LAG_RMSE_RATIO,
            "minimum_direction_cosine_median": MIN_DIRECTION_COSINE_MEDIAN,
            "maximum_gain_rmse_ratio": MAX_GAIN_RMSE_RATIO,
            "baseline_tolerance": BASELINE_TOLERANCE,
            "provenance_pass": provenance_ok,
        },
        "episode_mechanisms": {
            item["episode"]: episode_local_mechanism(item) for item in episodes
        },
        "conclusion": conclusion,
    }
    text = json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output is not None:
        args.output.write_text(text, encoding="utf-8")
    print(text, end="")
    return 0 if conclusion in (LAG_DOMINANT, AMPLITUDE_DOMINANT) else 2


if __name__ == "__main__":
    raise SystemExit(main())
