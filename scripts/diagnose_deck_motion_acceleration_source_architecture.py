#!/usr/bin/env python3
"""Diagnose DeckMotionEstimator horizontal acceleration source architecture.

The scorer reads exactly the two frozen active-control seed1 episodes. Estimator internal
KF/fitted acceleration values are obtained only through production-math replay diagnostics.
Ground Truth is used only after replay for offline current-acceleration scoring and the
frozen 1 s shared-control-set calculation.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

from analyze_readiness_break_local_dynamics import physical_acceleration
from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility import (
    EXPECTED_FULL_FUTURE_COUNTS,
    solve_xy_shared_feasibility,
)
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    EXPECTED_EPISODES,
    HORIZON_STEPS,
    INNER_CONSERVATIVE,
    episode_name,
    future_deck_acceleration,
    solve_xy_feasibility,
)
from evaluate_dynamic_readiness_online_predictor_0p20s_acceleration import (
    TRAJECTORY_BAG_FUTURE_TOLERANCE_S,
    TRAJECTORY_ORIGIN_FUTURE_TOLERANCE_S,
    parse_runtime_trajectories,
    select_causal_forecast,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records
from replay_deck_motion_estimator import (
    build_replay_input,
    compare_replay,
    compare_timing_provenance,
    load_episode_inputs,
    parse_replay_output,
)

MIN_KF_AVAILABILITY = 0.95
MAX_KF_TO_F0_RMSE_RATIO = 0.75
PAIR_TOLERANCE_S = 1.0e-6
SOURCE_MATCH_TOLERANCE = 1.0e-9
EXPECTED_F0_SHARED_COUNTS = {
    "combined_s1_control": 3,
    "rigid_body_motion_s1_control": 1,
}

DOMINANT = "QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR"
KF_NOT_SUPPORTED = "UNDERLYING_KF_ACCELERATION_STATE_NOT_SUPPORTED"
MIXED = "ACCELERATION_SOURCE_ARCHITECTURE_MIXED"
PROVENANCE_FAILURE = "ACCELERATION_SOURCE_DIAGNOSIS_PROVENANCE_FAILURE"


@dataclass(frozen=True)
class AccelerationSourceRecord:
    index: int
    valid: bool
    sample_time_s: float | None
    fit_valid: bool | None
    kf_acceleration_ned_mps2: tuple[float, float, float] | None
    fitted_acceleration_ned_mps2: tuple[float, float, float] | None
    selected_acceleration_ned_mps2: tuple[float, float, float] | None


@dataclass(frozen=True)
class CausalSourceSelection:
    trajectory_index: int
    trajectory_bag_time_s: float
    trajectory_publish_time_s: float
    source: AccelerationSourceRecord


def percentile(values: Sequence[float], probability: float) -> float | None:
    clean = sorted(float(value) for value in values if math.isfinite(float(value)))
    if not clean:
        return None
    position = probability * (len(clean) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return clean[lower]
    weight = position - lower
    return clean[lower] * (1.0 - weight) + clean[upper] * weight


def summary(values: Sequence[float]) -> dict[str, float | int | None]:
    clean = [float(value) for value in values if math.isfinite(float(value))]
    if not clean:
        return {"count": 0, "mean": None, "rmse": None, "p50": None, "p95": None, "max": None}
    return {
        "count": len(clean),
        "mean": sum(clean) / len(clean),
        "rmse": math.sqrt(sum(value * value for value in clean) / len(clean)),
        "p50": percentile(clean, 0.50),
        "p95": percentile(clean, 0.95),
        "max": max(clean),
    }


def vector_metrics(
    sources_xy: Sequence[tuple[float, float]], truths_xy: Sequence[tuple[float, float]]
) -> dict[str, Any]:
    if len(sources_xy) != len(truths_xy):
        raise ValueError("source/truth vector counts must match")
    errors: list[float] = []
    source_norms: list[float] = []
    truth_norms: list[float] = []
    cosines: list[float] = []
    for source, truth in zip(sources_xy, truths_xy):
        sx, sy = source
        tx, ty = truth
        values = (sx, sy, tx, ty)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("acceleration vectors must be finite")
        errors.append(math.hypot(sx - tx, sy - ty))
        source_norm = math.hypot(sx, sy)
        truth_norm = math.hypot(tx, ty)
        source_norms.append(source_norm)
        truth_norms.append(truth_norm)
        if source_norm > 1.0e-12 and truth_norm > 1.0e-12:
            cosines.append((sx * tx + sy * ty) / (source_norm * truth_norm))
    return {
        "vector_error_mps2": summary(errors),
        "source_norm_mps2": summary(source_norms),
        "truth_norm_mps2": summary(truth_norms),
        "direction_cosine": summary(cosines),
    }


def inject_acceleration_source_queries(replay_input: str) -> str:
    lines: list[str] = []
    for line in replay_input.splitlines():
        lines.append(line)
        if line.startswith("PREDICT "):
            fields = line.split()
            if len(fields) != 3:
                raise RuntimeError(f"malformed PREDICT line: {line}")
            lines.append(f"ACCEL_SOURCE {fields[1]}")
    return "\n".join(lines) + "\n"


def _finite_tuple(values: Sequence[float]) -> tuple[float, ...]:
    output = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in output):
        raise RuntimeError("acceleration source replay contains nonfinite value")
    return output


def parse_acceleration_source_output(text: str) -> dict[int, AccelerationSourceRecord]:
    records: dict[int, AccelerationSourceRecord] = {}
    for line in text.splitlines():
        fields = line.split("\t")
        if not fields or fields[0] != "A":
            continue
        if len(fields) < 3:
            raise RuntimeError(f"malformed acceleration-source line: {line}")
        index = int(fields[1])
        if index in records:
            raise RuntimeError(f"duplicate acceleration-source index: {index}")
        valid = fields[2] == "1"
        if not valid:
            if len(fields) != 3:
                raise RuntimeError(f"invalid acceleration-source field count: {len(fields)}")
            records[index] = AccelerationSourceRecord(index, False, None, None, None, None, None)
            continue
        if len(fields) != 14:
            raise RuntimeError(f"unexpected acceleration-source field count for {index}: {len(fields)}")
        sample_time_s = float(fields[3])
        fit_flag = int(fields[4])
        if fit_flag not in (0, 1) or not math.isfinite(sample_time_s):
            raise RuntimeError(f"invalid acceleration-source metadata for {index}")
        values = _finite_tuple(float(value) for value in fields[5:14])
        records[index] = AccelerationSourceRecord(
            index=index,
            valid=True,
            sample_time_s=sample_time_s,
            fit_valid=bool(fit_flag),
            kf_acceleration_ned_mps2=values[0:3],  # type: ignore[arg-type]
            fitted_acceleration_ned_mps2=values[3:6],  # type: ignore[arg-type]
            selected_acceleration_ned_mps2=values[6:9],  # type: ignore[arg-type]
        )
    return records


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


def run_source_replay(
    episode_dir: Path, executable: Path
) -> tuple[dict[int, AccelerationSourceRecord], dict[str, Any], dict[str, Any]]:
    inputs = load_episode_inputs(episode_dir / "bag", require_provenance=True)
    replay_input = build_replay_input(episode_dir, inputs, require_provenance=True)
    completed = subprocess.run(
        [str(executable)],
        input=inject_acceleration_source_queries(replay_input),
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"acceleration-source replay failed for {episode_dir.name}: {completed.stderr.strip()}"
        )
    predictions, _updates, timings = parse_replay_output(completed.stdout)
    equivalence, _frames = compare_replay(inputs["trajectories"], predictions)
    timing_metrics = compare_timing_provenance(inputs["odometry_timing"], timings)
    ordering_metrics = inputs.get("estimator_event_ordering")
    equivalence["timing_provenance_pass"] = bool(timing_metrics["pass"])
    equivalence["estimator_event_ordering_pass"] = bool(
        ordering_metrics is not None and ordering_metrics["pass"]
    )
    equivalence["strict_equivalence_pass"] = bool(
        equivalence["strict_equivalence_pass"]
        and equivalence["timing_provenance_pass"]
        and equivalence["estimator_event_ordering_pass"]
    )
    sources = parse_acceleration_source_output(completed.stdout)
    return sources, inputs, equivalence


def select_causal_source(
    trajectories: Sequence[Any],
    sources: dict[int, AccelerationSourceRecord],
    control_bag_time_s: float,
    control_query_time_s: float,
) -> CausalSourceSelection | None:
    bag_times = [float(item.bag_time_s) for item in trajectories]
    upper = bisect.bisect_right(
        bag_times, control_bag_time_s + TRAJECTORY_BAG_FUTURE_TOLERANCE_S
    )
    for position in range(upper - 1, -1, -1):
        trajectory = trajectories[position]
        if trajectory.publish_time_s > control_query_time_s + TRAJECTORY_ORIGIN_FUTURE_TOLERANCE_S:
            continue
        source = sources.get(int(trajectory.index))
        if source is None or not source.valid:
            continue
        return CausalSourceSelection(
            int(trajectory.index),
            float(trajectory.bag_time_s),
            float(trajectory.publish_time_s),
            source,
        )
    return None


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    ratios = [float(item["kf_to_f0_rmse_ratio"]) for item in episodes]
    improvements = [
        int(item["k0_shared_feasible_count"]) > int(item["f0_shared_feasible_count"])
        for item in episodes
    ]
    ratio_pass = [value <= MAX_KF_TO_F0_RMSE_RATIO + 1.0e-12 for value in ratios]
    if all(ratio_pass) and all(improvements):
        return DOMINANT
    if len(set(ratio_pass)) > 1 or len(set(improvements)) > 1:
        return MIXED
    return KF_NOT_SUPPORTED


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    bag = episode_dir / "bag"
    sources, replay_inputs, replay_equivalence = run_source_replay(episode_dir, executable)
    trajectories = replay_inputs["trajectories"]
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    runtime_trajectories, invalid_runtime_trajectory_count = parse_runtime_trajectories(bag)
    physical_deck, _physical_uav = load_physical_truth(bag)

    full_future_count = 0
    source_available_count = 0
    fit_valid_count = 0
    f0_shared_count = 0
    k0_shared_count = 0
    source_pair_failures = 0
    runtime_pair_failures = 0
    source_runtime_pair_mismatches = 0
    selected_prediction_mismatch_count = 0
    selected_fitted_mismatch_count = 0
    selected_runtime_max_error = 0.0
    selected_prediction_max_error = 0.0
    f0_vectors: list[tuple[float, float]] = []
    k0_vectors: list[tuple[float, float]] = []
    truth_vectors: list[tuple[float, float]] = []

    prediction_by_index = {item.index: item for item in trajectories}
    for source_index, source in sources.items():
        trajectory = prediction_by_index.get(source_index)
        if trajectory is None or not source.valid or source.selected_acceleration_ned_mps2 is None:
            continue
        prediction_error = math.hypot(
            source.selected_acceleration_ned_mps2[0] - trajectory.linear_acceleration[0],
            source.selected_acceleration_ned_mps2[1] - trajectory.linear_acceleration[1],
        )
        selected_prediction_max_error = max(selected_prediction_max_error, prediction_error)
        if prediction_error > SOURCE_MATCH_TOLERANCE:
            selected_prediction_mismatch_count += 1
        if source.fit_valid:
            assert source.fitted_acceleration_ned_mps2 is not None
            fit_error = math.hypot(
                source.selected_acceleration_ned_mps2[0] - source.fitted_acceleration_ned_mps2[0],
                source.selected_acceleration_ned_mps2[1] - source.fitted_acceleration_ned_mps2[1],
            )
            if fit_error > SOURCE_MATCH_TOLERANCE:
                selected_fitted_mismatch_count += 1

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
        actual_result = solve_xy_feasibility(sample, previous_control, actual, INNER_CONSERVATIVE)
        if not bool(actual_result["feasible"]):
            continue
        full_future_count += 1

        control_query_time_s = record.value("query_time_s")
        source_selection = select_causal_source(
            trajectories, sources, sample.time_s, control_query_time_s
        )
        if source_selection is None:
            source_pair_failures += 1
            continue
        runtime_selection = select_causal_forecast(
            runtime_trajectories, sample.time_s, control_query_time_s
        )
        if runtime_selection is None:
            runtime_pair_failures += 1
            continue
        source = source_selection.source
        assert source.kf_acceleration_ned_mps2 is not None
        assert source.selected_acceleration_ned_mps2 is not None
        f0 = (
            source.selected_acceleration_ned_mps2[0],
            source.selected_acceleration_ned_mps2[1],
        )
        k0 = (
            source.kf_acceleration_ned_mps2[0],
            source.kf_acceleration_ned_mps2[1],
        )
        runtime_f0 = runtime_selection.accelerations_xy[0]
        runtime_error = math.hypot(f0[0] - runtime_f0[0], f0[1] - runtime_f0[1])
        selected_runtime_max_error = max(selected_runtime_max_error, runtime_error)
        if (
            abs(source_selection.trajectory_bag_time_s - runtime_selection.trajectory.bag_time_s)
            > TRAJECTORY_BAG_FUTURE_TOLERANCE_S
            or abs(
                source_selection.trajectory_publish_time_s
                - runtime_selection.trajectory.origin_time_s
            ) > PAIR_TOLERANCE_S
        ):
            source_runtime_pair_mismatches += 1

        truth = physical_acceleration(physical_deck, sample.time_s)
        if truth is None:
            continue
        truth_xy = (float(truth[0]), float(truth[1]))
        if not all(math.isfinite(value) for value in (*f0, *k0, *truth_xy)):
            continue
        source_available_count += 1
        fit_valid_count += int(bool(source.fit_valid))
        f0_vectors.append(f0)
        k0_vectors.append(k0)
        truth_vectors.append(truth_xy)

        f0_zoh = [f0] * HORIZON_STEPS
        k0_zoh = [k0] * HORIZON_STEPS
        if solve_xy_shared_feasibility(sample, previous_control, actual, f0_zoh):
            f0_shared_count += 1
        if solve_xy_shared_feasibility(sample, previous_control, actual, k0_zoh):
            k0_shared_count += 1

    f0_metrics = vector_metrics(f0_vectors, truth_vectors)
    k0_metrics = vector_metrics(k0_vectors, truth_vectors)
    f0_rmse = f0_metrics["vector_error_mps2"]["rmse"]
    k0_rmse = k0_metrics["vector_error_mps2"]["rmse"]
    ratio = (
        float(k0_rmse) / float(f0_rmse)
        if f0_rmse is not None and k0_rmse is not None and float(f0_rmse) > 0.0
        else math.inf
    )
    availability = source_available_count / full_future_count if full_future_count else 0.0
    return {
        "episode": episode_dir.name,
        "bag": str(bag),
        "replay_equivalence": replay_equivalence,
        "replay_acceleration_source_record_count": len(sources),
        "invalid_runtime_trajectory_message_count": invalid_runtime_trajectory_count,
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_dir.name],
        "source_available_count": source_available_count,
        "kf_availability_fraction": availability,
        "fit_valid_count": fit_valid_count,
        "fit_valid_fraction": fit_valid_count / source_available_count if source_available_count else 0.0,
        "source_pair_failure_count": source_pair_failures,
        "runtime_pair_failure_count": runtime_pair_failures,
        "source_runtime_pair_mismatch_count": source_runtime_pair_mismatches,
        "selected_prediction_mismatch_count": selected_prediction_mismatch_count,
        "selected_prediction_max_error_mps2": selected_prediction_max_error,
        "selected_fitted_mismatch_count": selected_fitted_mismatch_count,
        "f0_runtime_baseline_max_error_mps2": selected_runtime_max_error,
        "f0": f0_metrics,
        "k0": k0_metrics,
        "kf_to_f0_rmse_ratio": ratio,
        "f0_shared_feasible_count": f0_shared_count,
        "expected_f0_shared_feasible_count": EXPECTED_F0_SHARED_COUNTS[episode_dir.name],
        "k0_shared_feasible_count": k0_shared_count,
        "k0_shared_improvement_count": k0_shared_count - f0_shared_count,
    }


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
    provenance_ok = all(
        bool(item["replay_equivalence"]["strict_equivalence_pass"])
        and int(item["full_future_inner_count"]) == int(item["expected_full_future_inner_count"])
        and float(item["kf_availability_fraction"]) >= MIN_KF_AVAILABILITY
        and int(item["f0_shared_feasible_count"]) == int(item["expected_f0_shared_feasible_count"])
        and int(item["source_runtime_pair_mismatch_count"]) == 0
        and int(item["selected_prediction_mismatch_count"]) == 0
        and int(item["selected_fitted_mismatch_count"]) == 0
        and float(item["f0_runtime_baseline_max_error_mps2"]) <= SOURCE_MATCH_TOLERANCE
        for item in episodes
    )
    conclusion = classify(episodes, provenance_ok)
    payload = {
        "schema_version": 1,
        "ground_truth_usage": "offline current-acceleration scoring and 1 s actual-vs-source shared-control-set qualification only",
        "new_sitl_run": False,
        "production_estimator_behavior_modified": False,
        "episodes": episodes,
        "gate": {
            "minimum_kf_availability": MIN_KF_AVAILABILITY,
            "maximum_kf_to_f0_rmse_ratio": MAX_KF_TO_F0_RMSE_RATIO,
            "expected_full_future_inner_counts": EXPECTED_FULL_FUTURE_COUNTS,
            "expected_f0_shared_counts": EXPECTED_F0_SHARED_COUNTS,
            "source_match_tolerance": SOURCE_MATCH_TOLERANCE,
            "provenance_pass": provenance_ok,
        },
        "conclusion": conclusion,
    }
    text = json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output is not None:
        args.output.write_text(text, encoding="utf-8")
    print(text, end="")
    return 0 if conclusion == DOMINANT else 2


if __name__ == "__main__":
    raise SystemExit(main())
