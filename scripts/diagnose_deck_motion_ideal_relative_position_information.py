#!/usr/bin/env python3
"""Offline ideal-relative-position information upper bound for DeckMotionEstimator K0."""
from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_deck_motion_acceleration_source_architecture import (
    select_causal_source,
)
from diagnose_deck_motion_position_innovation_acceleration_information import (
    InputRecord,
    parse_input_records,
)
from diagnose_deck_motion_singer_acceleration_model import (
    CandidateSource,
    EXPECTED_K0_RMSE,
    EXPECTED_K0_SHARED,
    SingerConfig,
    SingerTranslationReplay,
    assemble_xyz,
    constant_acceleration_axis_matrices,
    load_singer_config,
    run_production_replay,
    truth_acceleration_xy,
)
from diagnose_deck_motion_kf_acceleration_temporal_error_structure import (
    LAG_GRID_S,
    alignment_metrics,
    best_lag,
    build_lag_profile,
)
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility import (
    EXPECTED_FULL_FUTURE_COUNTS,
    HORIZON_STEPS,
    solve_xy_shared_feasibility,
)
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    EXPECTED_EPISODES,
    INNER_CONSERVATIVE,
    future_deck_acceleration,
    solve_xy_feasibility,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import load_records

MIN_AVAILABILITY = 0.95
MAX_CURRENT_RMSE_RATIO = 0.60
MAX_BEST_LAG_S = 0.15
MIN_SHARED_MULTIPLIER = 2.0
EXACT_HORIZONTAL_STD_M = 1.0e-6
TIME_TOLERANCE_S = 1.0e-9
CA_ACCELERATION_TOLERANCE_MPS2 = 1.0e-8
BASELINE_TOLERANCE = 1.0e-9

VALUE_DOMINANT = "IDEAL_RELATIVE_POSITION_MEASUREMENT_VALUE_DOMINANT"
WEIGHTING_DOMINANT = "RELATIVE_POSITION_MEASUREMENT_WEIGHTING_OR_BANDWIDTH_DOMINANT"
POSITION_PATH_NOT_SUFFICIENT = "POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT"
MIXED = "IDEAL_RELATIVE_POSITION_INFORMATION_MIXED"
PROVENANCE_FAILURE = "IDEAL_RELATIVE_POSITION_INFORMATION_PROVENANCE_FAILURE"

LOCAL_VALUE = "VALUE"
LOCAL_WEIGHTING = "WEIGHTING"
LOCAL_INSUFFICIENT = "INSUFFICIENT"


@dataclass(frozen=True)
class HeaderXY:
    time_s: float
    north_m: float
    east_m: float


class ConstantAccelerationTranslationReplay(SingerTranslationReplay):
    """Production CA translation mean/covariance with frozen external update-status semantics."""

    def __init__(self, config: SingerConfig) -> None:
        # Parent tau is unused because propagation is overridden; all update/init semantics are reused.
        super().__init__(config, tau_s=1.0)

    def propagate_substep(self, dt_s: float) -> None:
        axis_f, axis_q = constant_acceleration_axis_matrices(
            dt_s, self.config.jerk_std_mps3
        )
        transition = assemble_xyz(axis_f)
        process_covariance = assemble_xyz(axis_q)
        self.state = transition @ self.state
        self.covariance = (
            transition @ self.covariance @ transition.T + process_covariance
        )
        self.covariance = 0.5 * (self.covariance + self.covariance.T)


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


def header_xy_samples(samples: Sequence[Any]) -> list[HeaderXY]:
    unique: dict[float, HeaderXY] = {}
    for sample in samples:
        values = (
            float(sample.header_time_s),
            float(sample.north_m),
            float(sample.east_m),
        )
        if not all(math.isfinite(value) for value in values):
            continue
        unique[values[0]] = HeaderXY(*values)
    return [unique[key] for key in sorted(unique)]


def interpolate_header_xy(samples: Sequence[HeaderXY], time_s: float) -> tuple[float, float] | None:
    if not samples or not math.isfinite(time_s):
        return None
    if time_s < samples[0].time_s - TIME_TOLERANCE_S or time_s > samples[-1].time_s + TIME_TOLERANCE_S:
        return None
    times = [sample.time_s for sample in samples]
    upper = bisect.bisect_left(times, time_s)
    if upper < len(samples) and abs(samples[upper].time_s - time_s) <= TIME_TOLERANCE_S:
        return samples[upper].north_m, samples[upper].east_m
    if upper == 0 or upper >= len(samples):
        return None
    lower = samples[upper - 1]
    higher = samples[upper]
    span = higher.time_s - lower.time_s
    if span <= 0.0:
        return None
    ratio = (time_s - lower.time_s) / span
    north = (1.0 - ratio) * lower.north_m + ratio * higher.north_m
    east = (1.0 - ratio) * lower.east_m + ratio * higher.east_m
    return (north, east) if all(math.isfinite(value) for value in (north, east)) else None


def ideal_relative_xy(
    deck: Sequence[HeaderXY], uav: Sequence[HeaderXY], sample_time_s: float
) -> tuple[float, float] | None:
    deck_xy = interpolate_header_xy(deck, sample_time_s)
    uav_xy = interpolate_header_xy(uav, sample_time_s)
    if deck_xy is None or uav_xy is None:
        return None
    return deck_xy[0] - uav_xy[0], deck_xy[1] - uav_xy[1]


def replace_horizontal_position(record: InputRecord, ideal_xy: tuple[float, float]) -> InputRecord:
    if not all(math.isfinite(value) for value in ideal_xy):
        raise ValueError("ideal relative-position values must be finite")
    return InputRecord(
        index=record.index,
        sample_time_s=record.sample_time_s,
        position_ned_m=(ideal_xy[0], ideal_xy[1], record.position_ned_m[2]),
        uav_velocity_ned_mps=record.uav_velocity_ned_mps,
    )


def build_ideal_inputs(
    recorded_inputs: Sequence[InputRecord], deck_truth: Sequence[Any], uav_truth: Sequence[Any]
) -> tuple[dict[int, InputRecord], dict[str, Any]]:
    deck = header_xy_samples(deck_truth)
    uav = header_xy_samples(uav_truth)
    replacements: dict[int, InputRecord] = {}
    missing: list[int] = []
    for record in recorded_inputs:
        xy = ideal_relative_xy(deck, uav, record.sample_time_s)
        if xy is None:
            missing.append(record.index)
            continue
        replacements[record.index] = replace_horizontal_position(record, xy)
    return replacements, {
        "recorded_input_count": len(recorded_inputs),
        "ideal_input_count": len(replacements),
        "coverage": len(replacements) / len(recorded_inputs) if recorded_inputs else 0.0,
        "missing_input_count": len(missing),
        "first_missing_indices": missing[:10],
        "deck_truth_header_range_s": [deck[0].time_s, deck[-1].time_s] if deck else None,
        "uav_truth_header_range_s": [uav[0].time_s, uav[-1].time_s] if uav else None,
    }


def replay_ca_sources(
    replay_input: str,
    statuses: Sequence[tuple[float, int]],
    config: SingerConfig,
    replacements: dict[int, InputRecord] | None = None,
) -> tuple[dict[int, CandidateSource], dict[str, Any]]:
    recorded = parse_input_records(replay_input)
    if len(recorded) != len(statuses):
        raise RuntimeError(f"CA INPUT/status count mismatch: {len(recorded)} vs {len(statuses)}")
    replay = ConstantAccelerationTranslationReplay(config)
    sources: dict[int, CandidateSource] = {}
    input_index = 0
    replacement_count = 0
    for line in replay_input.splitlines():
        if line.startswith("INPUT "):
            record = recorded[input_index]
            if replacements is not None and record.index in replacements:
                record = replacements[record.index]
                replacement_count += 1
            status_time_s, status = statuses[input_index]
            if abs(status_time_s - record.sample_time_s) > TIME_TOLERANCE_S:
                raise RuntimeError("CA update status time mismatch")
            replay.process(record, status)
            input_index += 1
        elif line.startswith("PREDICT "):
            fields = line.split()
            if len(fields) != 3:
                raise RuntimeError(f"malformed PREDICT line: {line}")
            index = int(fields[1])
            if index in sources:
                raise RuntimeError(f"duplicate CA source index: {index}")
            sources[index] = replay.source(index)
    if input_index != len(recorded):
        raise RuntimeError("CA replay did not consume all INPUT events")
    return sources, {
        "source_record_count": len(sources),
        "input_count": len(recorded),
        "replacement_count": replacement_count,
        "updated_count": replay.updated_count,
        "initialized_count": replay.initialized_count,
        "reinitialized_count": replay.reinitialized_count,
        "rejected_count": replay.rejected_count,
        "nonfinite_count": replay.nonfinite_count,
        "nis_count": len(replay.nis_values),
    }


def compare_ca_to_production(
    ca_sources: dict[int, CandidateSource], production_sources: dict[int, Any]
) -> dict[str, Any]:
    indices = sorted(set(ca_sources) | set(production_sources))
    missing_ca = 0
    missing_production = 0
    validity_mismatch = 0
    sample_time_max_error_s = 0.0
    acceleration_max_error_mps2 = 0.0
    paired = 0
    for index in indices:
        ca = ca_sources.get(index)
        production = production_sources.get(index)
        if ca is None:
            missing_ca += 1
            continue
        if production is None:
            missing_production += 1
            continue
        production_valid = bool(
            production.valid
            and production.sample_time_s is not None
            and production.kf_acceleration_ned_mps2 is not None
        )
        ca_valid = bool(
            ca.valid and ca.sample_time_s is not None and ca.acceleration_ned_mps2 is not None
        )
        if production_valid != ca_valid:
            validity_mismatch += 1
            continue
        if not ca_valid:
            continue
        paired += 1
        sample_time_max_error_s = max(
            sample_time_max_error_s,
            abs(float(ca.sample_time_s) - float(production.sample_time_s)),
        )
        ca_acc = np.asarray(ca.acceleration_ned_mps2, dtype=float)
        production_acc = np.asarray(production.kf_acceleration_ned_mps2, dtype=float)
        acceleration_max_error_mps2 = max(
            acceleration_max_error_mps2,
            float(np.linalg.norm(ca_acc - production_acc)),
        )
    passed = bool(
        missing_ca == 0
        and missing_production == 0
        and validity_mismatch == 0
        and paired == len(indices)
        and sample_time_max_error_s <= TIME_TOLERANCE_S
        and acceleration_max_error_mps2 <= CA_ACCELERATION_TOLERANCE_MPS2
    )
    return {
        "source_union_count": len(indices),
        "paired_valid_count": paired,
        "missing_ca_count": missing_ca,
        "missing_production_count": missing_production,
        "validity_mismatch_count": validity_mismatch,
        "sample_time_max_error_s": sample_time_max_error_s,
        "acceleration_vector_max_error_mps2": acceleration_max_error_mps2,
        "pass": passed,
    }


def material_recovery(candidate: dict[str, Any], minimum_shared_count: int) -> bool:
    ratio = candidate.get("current_rmse_to_k0_ratio")
    lag = candidate.get("best_lag_s")
    return bool(
        float(candidate.get("availability_fraction", 0.0)) >= MIN_AVAILABILITY - 1.0e-12
        and int(candidate.get("future_source_usage_count", 1)) == 0
        and ratio is not None
        and float(ratio) <= MAX_CURRENT_RMSE_RATIO + 1.0e-12
        and lag is not None
        and float(lag) <= MAX_BEST_LAG_S + 1.0e-12
        and int(candidate.get("current_zoh_shared_feasible_count", 0)) >= minimum_shared_count
    )


def local_attribution(episode: dict[str, Any]) -> str:
    if bool(episode["o1_ideal_value_production_covariance"]["material_recovery_pass"]):
        return LOCAL_VALUE
    if bool(episode["o2_ideal_value_near_exact_covariance"]["material_recovery_pass"]):
        return LOCAL_WEIGHTING
    return LOCAL_INSUFFICIENT


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    if len(episodes) != 2:
        raise ValueError("classification requires exactly two episodes")
    local = [local_attribution(item) for item in episodes]
    if local == [LOCAL_VALUE, LOCAL_VALUE]:
        return VALUE_DOMINANT
    if local == [LOCAL_WEIGHTING, LOCAL_WEIGHTING]:
        return WEIGHTING_DOMINANT
    if local == [LOCAL_INSUFFICIENT, LOCAL_INSUFFICIENT]:
        return POSITION_PATH_NOT_SUFFICIENT
    return MIXED


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    bag = episode_dir / "bag"
    replay_input, statuses, production_sources, replay_inputs, replay_equivalence = (
        run_production_replay(episode_dir, executable)
    )
    config = load_singer_config(episode_dir / "controller_config.yaml")
    recorded_inputs = parse_input_records(replay_input)

    ca_recorded_sources, ca_recorded_diag = replay_ca_sources(
        replay_input, statuses, config, replacements=None
    )
    ca_baseline_comparison = compare_ca_to_production(ca_recorded_sources, production_sources)

    physical_deck, physical_uav = load_physical_truth(bag)
    ideal_inputs, ideal_input_diag = build_ideal_inputs(
        recorded_inputs, physical_deck, physical_uav
    )
    o1_sources, o1_replay_diag = replay_ca_sources(
        replay_input, statuses, config, replacements=ideal_inputs
    )
    o2_config = replace(config, measurement_horizontal_std_m=EXACT_HORIZONTAL_STD_M)
    o2_sources, o2_replay_diag = replay_ca_sources(
        replay_input, statuses, o2_config, replacements=ideal_inputs
    )

    trajectories = replay_inputs["trajectories"]
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)

    full_future_count = 0
    source_pair_failure_count = 0
    k0_vectors: list[tuple[float, float]] = []
    k0_truths: list[tuple[float, float]] = []
    k0_shared_count = 0

    candidate_sources = {"o1": o1_sources, "o2": o2_sources}
    vectors: dict[str, list[tuple[float, float]]] = {"o1": [], "o2": []}
    truths: dict[str, list[tuple[float, float]]] = {"o1": [], "o2": []}
    timed: dict[str, list[tuple[float, tuple[float, float]]]] = {"o1": [], "o2": []}
    available = {"o1": 0, "o2": 0}
    future_usage = {"o1": 0, "o2": 0}
    shared = {"o1": 0, "o2": 0}

    for sample in samples:
        record = nearest_authority_record(records, sample.time_s)
        if record is None:
            continue
        actual_future = future_deck_acceleration(physical_deck, sample.time_s)
        if actual_future is None:
            continue
        previous_control = (
            record.value("previous_actual_control_n_mps2"),
            record.value("previous_actual_control_e_mps2"),
        )
        if not bool(
            solve_xy_feasibility(sample, previous_control, actual_future, INNER_CONSERVATIVE)[
                "feasible"
            ]
        ):
            continue
        full_future_count += 1
        selection = select_causal_source(
            trajectories,
            production_sources,
            sample.time_s,
            record.value("query_time_s"),
        )
        if (
            selection is None
            or selection.source.kf_acceleration_ned_mps2 is None
            or selection.source.sample_time_s is None
        ):
            source_pair_failure_count += 1
            continue
        truth = truth_acceleration_xy(physical_deck, sample.time_s)
        if truth is None:
            source_pair_failure_count += 1
            continue
        k0 = (
            float(selection.source.kf_acceleration_ned_mps2[0]),
            float(selection.source.kf_acceleration_ned_mps2[1]),
        )
        k0_vectors.append(k0)
        k0_truths.append(truth)
        if solve_xy_shared_feasibility(
            sample, previous_control, actual_future, [k0] * HORIZON_STEPS
        ):
            k0_shared_count += 1

        query_time_s = record.value("query_time_s")
        for key in ("o1", "o2"):
            source = candidate_sources[key].get(selection.trajectory_index)
            if (
                source is None
                or not source.valid
                or source.sample_time_s is None
                or source.acceleration_ned_mps2 is None
            ):
                continue
            if source.sample_time_s > query_time_s + TIME_TOLERANCE_S:
                future_usage[key] += 1
                continue
            candidate = (
                float(source.acceleration_ned_mps2[0]),
                float(source.acceleration_ned_mps2[1]),
            )
            if not all(math.isfinite(value) for value in candidate):
                continue
            available[key] += 1
            vectors[key].append(candidate)
            truths[key].append(truth)
            timed[key].append((float(sample.time_s), candidate))
            if solve_xy_shared_feasibility(
                sample, previous_control, actual_future, [candidate] * HORIZON_STEPS
            ):
                shared[key] += 1

    k0_metrics = alignment_metrics(k0_vectors, k0_truths)
    k0_rmse = k0_metrics["vector_error_mps2"]["rmse"]

    def truth_lookup(time_s: float) -> tuple[float, float] | None:
        return truth_acceleration_xy(physical_deck, time_s)

    minimum_shared_count = math.ceil(
        MIN_SHARED_MULTIPLIER * k0_shared_count - 1.0e-12
    )

    def candidate_result(key: str, replay_diag: dict[str, Any]) -> dict[str, Any]:
        current = alignment_metrics(vectors[key], truths[key])
        profile = build_lag_profile(timed[key], truth_lookup, LAG_GRID_S)
        lag = best_lag(profile) if timed[key] else None
        candidate_rmse = current["vector_error_mps2"]["rmse"]
        ratio = (
            float(candidate_rmse) / float(k0_rmse)
            if candidate_rmse is not None and k0_rmse is not None and float(k0_rmse) > 0.0
            else None
        )
        result = {
            "replay": replay_diag,
            "availability_count": available[key],
            "availability_fraction": available[key] / full_future_count if full_future_count else 0.0,
            "future_source_usage_count": future_usage[key],
            "current_acceleration": current,
            "current_rmse_to_k0_ratio": ratio,
            "lag_profile": {format(lag_s, ".2f"): value for lag_s, value in profile.items()},
            "best_lag_s": lag,
            "current_zoh_shared_feasible_count": shared[key],
            "minimum_required_shared_count": minimum_shared_count,
        }
        result["material_recovery_pass"] = material_recovery(result, minimum_shared_count)
        return result

    return {
        "episode": episode_dir.name,
        "bag": str(bag),
        "replay_equivalence": replay_equivalence,
        "python_ca_recorded_input_replay": ca_recorded_diag,
        "python_ca_vs_cpp_k0": ca_baseline_comparison,
        "ideal_input_provenance": ideal_input_diag,
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_dir.name],
        "source_pair_failure_count": source_pair_failure_count,
        "k0_current_acceleration": k0_metrics,
        "expected_k0_current_rmse_mps2": EXPECTED_K0_RMSE[episode_dir.name],
        "k0_current_zoh_shared_feasible_count": k0_shared_count,
        "expected_k0_current_zoh_shared_feasible_count": EXPECTED_K0_SHARED[episode_dir.name],
        "o1_ideal_value_production_covariance": candidate_result("o1", o1_replay_diag),
        "o2_ideal_value_near_exact_covariance": candidate_result("o2", o2_replay_diag),
    }


def provenance_pass(episode: dict[str, Any]) -> bool:
    k0_rmse = episode["k0_current_acceleration"]["vector_error_mps2"]["rmse"]
    ideal = episode["ideal_input_provenance"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and int(episode["full_future_inner_count"])
        == int(episode["expected_full_future_inner_count"])
        and int(episode["source_pair_failure_count"]) == 0
        and bool(episode["python_ca_vs_cpp_k0"]["pass"])
        and float(ideal["coverage"]) >= 1.0 - 1.0e-12
        and int(ideal["missing_input_count"]) == 0
        and k0_rmse is not None
        and abs(float(k0_rmse) - float(episode["expected_k0_current_rmse_mps2"]))
        <= BASELINE_TOLERANCE
        and int(episode["k0_current_zoh_shared_feasible_count"])
        == int(episode["expected_k0_current_zoh_shared_feasible_count"])
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode_dirs", nargs=2, type=Path)
    parser.add_argument(
        "--replay-executable",
        type=Path,
        default=Path("install/aruco_precision_landing_cpp/lib/aruco_precision_landing_cpp/deck_motion_estimator_replay"),
    )
    args = parser.parse_args()
    validate_episode_dirs(args.episode_dirs)
    if not args.replay_executable.is_file():
        raise FileNotFoundError(f"missing replay executable: {args.replay_executable}")

    episodes = [evaluate_episode(path, args.replay_executable) for path in args.episode_dirs]
    provenance_ok = all(provenance_pass(item) for item in episodes)
    conclusion = classify(episodes, provenance_ok)
    result = {
        "schema_version": 1,
        "new_sitl_run": False,
        "production_estimator_behavior_modified": False,
        "ground_truth_usage": (
            "offline same-sample horizontal relative-position oracle and scoring only; "
            "never runtime/control"
        ),
        "oracle_candidates": {
            "O1": "ideal horizontal relative-position value with production measurement covariance",
            "O2": f"O1 plus offline horizontal measurement std={EXACT_HORIZONTAL_STD_M:g} m",
        },
        "gate": {
            "minimum_availability": MIN_AVAILABILITY,
            "maximum_current_rmse_to_k0_ratio": MAX_CURRENT_RMSE_RATIO,
            "maximum_best_lag_s": MAX_BEST_LAG_S,
            "minimum_shared_multiplier_vs_k0": MIN_SHARED_MULTIPLIER,
            "lag_grid_s": list(LAG_GRID_S),
            "provenance_pass": provenance_ok,
        },
        "episodes": episodes,
        "local_attribution": [local_attribution(item) for item in episodes] if provenance_ok else [],
        "conclusion": conclusion,
    }
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
    if conclusion in (VALUE_DOMINANT, WEIGHTING_DOMINANT):
        return 0
    if conclusion == POSITION_PATH_NOT_SUFFICIENT:
        return 2
    if conclusion == MIXED:
        return 3
    return 4


if __name__ == "__main__":
    raise SystemExit(main())
