#!/usr/bin/env python3
"""Test whether causal accepted position innovations contain useful K0 acceleration-error information."""
from __future__ import annotations

import argparse
import bisect
import json
import math
from dataclasses import dataclass
from pathlib import Path
import subprocess
from typing import Any, Sequence

from analyze_readiness_break_local_dynamics import physical_acceleration
from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_deck_motion_acceleration_source_architecture import (
    parse_acceleration_source_output,
    select_causal_source,
    summary,
    validate_episode_dirs,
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
from replay_deck_motion_estimator import (
    build_replay_input,
    compare_replay,
    compare_timing_provenance,
    load_episode_inputs,
    parse_replay_output,
)

MIN_INNOVATION_AVAILABILITY = 0.95
MAX_MEDIAN_INNOVATION_AGE_S = 0.10
MIN_DIRECTIONAL_IMPROVING_FRACTION = 0.70
MAX_PROJECTION_ORACLE_TO_K0_RMSE_RATIO = 0.70
BASELINE_TOLERANCE = 1.0e-9
TIME_TOLERANCE_S = 1.0e-9
NORM_EPSILON = 1.0e-12
EXPECTED_K0_RMSE = {
    "combined_s1_control": 0.3971665641003438,
    "rigid_body_motion_s1_control": 0.37236721407163076,
}

SUPPORTED = "POSITION_INNOVATION_ACCELERATION_INFORMATION_SUPPORTED"
NOT_SUPPORTED = "POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED"
MIXED = "POSITION_INNOVATION_ACCELERATION_INFORMATION_MIXED"
PROVENANCE_FAILURE = "POSITION_INNOVATION_ACCELERATION_PROVENANCE_FAILURE"

STATUS_INITIALIZED = 0
STATUS_UPDATED = 1
STATUS_REINITIALIZED = 2


@dataclass(frozen=True)
class FilterStateRecord:
    index: int
    valid: bool
    sample_time_s: float | None
    position_ned_m: tuple[float, float, float] | None
    velocity_ned_mps: tuple[float, float, float] | None
    acceleration_ned_mps2: tuple[float, float, float] | None


@dataclass(frozen=True)
class InputRecord:
    index: int
    sample_time_s: float
    position_ned_m: tuple[float, float, float]
    uav_velocity_ned_mps: tuple[float, float, float]


@dataclass(frozen=True)
class InnovationRecord:
    sample_time_s: float
    q_xy_mps2: tuple[float, float]
    innovation_xy_m: tuple[float, float]
    dt_s: float


def inject_diagnostic_queries(replay_input: str) -> str:
    lines: list[str] = []
    input_index = 0
    for line in replay_input.splitlines():
        if line.startswith("INPUT "):
            lines.append(f"FILTER_STATE {input_index}")
            lines.append(line)
            input_index += 1
            continue
        lines.append(line)
        if line.startswith("PREDICT "):
            fields = line.split()
            if len(fields) != 3:
                raise RuntimeError(f"malformed PREDICT line: {line}")
            lines.append(f"ACCEL_SOURCE {fields[1]}")
    return "\n".join(lines) + "\n"


def parse_input_records(replay_input: str) -> list[InputRecord]:
    records: list[InputRecord] = []
    for line in replay_input.splitlines():
        if not line.startswith("INPUT "):
            continue
        fields = line.split()
        if len(fields) != 13:
            raise RuntimeError(f"unexpected INPUT field count: {len(fields)}")
        values = [float(value) for value in fields[1:]]
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError("nonfinite INPUT value")
        records.append(
            InputRecord(
                index=len(records),
                sample_time_s=values[0],
                position_ned_m=(values[2], values[3], values[4]),
                uav_velocity_ned_mps=(values[9], values[10], values[11]),
            )
        )
    return records


def parse_filter_state_output(text: str) -> dict[int, FilterStateRecord]:
    records: dict[int, FilterStateRecord] = {}
    for line in text.splitlines():
        fields = line.split("\t")
        if not fields or fields[0] != "S":
            continue
        if len(fields) < 3:
            raise RuntimeError(f"malformed FILTER_STATE output: {line}")
        index = int(fields[1])
        if index in records:
            raise RuntimeError(f"duplicate FILTER_STATE index: {index}")
        valid = fields[2] == "1"
        if not valid:
            if len(fields) != 3:
                raise RuntimeError(f"invalid FILTER_STATE field count: {len(fields)}")
            records[index] = FilterStateRecord(index, False, None, None, None, None)
            continue
        if len(fields) != 13:
            raise RuntimeError(f"unexpected FILTER_STATE field count: {len(fields)}")
        sample_time_s = float(fields[3])
        values = tuple(float(value) for value in fields[4:13])
        if not math.isfinite(sample_time_s) or not all(math.isfinite(value) for value in values):
            raise RuntimeError(f"nonfinite FILTER_STATE record: {index}")
        records[index] = FilterStateRecord(
            index=index,
            valid=True,
            sample_time_s=sample_time_s,
            position_ned_m=values[0:3],  # type: ignore[arg-type]
            velocity_ned_mps=values[3:6],  # type: ignore[arg-type]
            acceleration_ned_mps2=values[6:9],  # type: ignore[arg-type]
        )
    return records


def parse_update_statuses(text: str) -> list[tuple[float, int]]:
    statuses: list[tuple[float, int]] = []
    for line in text.splitlines():
        fields = line.split("\t")
        if not fields or fields[0] != "U" or len(fields) != 3:
            continue
        try:
            sample_time_s = float(fields[1])
            status = int(fields[2])
        except ValueError:
            continue
        if not math.isfinite(sample_time_s):
            raise RuntimeError("nonfinite replay update sample time")
        statuses.append((sample_time_s, status))
    return statuses


def reconstruct_innovations(
    inputs: Sequence[InputRecord],
    states: dict[int, FilterStateRecord],
    statuses: Sequence[tuple[float, int]],
) -> tuple[list[InnovationRecord], dict[str, int]]:
    if len(inputs) != len(statuses):
        raise RuntimeError(f"INPUT/update count mismatch: {len(inputs)} vs {len(statuses)}")
    innovations: list[InnovationRecord] = []
    last_accepted_uav_velocity: tuple[float, float, float] | None = None
    last_accepted_sample_time_s: float | None = None
    counters = {
        "missing_filter_state_count": 0,
        "pre_state_time_mismatch_count": 0,
        "update_sample_time_mismatch_count": 0,
        "invalid_dt_count": 0,
        "nonfinite_innovation_count": 0,
        "initialized_count": 0,
        "updated_count": 0,
        "reinitialized_count": 0,
        "rejected_count": 0,
    }
    for item, (update_time_s, status) in zip(inputs, statuses):
        if abs(update_time_s - item.sample_time_s) > TIME_TOLERANCE_S:
            counters["update_sample_time_mismatch_count"] += 1
        state = states.get(item.index)
        if state is None:
            counters["missing_filter_state_count"] += 1
        if status == STATUS_UPDATED:
            counters["updated_count"] += 1
            if (
                state is None
                or not state.valid
                or state.sample_time_s is None
                or state.position_ned_m is None
                or state.velocity_ned_mps is None
                or state.acceleration_ned_mps2 is None
                or last_accepted_uav_velocity is None
                or last_accepted_sample_time_s is None
            ):
                counters["missing_filter_state_count"] += int(state is not None)
            else:
                if abs(state.sample_time_s - last_accepted_sample_time_s) > TIME_TOLERANCE_S:
                    counters["pre_state_time_mismatch_count"] += 1
                dt_s = item.sample_time_s - state.sample_time_s
                if not math.isfinite(dt_s) or dt_s <= 0.0:
                    counters["invalid_dt_count"] += 1
                else:
                    q_values: list[float] = []
                    innovation_values: list[float] = []
                    for axis in range(2):
                        uav_delta = 0.5 * (
                            last_accepted_uav_velocity[axis] + item.uav_velocity_ned_mps[axis]
                        ) * dt_s
                        p_minus = (
                            state.position_ned_m[axis]
                            + state.velocity_ned_mps[axis] * dt_s
                            + 0.5 * state.acceleration_ned_mps2[axis] * dt_s * dt_s
                            - uav_delta
                        )
                        innovation = item.position_ned_m[axis] - p_minus
                        innovation_values.append(innovation)
                        q_values.append(2.0 * innovation / (dt_s * dt_s))
                    if not all(math.isfinite(value) for value in (*innovation_values, *q_values)):
                        counters["nonfinite_innovation_count"] += 1
                    else:
                        innovations.append(
                            InnovationRecord(
                                sample_time_s=item.sample_time_s,
                                q_xy_mps2=(q_values[0], q_values[1]),
                                innovation_xy_m=(innovation_values[0], innovation_values[1]),
                                dt_s=dt_s,
                            )
                        )
            last_accepted_uav_velocity = item.uav_velocity_ned_mps
            last_accepted_sample_time_s = item.sample_time_s
        elif status == STATUS_INITIALIZED:
            counters["initialized_count"] += 1
            last_accepted_uav_velocity = item.uav_velocity_ned_mps
            last_accepted_sample_time_s = item.sample_time_s
        elif status == STATUS_REINITIALIZED:
            counters["reinitialized_count"] += 1
            last_accepted_uav_velocity = item.uav_velocity_ned_mps
            last_accepted_sample_time_s = item.sample_time_s
        else:
            counters["rejected_count"] += 1
    return innovations, counters


def latest_causal_innovation(
    innovations: Sequence[InnovationRecord], source_time_s: float, query_time_s: float
) -> InnovationRecord | None:
    if not innovations:
        return None
    times = [item.sample_time_s for item in innovations]
    upper = bisect.bisect_right(times, min(source_time_s, query_time_s) + TIME_TOLERANCE_S)
    return innovations[upper - 1] if upper > 0 else None


def projection_oracle(
    k0_xy: tuple[float, float], truth_xy: tuple[float, float], q_xy: tuple[float, float]
) -> tuple[tuple[float, float], float, float | None, bool]:
    error = (truth_xy[0] - k0_xy[0], truth_xy[1] - k0_xy[1])
    q_norm_sq = q_xy[0] * q_xy[0] + q_xy[1] * q_xy[1]
    error_norm = math.hypot(*error)
    q_norm = math.sqrt(q_norm_sq)
    dot = error[0] * q_xy[0] + error[1] * q_xy[1]
    cosine = dot / (error_norm * q_norm) if error_norm > NORM_EPSILON and q_norm > NORM_EPSILON else None
    gain = max(0.0, dot / q_norm_sq) if q_norm_sq > NORM_EPSILON else 0.0
    oracle = (k0_xy[0] + gain * q_xy[0], k0_xy[1] + gain * q_xy[1])
    return oracle, gain, cosine, dot > 0.0


def run_replay(
    episode_dir: Path, executable: Path
) -> tuple[
    dict[int, Any], list[InnovationRecord], dict[str, int], dict[str, Any], dict[str, Any]
]:
    inputs = load_episode_inputs(episode_dir / "bag", require_provenance=True)
    replay_input = build_replay_input(episode_dir, inputs, require_provenance=True)
    input_records = parse_input_records(replay_input)
    completed = subprocess.run(
        [str(executable)],
        input=inject_diagnostic_queries(replay_input),
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(f"position-innovation replay failed: {completed.stderr.strip()}")
    predictions, _updates, timings = parse_replay_output(completed.stdout)
    equivalence, _frames = compare_replay(inputs["trajectories"], predictions)
    timing_metrics = compare_timing_provenance(inputs["odometry_timing"], timings)
    ordering = inputs.get("estimator_event_ordering")
    equivalence["timing_provenance_pass"] = bool(timing_metrics["pass"])
    equivalence["estimator_event_ordering_pass"] = bool(ordering is not None and ordering["pass"])
    equivalence["strict_equivalence_pass"] = bool(
        equivalence["strict_equivalence_pass"]
        and equivalence["timing_provenance_pass"]
        and equivalence["estimator_event_ordering_pass"]
    )
    states = parse_filter_state_output(completed.stdout)
    statuses = parse_update_statuses(completed.stdout)
    innovations, counters = reconstruct_innovations(input_records, states, statuses)
    return parse_acceleration_source_output(completed.stdout), innovations, counters, inputs, equivalence


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    bag = episode_dir / "bag"
    acceleration_sources, innovations, innovation_counters, replay_inputs, replay_equivalence = run_replay(
        episode_dir, executable
    )
    trajectories = replay_inputs["trajectories"]
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    physical_deck, _physical_uav = load_physical_truth(bag)

    full_future_count = 0
    source_pair_failure_count = 0
    innovation_available_count = 0
    future_innovation_usage_count = 0
    k0_errors: list[float] = []
    oracle_errors: list[float] = []
    innovation_ages_s: list[float] = []
    source_ages_s: list[float] = []
    direction_cosines: list[float] = []
    directional_improving_count = 0
    projection_gains: list[float] = []
    q_norms: list[float] = []
    innovation_norms: list[float] = []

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
        if not bool(solve_xy_feasibility(sample, previous_control, actual_future, INNER_CONSERVATIVE)["feasible"]):
            continue
        full_future_count += 1
        query_time_s = record.value("query_time_s")
        selection = select_causal_source(trajectories, acceleration_sources, sample.time_s, query_time_s)
        if (
            selection is None
            or selection.source.kf_acceleration_ned_mps2 is None
            or selection.source.sample_time_s is None
        ):
            source_pair_failure_count += 1
            continue
        source_time_s = float(selection.source.sample_time_s)
        innovation = latest_causal_innovation(innovations, source_time_s, query_time_s)
        if innovation is None:
            continue
        if innovation.sample_time_s > source_time_s + TIME_TOLERANCE_S or innovation.sample_time_s > query_time_s + TIME_TOLERANCE_S:
            future_innovation_usage_count += 1
            continue
        truth = physical_acceleration(physical_deck, sample.time_s)
        if truth is None:
            continue
        k0 = (
            float(selection.source.kf_acceleration_ned_mps2[0]),
            float(selection.source.kf_acceleration_ned_mps2[1]),
        )
        truth_xy = (float(truth[0]), float(truth[1]))
        oracle, gain, cosine, improving = projection_oracle(k0, truth_xy, innovation.q_xy_mps2)
        k0_errors.append(math.hypot(k0[0] - truth_xy[0], k0[1] - truth_xy[1]))
        oracle_errors.append(math.hypot(oracle[0] - truth_xy[0], oracle[1] - truth_xy[1]))
        innovation_ages_s.append(max(0.0, query_time_s - innovation.sample_time_s))
        source_ages_s.append(max(0.0, source_time_s - innovation.sample_time_s))
        q_norms.append(math.hypot(*innovation.q_xy_mps2))
        innovation_norms.append(math.hypot(*innovation.innovation_xy_m))
        projection_gains.append(gain)
        if cosine is not None:
            direction_cosines.append(cosine)
        directional_improving_count += int(improving)
        innovation_available_count += 1

    availability = innovation_available_count / full_future_count if full_future_count else 0.0
    improving_fraction = (
        directional_improving_count / innovation_available_count if innovation_available_count else 0.0
    )
    k0_metrics = summary(k0_errors)
    oracle_metrics = summary(oracle_errors)
    ratio = (
        float(oracle_metrics["rmse"]) / float(k0_metrics["rmse"])
        if oracle_metrics["rmse"] is not None
        and k0_metrics["rmse"] is not None
        and float(k0_metrics["rmse"]) > 0.0
        else None
    )
    age_metrics = summary(innovation_ages_s)
    information_pass = bool(
        availability >= MIN_INNOVATION_AVAILABILITY - 1.0e-12
        and future_innovation_usage_count == 0
        and age_metrics["p50"] is not None
        and float(age_metrics["p50"]) <= MAX_MEDIAN_INNOVATION_AGE_S + 1.0e-12
        and improving_fraction >= MIN_DIRECTIONAL_IMPROVING_FRACTION - 1.0e-12
        and ratio is not None
        and ratio <= MAX_PROJECTION_ORACLE_TO_K0_RMSE_RATIO + 1.0e-12
    )
    return {
        "episode": episode_dir.name,
        "bag": str(bag),
        "replay_equivalence": replay_equivalence,
        "innovation_reconstruction": innovation_counters,
        "innovation_record_count": len(innovations),
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_dir.name],
        "source_pair_failure_count": source_pair_failure_count,
        "innovation_available_count": innovation_available_count,
        "innovation_availability_fraction": availability,
        "future_innovation_usage_count": future_innovation_usage_count,
        "innovation_query_age_s": age_metrics,
        "innovation_source_age_s": summary(source_ages_s),
        "innovation_norm_m": summary(innovation_norms),
        "q_norm_mps2": summary(q_norms),
        "direction_cosine_q_vs_k0_error": summary(direction_cosines),
        "directional_improving_count": directional_improving_count,
        "directional_improving_fraction": improving_fraction,
        "projection_gain": summary(projection_gains),
        "k0_current_vector_error_mps2": k0_metrics,
        "expected_k0_current_rmse_mps2": EXPECTED_K0_RMSE[episode_dir.name],
        "projection_oracle_vector_error_mps2": oracle_metrics,
        "projection_oracle_to_k0_rmse_ratio": ratio,
        "information_pass": information_pass,
    }


def provenance_pass(episode: dict[str, Any]) -> bool:
    counters = episode["innovation_reconstruction"]
    k0_rmse = episode["k0_current_vector_error_mps2"]["rmse"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and int(episode["full_future_inner_count"]) == int(episode["expected_full_future_inner_count"])
        and int(episode["source_pair_failure_count"]) == 0
        and int(episode["future_innovation_usage_count"]) == 0
        and int(counters["missing_filter_state_count"]) == 0
        and int(counters["pre_state_time_mismatch_count"]) == 0
        and int(counters["update_sample_time_mismatch_count"]) == 0
        and int(counters["invalid_dt_count"]) == 0
        and int(counters["nonfinite_innovation_count"]) == 0
        and k0_rmse is not None
        and abs(float(k0_rmse) - float(episode["expected_k0_current_rmse_mps2"])) <= BASELINE_TOLERANCE
    )


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    passes = [bool(item["information_pass"]) for item in episodes]
    if all(passes):
        return SUPPORTED
    if any(passes):
        return MIXED
    return NOT_SUPPORTED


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
    if frozenset(path.name for path in args.episode_dirs) != EXPECTED_EPISODES:
        raise SystemExit("unexpected episode set")
    if not args.replay_executable.is_file():
        raise SystemExit(f"replay executable not found: {args.replay_executable}")

    episodes = [evaluate_episode(path, args.replay_executable) for path in args.episode_dirs]
    provenance_ok = all(provenance_pass(item) for item in episodes)
    conclusion = classify(episodes, provenance_ok)
    payload = {
        "schema_version": 1,
        "new_sitl_run": False,
        "production_estimator_behavior_modified": False,
        "ground_truth_usage": "offline K0 error and per-sample projection information upper-bound scoring only",
        "episodes": episodes,
        "gate": {
            "minimum_innovation_availability": MIN_INNOVATION_AVAILABILITY,
            "maximum_median_innovation_age_s": MAX_MEDIAN_INNOVATION_AGE_S,
            "minimum_directional_improving_fraction": MIN_DIRECTIONAL_IMPROVING_FRACTION,
            "maximum_projection_oracle_to_k0_rmse_ratio": MAX_PROJECTION_ORACLE_TO_K0_RMSE_RATIO,
            "baseline_tolerance": BASELINE_TOLERANCE,
            "provenance_pass": provenance_ok,
        },
        "conclusion": conclusion,
    }
    text = json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    if args.output is not None:
        args.output.write_text(text, encoding="utf-8")
    print(text, end="")
    return 0 if conclusion == SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
