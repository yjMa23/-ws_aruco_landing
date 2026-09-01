#!/usr/bin/env python3
"""Design-only diagnosis of a Singer/first-order Gauss-Markov deck acceleration model."""
from __future__ import annotations

import argparse
import json
import math
import subprocess
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Any, Sequence

import numpy as np
from scipy.linalg import expm
import yaml

from analyze_readiness_break_local_dynamics import physical_acceleration
from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_deck_motion_acceleration_source_architecture import (
    inject_acceleration_source_queries,
    parse_acceleration_source_output,
    select_causal_source,
    summary,
    validate_episode_dirs,
)
from diagnose_deck_motion_kf_acceleration_temporal_error_structure import (
    LAG_GRID_S,
    alignment_metrics,
    best_lag,
    build_lag_profile,
)
from diagnose_deck_motion_position_innovation_acceleration_information import (
    STATUS_INITIALIZED,
    STATUS_REINITIALIZED,
    STATUS_UPDATED,
    InputRecord,
    parse_input_records,
    parse_update_statuses,
)
from diagnose_fixed_lag_control_authority_residual_readiness import nearest_authority_record
from dynamic_physical_truth import load_physical_truth
from evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility import (
    EXPECTED_FULL_FUTURE_COUNTS,
    solve_xy_shared_feasibility,
)
from evaluate_dynamic_readiness_constrained_oracle_feasibility import (
    HORIZON_STEPS,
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

TAU_GRID_S = (0.25, 0.50, 1.00, 2.00, 4.00)
MIN_AVAILABILITY = 0.95
MAX_CURRENT_RMSE_RATIO = 0.80
MAX_BEST_LAG_S = 0.15
MIN_SHARED_COUNT_RATIO = 1.50
BASELINE_TOLERANCE = 1.0e-9
TIME_TOLERANCE_S = 1.0e-9
PSD_TOLERANCE = 1.0e-10
EXPECTED_K0_RMSE = {
    "combined_s1_control": 0.3971665641003438,
    "rigid_body_motion_s1_control": 0.37236721407163076,
}
EXPECTED_K0_SHARED = {
    "combined_s1_control": 10,
    "rigid_body_motion_s1_control": 15,
}

SUPPORTED = "SINGER_ACCELERATION_MODEL_SUPPORTED_FOR_HELD_OUT_REPLAY"
NOT_SUPPORTED = "SINGER_ACCELERATION_MODEL_NOT_SUPPORTED"
MIXED = "SINGER_ACCELERATION_MODEL_MIXED"
PROVENANCE_FAILURE = "SINGER_ACCELERATION_MODEL_PROVENANCE_FAILURE"


@dataclass(frozen=True)
class SingerConfig:
    jerk_std_mps3: float
    measurement_horizontal_std_m: float
    measurement_vertical_std_m: float
    initial_position_std_m: float
    initial_velocity_std_mps: float
    initial_acceleration_std_mps2: float
    maximum_sample_dt_s: float


@dataclass(frozen=True)
class CandidateSource:
    index: int
    valid: bool
    sample_time_s: float | None
    acceleration_ned_mps2: tuple[float, float, float] | None


def load_singer_config(path: Path) -> SingerConfig:
    params = yaml.safe_load(path.read_text(encoding="utf-8"))["px4_aruco_landing_node"][
        "ros__parameters"
    ]
    config = SingerConfig(
        jerk_std_mps3=float(params["deck_motion_shadow.linear_jerk_std_mps3"]),
        measurement_horizontal_std_m=float(
            params["deck_motion_shadow.measurement_horizontal_std_m"]
        ),
        measurement_vertical_std_m=float(
            params["deck_motion_shadow.measurement_vertical_std_m"]
        ),
        initial_position_std_m=float(params["deck_motion_shadow.initial_position_std_m"]),
        initial_velocity_std_mps=float(params["deck_motion_shadow.initial_velocity_std_mps"]),
        initial_acceleration_std_mps2=float(
            params["deck_motion_shadow.initial_acceleration_std_mps2"]
        ),
        maximum_sample_dt_s=float(params["deck_motion_shadow.maximum_sample_dt_s"]),
    )
    values = (
        config.jerk_std_mps3,
        config.measurement_horizontal_std_m,
        config.measurement_vertical_std_m,
        config.initial_position_std_m,
        config.initial_velocity_std_mps,
        config.initial_acceleration_std_mps2,
        config.maximum_sample_dt_s,
    )
    if not all(math.isfinite(value) and value > 0.0 for value in values):
        raise ValueError("Singer config values must be finite and positive")
    return config


@lru_cache(maxsize=256)
def singer_axis_matrices(
    dt_s: float, tau_s: float, jerk_std_mps3: float
) -> tuple[np.ndarray, np.ndarray]:
    dt_s = float(dt_s)
    tau_s = float(tau_s)
    jerk_std_mps3 = float(jerk_std_mps3)
    if not math.isfinite(dt_s) or dt_s < 0.0:
        raise ValueError("Singer dt must be finite and nonnegative")
    if not math.isfinite(tau_s) or tau_s <= 0.0:
        raise ValueError("Singer tau must be finite and positive")
    if not math.isfinite(jerk_std_mps3) or jerk_std_mps3 <= 0.0:
        raise ValueError("Singer jerk std must be finite and positive")
    if dt_s == 0.0:
        return np.eye(3, dtype=float), np.zeros((3, 3), dtype=float)

    lam = 1.0 / tau_s
    a = np.asarray(
        [
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -lam],
        ],
        dtype=float,
    )
    l = np.asarray([[0.0], [0.0], [1.0]], dtype=float)
    continuous_noise = (jerk_std_mps3 * jerk_std_mps3) * (l @ l.T)
    van_loan = np.zeros((6, 6), dtype=float)
    van_loan[:3, :3] = a
    van_loan[:3, 3:] = continuous_noise
    van_loan[3:, 3:] = -a.T
    e = expm(van_loan * dt_s)
    transition = e[:3, :3]
    covariance = e[:3, 3:] @ transition.T
    covariance = 0.5 * (covariance + covariance.T)
    if not np.isfinite(transition).all() or not np.isfinite(covariance).all():
        raise RuntimeError("nonfinite Singer discretization")
    if np.min(np.diag(covariance)) < -PSD_TOLERANCE:
        raise RuntimeError("Singer process covariance has negative diagonal")
    return transition, covariance


def constant_acceleration_axis_matrices(
    dt_s: float, jerk_std_mps3: float
) -> tuple[np.ndarray, np.ndarray]:
    dt2 = dt_s * dt_s
    dt3 = dt2 * dt_s
    dt4 = dt3 * dt_s
    dt5 = dt4 * dt_s
    transition = np.asarray(
        [[1.0, dt_s, 0.5 * dt2], [0.0, 1.0, dt_s], [0.0, 0.0, 1.0]],
        dtype=float,
    )
    covariance = (jerk_std_mps3 * jerk_std_mps3) * np.asarray(
        [
            [dt5 / 20.0, dt4 / 8.0, dt3 / 6.0],
            [dt4 / 8.0, dt3 / 3.0, dt2 / 2.0],
            [dt3 / 6.0, dt2 / 2.0, dt_s],
        ],
        dtype=float,
    )
    return transition, covariance


def assemble_xyz(axis_matrix: np.ndarray) -> np.ndarray:
    if axis_matrix.shape != (3, 3):
        raise ValueError("axis matrix must be 3x3")
    output = np.zeros((9, 9), dtype=float)
    for axis in range(3):
        indices = (axis, 3 + axis, 6 + axis)
        output[np.ix_(indices, indices)] = axis_matrix
    return output


class SingerTranslationReplay:
    def __init__(self, config: SingerConfig, tau_s: float) -> None:
        if tau_s not in TAU_GRID_S and not (math.isfinite(tau_s) and tau_s > 0.0):
            raise ValueError("tau must be finite and positive")
        self.config = config
        self.tau_s = float(tau_s)
        self.state = np.zeros(9, dtype=float)
        self.covariance = np.zeros((9, 9), dtype=float)
        self.state_time_s = 0.0
        self.previous_uav_velocity = np.zeros(3, dtype=float)
        self.initialized = False
        self.nis_values: list[float] = []
        self.nonfinite_count = 0
        self.updated_count = 0
        self.initialized_count = 0
        self.reinitialized_count = 0
        self.rejected_count = 0

    def initialize(self, record: InputRecord, reinitialized: bool = False) -> None:
        self.state.fill(0.0)
        self.state[:3] = np.asarray(record.position_ned_m, dtype=float)
        self.state[3:6] = np.asarray(record.uav_velocity_ned_mps, dtype=float)
        position_var = self.config.initial_position_std_m**2
        velocity_var = self.config.initial_velocity_std_mps**2
        acceleration_var = self.config.initial_acceleration_std_mps2**2
        self.covariance.fill(0.0)
        self.covariance[np.diag_indices(9)] = np.asarray(
            [position_var] * 3 + [velocity_var] * 3 + [acceleration_var] * 3,
            dtype=float,
        )
        self.state_time_s = float(record.sample_time_s)
        self.previous_uav_velocity = np.asarray(record.uav_velocity_ned_mps, dtype=float)
        self.initialized = True
        if reinitialized:
            self.reinitialized_count += 1
        else:
            self.initialized_count += 1

    def propagate_substep(self, dt_s: float) -> None:
        axis_f, axis_q = singer_axis_matrices(dt_s, self.tau_s, self.config.jerk_std_mps3)
        transition = assemble_xyz(axis_f)
        process_covariance = assemble_xyz(axis_q)
        self.state = transition @ self.state
        self.covariance = (
            transition @ self.covariance @ transition.T + process_covariance
        )
        self.covariance = 0.5 * (self.covariance + self.covariance.T)

    def apply_updated_measurement(self, record: InputRecord) -> None:
        if not self.initialized:
            raise RuntimeError("UPDATED Singer replay before initialization")
        dt_s = float(record.sample_time_s) - self.state_time_s
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise RuntimeError("Singer UPDATED interval must be positive")
        remaining = dt_s
        while remaining > 1.0e-15:
            step = min(remaining, self.config.maximum_sample_dt_s)
            self.propagate_substep(step)
            remaining = max(0.0, remaining - step)

        current_uav_velocity = np.asarray(record.uav_velocity_ned_mps, dtype=float)
        uav_displacement = 0.5 * (
            self.previous_uav_velocity + current_uav_velocity
        ) * dt_s
        self.state[:3] -= uav_displacement
        self.state_time_s = float(record.sample_time_s)

        h = np.zeros((3, 9), dtype=float)
        h[:, :3] = np.eye(3, dtype=float)
        measurement_covariance = np.diag(
            [
                self.config.measurement_horizontal_std_m**2,
                self.config.measurement_horizontal_std_m**2,
                self.config.measurement_vertical_std_m**2,
            ]
        )
        measurement = np.asarray(record.position_ned_m, dtype=float)
        innovation = measurement - h @ self.state
        innovation_covariance = h @ self.covariance @ h.T + measurement_covariance
        try:
            normalized = np.linalg.solve(innovation_covariance, innovation)
            gain = self.covariance @ h.T @ np.linalg.solve(
                innovation_covariance, np.eye(3, dtype=float)
            )
        except np.linalg.LinAlgError as exc:
            raise RuntimeError("Singer measurement covariance solve failed") from exc
        nis = float(innovation @ normalized)
        if not math.isfinite(nis) or not np.isfinite(gain).all():
            self.nonfinite_count += 1
            raise RuntimeError("nonfinite Singer measurement update")
        self.nis_values.append(nis)
        self.state = self.state + gain @ innovation
        identity = np.eye(9, dtype=float)
        correction = identity - gain @ h
        self.covariance = (
            correction @ self.covariance @ correction.T
            + gain @ measurement_covariance @ gain.T
        )
        self.covariance = 0.5 * (self.covariance + self.covariance.T)
        if not np.isfinite(self.state).all() or not np.isfinite(self.covariance).all():
            self.nonfinite_count += 1
            raise RuntimeError("nonfinite Singer posterior")
        self.previous_uav_velocity = current_uav_velocity
        self.updated_count += 1

    def process(self, record: InputRecord, status: int) -> None:
        if status == STATUS_INITIALIZED:
            self.initialize(record, reinitialized=False)
        elif status == STATUS_REINITIALIZED:
            self.initialize(record, reinitialized=True)
        elif status == STATUS_UPDATED:
            self.apply_updated_measurement(record)
        else:
            self.rejected_count += 1

    def source(self, index: int) -> CandidateSource:
        if not self.initialized or not np.isfinite(self.state).all():
            return CandidateSource(index, False, None, None)
        return CandidateSource(
            index=index,
            valid=True,
            sample_time_s=self.state_time_s,
            acceleration_ned_mps2=(
                float(self.state[6]),
                float(self.state[7]),
                float(self.state[8]),
            ),
        )


def replay_candidate_sources(
    replay_input: str,
    statuses: Sequence[tuple[float, int]],
    config: SingerConfig,
    tau_s: float,
) -> tuple[dict[int, CandidateSource], dict[str, Any]]:
    inputs = parse_input_records(replay_input)
    if len(inputs) != len(statuses):
        raise RuntimeError(f"candidate INPUT/status count mismatch: {len(inputs)} vs {len(statuses)}")
    replay = SingerTranslationReplay(config, tau_s)
    sources: dict[int, CandidateSource] = {}
    input_index = 0
    for line in replay_input.splitlines():
        if line.startswith("INPUT "):
            record = inputs[input_index]
            status_time_s, status = statuses[input_index]
            if abs(status_time_s - record.sample_time_s) > TIME_TOLERANCE_S:
                raise RuntimeError("candidate update status time mismatch")
            replay.process(record, status)
            input_index += 1
        elif line.startswith("PREDICT "):
            fields = line.split()
            if len(fields) != 3:
                raise RuntimeError(f"malformed PREDICT line: {line}")
            index = int(fields[1])
            if index in sources:
                raise RuntimeError(f"duplicate candidate source index: {index}")
            sources[index] = replay.source(index)
    if input_index != len(inputs):
        raise RuntimeError("candidate replay did not consume all INPUT events")
    return sources, {
        "source_record_count": len(sources),
        "updated_count": replay.updated_count,
        "initialized_count": replay.initialized_count,
        "reinitialized_count": replay.reinitialized_count,
        "rejected_count": replay.rejected_count,
        "nonfinite_count": replay.nonfinite_count,
        "nis": summary(replay.nis_values),
    }


def run_production_replay(
    episode_dir: Path, executable: Path
) -> tuple[str, list[tuple[float, int]], dict[int, Any], dict[str, Any], dict[str, Any]]:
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
        raise RuntimeError(f"production replay failed for {episode_dir.name}: {completed.stderr.strip()}")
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
    statuses = parse_update_statuses(completed.stdout)
    return (
        replay_input,
        statuses,
        parse_acceleration_source_output(completed.stdout),
        inputs,
        equivalence,
    )


def truth_acceleration_xy(physical_deck: Sequence[Any], time_s: float) -> tuple[float, float] | None:
    value = physical_acceleration(physical_deck, time_s)
    if value is None:
        return None
    output = (float(value[0]), float(value[1]))
    return output if all(math.isfinite(item) for item in output) else None


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    bag = episode_dir / "bag"
    replay_input, statuses, production_sources, replay_inputs, replay_equivalence = (
        run_production_replay(episode_dir, executable)
    )
    config = load_singer_config(episode_dir / "controller_config.yaml")
    candidate_sources: dict[float, dict[int, CandidateSource]] = {}
    candidate_replay_diagnostics: dict[float, dict[str, Any]] = {}
    for tau_s in TAU_GRID_S:
        sources, diagnostics = replay_candidate_sources(replay_input, statuses, config, tau_s)
        candidate_sources[tau_s] = sources
        candidate_replay_diagnostics[tau_s] = diagnostics

    trajectories = replay_inputs["trajectories"]
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    physical_deck, _physical_uav = load_physical_truth(bag)

    full_future_count = 0
    source_pair_failure_count = 0
    k0_vectors: list[tuple[float, float]] = []
    k0_truths: list[tuple[float, float]] = []
    k0_shared_count = 0
    per_tau_vectors: dict[float, list[tuple[float, float]]] = {tau: [] for tau in TAU_GRID_S}
    per_tau_truths: dict[float, list[tuple[float, float]]] = {tau: [] for tau in TAU_GRID_S}
    per_tau_timed: dict[float, list[tuple[float, tuple[float, float]]]] = {
        tau: [] for tau in TAU_GRID_S
    }
    per_tau_available: dict[float, int] = {tau: 0 for tau in TAU_GRID_S}
    per_tau_future_usage: dict[float, int] = {tau: 0 for tau in TAU_GRID_S}
    per_tau_shared: dict[float, int] = {tau: 0 for tau in TAU_GRID_S}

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
        for tau_s in TAU_GRID_S:
            source = candidate_sources[tau_s].get(selection.trajectory_index)
            if (
                source is None
                or not source.valid
                or source.sample_time_s is None
                or source.acceleration_ned_mps2 is None
            ):
                continue
            if source.sample_time_s > query_time_s + TIME_TOLERANCE_S:
                per_tau_future_usage[tau_s] += 1
                continue
            candidate = (
                float(source.acceleration_ned_mps2[0]),
                float(source.acceleration_ned_mps2[1]),
            )
            if not all(math.isfinite(value) for value in candidate):
                continue
            per_tau_available[tau_s] += 1
            per_tau_vectors[tau_s].append(candidate)
            per_tau_truths[tau_s].append(truth)
            per_tau_timed[tau_s].append((float(sample.time_s), candidate))
            if solve_xy_shared_feasibility(
                sample,
                previous_control,
                actual_future,
                [candidate] * HORIZON_STEPS,
            ):
                per_tau_shared[tau_s] += 1

    k0_metrics = alignment_metrics(k0_vectors, k0_truths)
    k0_rmse = k0_metrics["vector_error_mps2"]["rmse"]

    def truth_lookup(time_s: float) -> tuple[float, float] | None:
        return truth_acceleration_xy(physical_deck, time_s)

    candidates: dict[str, Any] = {}
    minimum_shared_count = math.ceil(MIN_SHARED_COUNT_RATIO * k0_shared_count - 1.0e-12)
    for tau_s in TAU_GRID_S:
        current = alignment_metrics(per_tau_vectors[tau_s], per_tau_truths[tau_s])
        lag_profile = build_lag_profile(per_tau_timed[tau_s], truth_lookup, LAG_GRID_S)
        lag = best_lag(lag_profile) if per_tau_timed[tau_s] else None
        candidate_rmse = current["vector_error_mps2"]["rmse"]
        ratio = (
            float(candidate_rmse) / float(k0_rmse)
            if candidate_rmse is not None and k0_rmse is not None and float(k0_rmse) > 0.0
            else None
        )
        availability = per_tau_available[tau_s] / full_future_count if full_future_count else 0.0
        replay_diagnostics = candidate_replay_diagnostics[tau_s]
        local_pass = bool(
            availability >= MIN_AVAILABILITY - 1.0e-12
            and per_tau_future_usage[tau_s] == 0
            and int(replay_diagnostics["nonfinite_count"]) == 0
            and replay_diagnostics["nis"]["count"] == replay_diagnostics["updated_count"]
            and ratio is not None
            and ratio <= MAX_CURRENT_RMSE_RATIO + 1.0e-12
            and lag is not None
            and float(lag) <= MAX_BEST_LAG_S + 1.0e-12
            and per_tau_shared[tau_s] >= minimum_shared_count
        )
        candidates[format(tau_s, ".2f")] = {
            "tau_s": tau_s,
            "replay": replay_diagnostics,
            "availability_count": per_tau_available[tau_s],
            "availability_fraction": availability,
            "future_source_usage_count": per_tau_future_usage[tau_s],
            "current_acceleration": current,
            "current_rmse_to_k0_ratio": ratio,
            "lag_profile": {format(key, ".2f"): value for key, value in lag_profile.items()},
            "best_lag_s": lag,
            "current_zoh_shared_feasible_count": per_tau_shared[tau_s],
            "minimum_required_shared_count": minimum_shared_count,
            "local_pass": local_pass,
        }

    return {
        "episode": episode_dir.name,
        "bag": str(bag),
        "replay_equivalence": replay_equivalence,
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_dir.name],
        "source_pair_failure_count": source_pair_failure_count,
        "k0_current_acceleration": k0_metrics,
        "expected_k0_current_rmse_mps2": EXPECTED_K0_RMSE[episode_dir.name],
        "k0_current_zoh_shared_feasible_count": k0_shared_count,
        "expected_k0_current_zoh_shared_feasible_count": EXPECTED_K0_SHARED[episode_dir.name],
        "candidates": candidates,
    }


def provenance_pass(episode: dict[str, Any]) -> bool:
    rmse = episode["k0_current_acceleration"]["vector_error_mps2"]["rmse"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and int(episode["full_future_inner_count"])
        == int(episode["expected_full_future_inner_count"])
        and int(episode["source_pair_failure_count"]) == 0
        and rmse is not None
        and abs(float(rmse) - float(episode["expected_k0_current_rmse_mps2"]))
        <= BASELINE_TOLERANCE
        and int(episode["k0_current_zoh_shared_feasible_count"])
        == int(episode["expected_k0_current_zoh_shared_feasible_count"])
    )


def classify(
    episodes: Sequence[dict[str, Any]], provenance_ok: bool
) -> tuple[str, float | None, list[float]]:
    if not provenance_ok:
        return PROVENANCE_FAILURE, None, []
    shared_passing: list[float] = []
    for tau_s in TAU_GRID_S:
        key = format(tau_s, ".2f")
        if all(bool(episode["candidates"][key]["local_pass"]) for episode in episodes):
            shared_passing.append(tau_s)
    if shared_passing:
        def ranking(tau_s: float) -> tuple[float, float, float]:
            key = format(tau_s, ".2f")
            ratios = [
                float(episode["candidates"][key]["current_rmse_to_k0_ratio"])
                for episode in episodes
            ]
            lags = [float(episode["candidates"][key]["best_lag_s"]) for episode in episodes]
            return max(ratios), max(lags), tau_s

        selected = min(shared_passing, key=ranking)
        return SUPPORTED, selected, shared_passing

    episode_has_local_pass = [
        any(bool(candidate["local_pass"]) for candidate in episode["candidates"].values())
        for episode in episodes
    ]
    if all(episode_has_local_pass):
        return MIXED, None, []
    return NOT_SUPPORTED, None, []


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
    args = parser.parse_args()
    validate_episode_dirs(args.episode_dirs)
    if not args.replay_executable.is_file():
        raise SystemExit(f"replay executable not found: {args.replay_executable}")

    episodes = [evaluate_episode(path, args.replay_executable) for path in args.episode_dirs]
    provenance_ok = all(provenance_pass(episode) for episode in episodes)
    conclusion, selected_tau_s, shared_passing = classify(episodes, provenance_ok)
    payload = {
        "schema_version": 1,
        "new_sitl_run": False,
        "production_estimator_behavior_modified": False,
        "ground_truth_usage": "offline current-acceleration and shared-control scoring only",
        "candidate_runtime_inputs": "formal replay position measurement, UAV velocity, production update-status sequence only",
        "tau_grid_s": list(TAU_GRID_S),
        "gate": {
            "minimum_availability": MIN_AVAILABILITY,
            "maximum_current_rmse_to_k0_ratio": MAX_CURRENT_RMSE_RATIO,
            "maximum_best_lag_s": MAX_BEST_LAG_S,
            "minimum_shared_count_to_k0_ratio": MIN_SHARED_COUNT_RATIO,
            "baseline_tolerance": BASELINE_TOLERANCE,
            "provenance_pass": provenance_ok,
        },
        "episodes": episodes,
        "shared_passing_tau_s": shared_passing,
        "selected_tau_s": selected_tau_s,
        "conclusion": conclusion,
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False))
    return 0 if conclusion == SUPPORTED else 2


if __name__ == "__main__":
    raise SystemExit(main())
