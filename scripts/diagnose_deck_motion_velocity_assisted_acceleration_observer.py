#!/usr/bin/env python3
"""Design-only replay qualification of the fixed VA0 velocity-assisted acceleration observer."""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
import subprocess
from typing import Any, Sequence

import numpy as np
import yaml

from analyze_readiness_break_local_dynamics import physical_acceleration
from analyze_readiness_relative_mpc_oracle_decomposition import load_samples
from diagnose_deck_motion_acceleration_source_architecture import (
    AccelerationSourceRecord,
    parse_acceleration_source_output,
    select_causal_source,
    summary,
)
from diagnose_deck_motion_kf_acceleration_temporal_error_structure import (
    LAG_GRID_S,
    best_lag,
    build_lag_profile,
)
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

SAMPLE_TIME_TOLERANCE_S = 1.0e-9
MIN_VARIANCE = 1.0e-12
MIN_AVAILABILITY = 0.95
MAX_CURRENT_RMSE_RATIO = 0.80
MAX_BEST_LAG_S = 0.15
MIN_SHARED_FRACTION = 0.50
BASELINE_TOLERANCE = 1.0e-9
EXPECTED_K0_RMSE = {
    "combined_s1_control": 0.3971665641003438,
    "rigid_body_motion_s1_control": 0.37236721407163076,
}
EXPECTED_K0_SHARED = {
    "combined_s1_control": 10,
    "rigid_body_motion_s1_control": 15,
}

SUPPORTED = "VELOCITY_ASSISTED_ACCELERATION_OBSERVER_SUPPORTED_FOR_HELD_OUT_REPLAY"
NOT_SUPPORTED = "VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED"
MIXED = "VELOCITY_ASSISTED_ACCELERATION_OBSERVER_MIXED"
PROVENANCE_FAILURE = "VELOCITY_ASSISTED_ACCELERATION_OBSERVER_PROVENANCE_FAILURE"


@dataclass(frozen=True)
class KinematicSourceRecord:
    index: int
    valid: bool
    sample_time_s: float | None
    fit_valid: bool | None
    fitted_velocity_ned_mps: tuple[float, float, float] | None
    fitted_velocity_variance_ned_mps2: tuple[float, float, float] | None


@dataclass(frozen=True)
class ObserverOutput:
    acceleration_xy_mps2: tuple[float, float]
    innovation_xy_mps: tuple[float, float]
    nis_xy: tuple[float, float]
    measurement_variance_xy_mps2: tuple[float, float]
    updated: bool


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


def white_jerk_velocity_acceleration_q(dt_s: float, jerk_std_mps3: float) -> np.ndarray:
    if not math.isfinite(dt_s) or not math.isfinite(jerk_std_mps3) or dt_s < 0.0 or jerk_std_mps3 <= 0.0:
        raise ValueError("dt must be nonnegative and jerk std positive finite")
    q = jerk_std_mps3 * jerk_std_mps3
    return q * np.array(
        [[dt_s**3 / 3.0, dt_s**2 / 2.0], [dt_s**2 / 2.0, dt_s]],
        dtype=float,
    )


class AxisVelocityAssistedObserver:
    def __init__(self, jerk_std_mps3: float, initial_acceleration_std_mps2: float) -> None:
        if not math.isfinite(jerk_std_mps3) or jerk_std_mps3 <= 0.0:
            raise ValueError("jerk std must be positive finite")
        if not math.isfinite(initial_acceleration_std_mps2) or initial_acceleration_std_mps2 <= 0.0:
            raise ValueError("initial acceleration std must be positive finite")
        self.jerk_std_mps3 = jerk_std_mps3
        self.initial_acceleration_variance = initial_acceleration_std_mps2**2
        self.state = np.zeros(2, dtype=float)
        self.covariance = np.zeros((2, 2), dtype=float)
        self.last_sample_time_s: float | None = None
        self.initialized = False

    def step(
        self,
        sample_time_s: float,
        fit_valid: bool,
        fitted_velocity_mps: float,
        fitted_velocity_variance_mps2: float,
        initial_k0_acceleration_mps2: float,
    ) -> tuple[float, float, float, bool] | None:
        values = (
            sample_time_s,
            fitted_velocity_mps,
            fitted_velocity_variance_mps2,
            initial_k0_acceleration_mps2,
        )
        if not all(math.isfinite(value) for value in values) or fitted_velocity_variance_mps2 < 0.0:
            raise ValueError("observer input must be finite with nonnegative variance")
        measurement_variance = max(float(fitted_velocity_variance_mps2), MIN_VARIANCE)
        if not self.initialized:
            if not fit_valid:
                return None
            self.state[:] = (fitted_velocity_mps, initial_k0_acceleration_mps2)
            self.covariance[:, :] = (
                (measurement_variance, 0.0),
                (0.0, self.initial_acceleration_variance),
            )
            self.last_sample_time_s = sample_time_s
            self.initialized = True
            return float(self.state[1]), 0.0, 0.0, True

        assert self.last_sample_time_s is not None
        dt_s = sample_time_s - self.last_sample_time_s
        if dt_s < -SAMPLE_TIME_TOLERANCE_S:
            raise ValueError("observer sample time must not move backward")
        if dt_s <= SAMPLE_TIME_TOLERANCE_S:
            return float(self.state[1]), 0.0, 0.0, False

        transition = np.array([[1.0, dt_s], [0.0, 1.0]], dtype=float)
        predicted_state = transition @ self.state
        predicted_covariance = (
            transition @ self.covariance @ transition.T
            + white_jerk_velocity_acceleration_q(dt_s, self.jerk_std_mps3)
        )
        innovation = 0.0
        nis = 0.0
        updated = False
        if fit_valid:
            innovation = float(fitted_velocity_mps - predicted_state[0])
            innovation_variance = float(predicted_covariance[0, 0] + measurement_variance)
            if not math.isfinite(innovation_variance) or innovation_variance <= 0.0:
                raise ValueError("observer innovation variance must be positive finite")
            gain = predicted_covariance[:, 0] / innovation_variance
            self.state = predicted_state + gain * innovation
            identity_minus_kh = np.eye(2, dtype=float)
            identity_minus_kh[:, 0] -= gain
            self.covariance = (
                identity_minus_kh @ predicted_covariance @ identity_minus_kh.T
                + np.outer(gain, gain) * measurement_variance
            )
            nis = innovation * innovation / innovation_variance
            updated = True
        else:
            self.state = predicted_state
            self.covariance = predicted_covariance
        self.covariance = 0.5 * (self.covariance + self.covariance.T)
        self.last_sample_time_s = sample_time_s
        if not np.all(np.isfinite(self.state)) or not np.all(np.isfinite(self.covariance)):
            raise ValueError("observer produced nonfinite state")
        if float(np.min(np.linalg.eigvalsh(self.covariance))) < -1.0e-10:
            raise ValueError("observer covariance lost positive semidefiniteness")
        return float(self.state[1]), innovation, nis, updated


class VelocityAssistedObserver2d:
    def __init__(self, jerk_std_mps3: float, initial_acceleration_std_mps2: float) -> None:
        self.axes = (
            AxisVelocityAssistedObserver(jerk_std_mps3, initial_acceleration_std_mps2),
            AxisVelocityAssistedObserver(jerk_std_mps3, initial_acceleration_std_mps2),
        )

    def step(
        self,
        sample_time_s: float,
        fit_valid: bool,
        fitted_velocity_xy_mps: tuple[float, float],
        fitted_velocity_variance_xy_mps2: tuple[float, float],
        initial_k0_acceleration_xy_mps2: tuple[float, float],
    ) -> ObserverOutput | None:
        outputs = [
            axis.step(
                sample_time_s,
                fit_valid,
                fitted_velocity_xy_mps[index],
                fitted_velocity_variance_xy_mps2[index],
                initial_k0_acceleration_xy_mps2[index],
            )
            for index, axis in enumerate(self.axes)
        ]
        if any(output is None for output in outputs):
            return None
        assert outputs[0] is not None and outputs[1] is not None
        return ObserverOutput(
            acceleration_xy_mps2=(outputs[0][0], outputs[1][0]),
            innovation_xy_mps=(outputs[0][1], outputs[1][1]),
            nis_xy=(outputs[0][2], outputs[1][2]),
            measurement_variance_xy_mps2=fitted_velocity_variance_xy_mps2,
            updated=bool(outputs[0][3] or outputs[1][3]),
        )


def inject_design_queries(replay_input: str) -> str:
    lines: list[str] = []
    for line in replay_input.splitlines():
        lines.append(line)
        if line.startswith("PREDICT "):
            fields = line.split()
            if len(fields) != 3:
                raise RuntimeError(f"malformed PREDICT line: {line}")
            lines.append(f"ACCEL_SOURCE {fields[1]}")
            lines.append(f"KINEMATIC_SOURCE {fields[1]}")
    return "\n".join(lines) + "\n"


def parse_kinematic_source_output(text: str) -> dict[int, KinematicSourceRecord]:
    output: dict[int, KinematicSourceRecord] = {}
    for line in text.splitlines():
        fields = line.split("\t")
        if not fields or fields[0] != "K":
            continue
        if len(fields) < 3:
            raise RuntimeError(f"malformed kinematic-source line: {line}")
        index = int(fields[1])
        if index in output:
            raise RuntimeError(f"duplicate kinematic-source index: {index}")
        valid = fields[2] == "1"
        if not valid:
            if len(fields) != 3:
                raise RuntimeError(f"invalid kinematic-source field count: {len(fields)}")
            output[index] = KinematicSourceRecord(index, False, None, None, None, None)
            continue
        if len(fields) != 11:
            raise RuntimeError(f"unexpected kinematic-source field count for {index}: {len(fields)}")
        sample_time_s = float(fields[3])
        fit_flag = int(fields[4])
        values = tuple(float(value) for value in fields[5:11])
        if (
            not math.isfinite(sample_time_s)
            or fit_flag not in (0, 1)
            or not all(math.isfinite(value) for value in values)
            or any(value < 0.0 for value in values[3:6])
        ):
            raise RuntimeError(f"invalid kinematic-source values for {index}")
        output[index] = KinematicSourceRecord(
            index,
            True,
            sample_time_s,
            bool(fit_flag),
            values[0:3],  # type: ignore[arg-type]
            values[3:6],  # type: ignore[arg-type]
        )
    return output


def controller_observer_parameters(controller_config: Path) -> tuple[float, float]:
    params = yaml.safe_load(controller_config.read_text(encoding="utf-8"))[
        "px4_aruco_landing_node"
    ]["ros__parameters"]
    jerk = float(params["deck_motion_shadow.linear_jerk_std_mps3"])
    initial_acceleration_std = float(params["deck_motion_shadow.initial_acceleration_std_mps2"])
    if not math.isfinite(jerk) or jerk <= 0.0 or not math.isfinite(initial_acceleration_std) or initial_acceleration_std <= 0.0:
        raise ValueError("observer parameters must be positive finite")
    return jerk, initial_acceleration_std


def run_design_replay(
    episode_dir: Path, executable: Path
) -> tuple[
    dict[int, AccelerationSourceRecord],
    dict[int, KinematicSourceRecord],
    dict[str, Any],
    dict[str, Any],
]:
    inputs = load_episode_inputs(episode_dir / "bag", require_provenance=True)
    replay_input = build_replay_input(episode_dir, inputs, require_provenance=True)
    completed = subprocess.run(
        [str(executable)],
        input=inject_design_queries(replay_input),
        text=True,
        capture_output=True,
        check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(f"VA0 replay failed for {episode_dir.name}: {completed.stderr.strip()}")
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
    return (
        parse_acceleration_source_output(completed.stdout),
        parse_kinematic_source_output(completed.stdout),
        inputs,
        equivalence,
    )


def build_observer_outputs(
    episode_dir: Path,
    acceleration_sources: dict[int, AccelerationSourceRecord],
    kinematic_sources: dict[int, KinematicSourceRecord],
    trajectories: Sequence[Any],
) -> tuple[dict[int, ObserverOutput], dict[str, Any]]:
    jerk_std, initial_acceleration_std = controller_observer_parameters(
        episode_dir / "controller_config.yaml"
    )
    observer = VelocityAssistedObserver2d(jerk_std, initial_acceleration_std)
    outputs: dict[int, ObserverOutput] = {}
    missing_pair_count = 0
    sample_time_mismatch_count = 0
    fit_flag_mismatch_count = 0
    future_sample_count = 0
    innovations_n: list[float] = []
    innovations_e: list[float] = []
    nis_n: list[float] = []
    nis_e: list[float] = []
    variances_n: list[float] = []
    variances_e: list[float] = []
    update_count = 0
    repeated_query_count = 0

    for trajectory in sorted(trajectories, key=lambda item: int(item.index)):
        index = int(trajectory.index)
        acceleration = acceleration_sources.get(index)
        kinematic = kinematic_sources.get(index)
        if (
            acceleration is None
            or kinematic is None
            or not acceleration.valid
            or not kinematic.valid
            or acceleration.sample_time_s is None
            or kinematic.sample_time_s is None
            or acceleration.kf_acceleration_ned_mps2 is None
            or kinematic.fitted_velocity_ned_mps is None
            or kinematic.fitted_velocity_variance_ned_mps2 is None
            or acceleration.fit_valid is None
            or kinematic.fit_valid is None
        ):
            missing_pair_count += 1
            continue
        if abs(acceleration.sample_time_s - kinematic.sample_time_s) > SAMPLE_TIME_TOLERANCE_S:
            sample_time_mismatch_count += 1
            continue
        if acceleration.fit_valid != kinematic.fit_valid:
            fit_flag_mismatch_count += 1
            continue
        if kinematic.sample_time_s > float(trajectory.publish_time_s) + SAMPLE_TIME_TOLERANCE_S:
            future_sample_count += 1
            continue
        result = observer.step(
            kinematic.sample_time_s,
            bool(kinematic.fit_valid),
            (
                float(kinematic.fitted_velocity_ned_mps[0]),
                float(kinematic.fitted_velocity_ned_mps[1]),
            ),
            (
                float(kinematic.fitted_velocity_variance_ned_mps2[0]),
                float(kinematic.fitted_velocity_variance_ned_mps2[1]),
            ),
            (
                float(acceleration.kf_acceleration_ned_mps2[0]),
                float(acceleration.kf_acceleration_ned_mps2[1]),
            ),
        )
        if result is None:
            continue
        outputs[index] = result
        variances_n.append(result.measurement_variance_xy_mps2[0])
        variances_e.append(result.measurement_variance_xy_mps2[1])
        if result.updated:
            update_count += 1
            innovations_n.append(result.innovation_xy_mps[0])
            innovations_e.append(result.innovation_xy_mps[1])
            nis_n.append(result.nis_xy[0])
            nis_e.append(result.nis_xy[1])
        else:
            repeated_query_count += 1

    return outputs, {
        "missing_pair_count": missing_pair_count,
        "sample_time_mismatch_count": sample_time_mismatch_count,
        "fit_flag_mismatch_count": fit_flag_mismatch_count,
        "future_sample_count": future_sample_count,
        "observer_output_count": len(outputs),
        "observer_update_count": update_count,
        "repeated_query_count": repeated_query_count,
        "innovation_n_mps": summary(innovations_n),
        "innovation_e_mps": summary(innovations_e),
        "nis_n": summary(nis_n),
        "nis_e": summary(nis_e),
        "fitted_velocity_variance_n_mps2": summary(variances_n),
        "fitted_velocity_variance_e_mps2": summary(variances_e),
    }


def error_summary(vectors: Sequence[tuple[float, float]], truths: Sequence[tuple[float, float]]) -> dict[str, Any]:
    if len(vectors) != len(truths):
        raise ValueError("vector/truth count mismatch")
    return summary(
        [math.hypot(vector[0] - truth[0], vector[1] - truth[1]) for vector, truth in zip(vectors, truths)]
    )


def evaluate_episode(episode_dir: Path, executable: Path) -> dict[str, Any]:
    bag = episode_dir / "bag"
    acceleration_sources, kinematic_sources, replay_inputs, replay_equivalence = run_design_replay(
        episode_dir, executable
    )
    trajectories = replay_inputs["trajectories"]
    observer_outputs, observer_diagnostics = build_observer_outputs(
        episode_dir, acceleration_sources, kinematic_sources, trajectories
    )
    samples = load_samples(bag)
    records = sorted(load_records(bag), key=lambda item: item.bag_time_s)
    physical_deck, _physical_uav = load_physical_truth(bag)

    full_future_count = 0
    k0_vectors: list[tuple[float, float]] = []
    va0_vectors: list[tuple[float, float]] = []
    truths: list[tuple[float, float]] = []
    va0_timed: list[tuple[float, tuple[float, float]]] = []
    candidate_available_count = 0
    k0_shared_count = 0
    va0_shared_count = 0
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
        full_future_count += 1
        selection = select_causal_source(
            trajectories,
            acceleration_sources,
            sample.time_s,
            record.value("query_time_s"),
        )
        if selection is None or selection.source.kf_acceleration_ned_mps2 is None:
            source_pair_failure_count += 1
            continue
        truth_raw = physical_acceleration(physical_deck, sample.time_s)
        if truth_raw is None:
            raise RuntimeError("full-future cohort lost current physical acceleration")
        truth = (float(truth_raw[0]), float(truth_raw[1]))
        k0 = (
            float(selection.source.kf_acceleration_ned_mps2[0]),
            float(selection.source.kf_acceleration_ned_mps2[1]),
        )
        k0_vectors.append(k0)
        truths.append(truth)
        if solve_xy_shared_feasibility(sample, previous_control, actual, [k0] * HORIZON_STEPS):
            k0_shared_count += 1

        candidate = observer_outputs.get(selection.trajectory_index)
        if candidate is None:
            continue
        candidate_available_count += 1
        va0 = candidate.acceleration_xy_mps2
        va0_vectors.append(va0)
        va0_timed.append((float(sample.time_s), va0))
        if solve_xy_shared_feasibility(sample, previous_control, actual, [va0] * HORIZON_STEPS):
            va0_shared_count += 1

    if len(k0_vectors) != len(truths):
        raise AssertionError("K0/truth cohort mismatch")
    k0_metrics = error_summary(k0_vectors, truths)
    # VA0 is expected to be available for the full qualifying cohort. If not, score only available
    # pairs but let the explicit availability gate fail closed.
    va0_truths = truths[:0]
    if candidate_available_count:
        # Reconstruct truth pairing from VA0 timed sample times to avoid assuming missing candidates are suffix-only.
        va0_truths = []
        for time_s, _vector in va0_timed:
            truth_raw = physical_acceleration(physical_deck, time_s)
            if truth_raw is None:
                raise RuntimeError("VA0 cohort lost current physical acceleration")
            va0_truths.append((float(truth_raw[0]), float(truth_raw[1])))
    va0_metrics = error_summary(va0_vectors, va0_truths)

    def truth_lookup(time_s: float) -> tuple[float, float] | None:
        truth_raw = physical_acceleration(physical_deck, time_s)
        if truth_raw is None:
            return None
        return (float(truth_raw[0]), float(truth_raw[1]))

    va0_lag_profile = build_lag_profile(va0_timed, truth_lookup, LAG_GRID_S)
    selected_lag = best_lag(va0_lag_profile) if va0_timed else None
    availability = candidate_available_count / full_future_count if full_future_count else 0.0
    shared_fraction = va0_shared_count / full_future_count if full_future_count else 0.0
    k0_rmse = k0_metrics["rmse"]
    va0_rmse = va0_metrics["rmse"]
    rmse_ratio = (
        float(va0_rmse) / float(k0_rmse)
        if k0_rmse is not None and va0_rmse is not None and float(k0_rmse) > 0.0
        else None
    )
    promotion_pass = bool(
        availability >= MIN_AVAILABILITY - 1.0e-12
        and observer_diagnostics["future_sample_count"] == 0
        and observer_diagnostics["missing_pair_count"] == 0
        and observer_diagnostics["sample_time_mismatch_count"] == 0
        and observer_diagnostics["fit_flag_mismatch_count"] == 0
        and rmse_ratio is not None
        and rmse_ratio <= MAX_CURRENT_RMSE_RATIO + 1.0e-12
        and selected_lag is not None
        and float(selected_lag) <= MAX_BEST_LAG_S + 1.0e-12
        and va0_shared_count > k0_shared_count
        and shared_fraction >= MIN_SHARED_FRACTION - 1.0e-12
    )
    return {
        "episode": episode_dir.name,
        "bag": str(bag),
        "replay_equivalence": replay_equivalence,
        "full_future_inner_count": full_future_count,
        "expected_full_future_inner_count": EXPECTED_FULL_FUTURE_COUNTS[episode_dir.name],
        "source_pair_failure_count": source_pair_failure_count,
        "observer_diagnostics": observer_diagnostics,
        "k0_current_vector_error_mps2": k0_metrics,
        "expected_k0_current_rmse_mps2": EXPECTED_K0_RMSE[episode_dir.name],
        "va0_current_vector_error_mps2": va0_metrics,
        "va0_to_k0_current_rmse_ratio": rmse_ratio,
        "va0_availability_count": candidate_available_count,
        "va0_availability_fraction": availability,
        "va0_lag_profile": {format(lag, ".2f"): metrics for lag, metrics in va0_lag_profile.items()},
        "va0_best_lag_s": selected_lag,
        "k0_shared_feasible_count": k0_shared_count,
        "expected_k0_shared_feasible_count": EXPECTED_K0_SHARED[episode_dir.name],
        "va0_shared_feasible_count": va0_shared_count,
        "va0_shared_fraction_of_full_future": shared_fraction,
        "va0_shared_improvement_count": va0_shared_count - k0_shared_count,
        "promotion_pass": promotion_pass,
    }


def provenance_pass(episode: dict[str, Any]) -> bool:
    k0_rmse = episode["k0_current_vector_error_mps2"]["rmse"]
    diagnostics = episode["observer_diagnostics"]
    return bool(
        episode["replay_equivalence"]["strict_equivalence_pass"]
        and int(episode["full_future_inner_count"])
        == int(episode["expected_full_future_inner_count"])
        and int(episode["source_pair_failure_count"]) == 0
        and k0_rmse is not None
        and abs(float(k0_rmse) - float(episode["expected_k0_current_rmse_mps2"]))
        <= BASELINE_TOLERANCE
        and int(episode["k0_shared_feasible_count"])
        == int(episode["expected_k0_shared_feasible_count"])
        and int(diagnostics["future_sample_count"]) == 0
        and int(diagnostics["sample_time_mismatch_count"]) == 0
        and int(diagnostics["fit_flag_mismatch_count"]) == 0
    )


def classify(episodes: Sequence[dict[str, Any]], provenance_ok: bool) -> str:
    if not provenance_ok:
        return PROVENANCE_FAILURE
    passes = [bool(item["promotion_pass"]) for item in episodes]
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
    if not args.replay_executable.is_file():
        raise SystemExit(f"replay executable not found: {args.replay_executable}")

    episodes = [evaluate_episode(path, args.replay_executable) for path in args.episode_dirs]
    provenance_ok = all(provenance_pass(item) for item in episodes)
    conclusion = classify(episodes, provenance_ok)
    payload = {
        "schema_version": 1,
        "new_sitl_run": False,
        "production_estimator_behavior_modified": False,
        "ground_truth_usage": "offline VA0 current-accuracy, lag-profile, and shared-control-set scoring only",
        "candidate": {
            "name": "VA0_VELOCITY_ASSISTED_ACCELERATION_OBSERVER",
            "state": "[velocity, acceleration] per horizontal axis",
            "process_noise": "production linear_jerk_std_mps3 white jerk",
            "measurement": "causal quadratic-fit velocity",
            "measurement_variance": "fitted kinematic covariance velocity diagonal",
            "initial_acceleration": "underlying K0 at first fit-valid sample",
            "parameter_search": False,
        },
        "episodes": episodes,
        "gate": {
            "minimum_availability": MIN_AVAILABILITY,
            "maximum_current_rmse_ratio": MAX_CURRENT_RMSE_RATIO,
            "maximum_best_lag_s": MAX_BEST_LAG_S,
            "minimum_shared_fraction": MIN_SHARED_FRACTION,
            "requires_shared_count_improvement": True,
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
