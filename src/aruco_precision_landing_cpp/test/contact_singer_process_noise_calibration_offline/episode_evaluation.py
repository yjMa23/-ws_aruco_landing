"""Independent sensor, Singer-filter, dense-flow and GT error replay."""
from __future__ import annotations

import csv
import hashlib
import importlib.util
import json
import math
import os
import struct
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.linalg import expm


_truth_path = Path(__file__).resolve().parents[1] / "synthetic_joint_uncertainty_offline" / "qualify_joint_uncertainty.py"
_spec = importlib.util.spec_from_file_location("process_noise_truth_only", _truth_path)
_truth = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_truth)
_SCENES = ("static", "constant", "heave", "rollpitch", "combined")
_TAU_DENSE = np.arange(201, dtype=float) * 0.005
_TAU_COARSE = np.arange(21, dtype=float) * 0.05


def _sha(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


@lru_cache(maxsize=512)
def _transition(dt: float) -> tuple[np.ndarray, np.ndarray]:
    if not math.isfinite(dt) or not 0.0 <= dt <= 2.0:
        raise ValueError("Singer interval outside [0, 2] seconds")
    a = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -4.0]])
    block = np.zeros((6, 6))
    block[:3, :3] = a
    block[3:, 3:] = -a.T
    block[2, 5] = 0.005**2
    exponential = expm(block * dt)
    f = exponential[:3, :3]
    q = exponential[:3, 3:] @ f.T
    return f, (q + q.T) * 0.5


def _quat_exp(vector: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        q = np.r_[1.0, 0.5 * vector]
    else:
        q = np.r_[math.cos(angle / 2.0), vector * (math.sin(angle / 2.0) / angle)]
    return q / np.linalg.norm(q)


def _quat_mul(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    return np.r_[
        left[0] * right[0] - left[1:] @ right[1:],
        left[0] * right[1:] + right[0] * left[1:] + np.cross(left[1:], right[1:]),
    ]


def _flow(left: np.ndarray, dt: float) -> np.ndarray:
    result = left.copy()
    result[0] += dt
    f, _ = _transition(dt)
    for axis in range(3):
        result[[1 + axis, 4 + axis, 7 + axis]] = f @ left[[1 + axis, 4 + axis, 7 + axis]]
    increment = _quat_exp(left[14:17] * dt + 0.5 * left[17:20] * dt * dt)
    result[10:14] = _quat_mul(increment, left[10:14])
    result[10:14] /= np.linalg.norm(result[10:14])
    result[14:17] += left[17:20] * dt
    return result


def _stats(values: np.ndarray) -> dict:
    return {
        "count": int(len(values)),
        "mean": values.mean(axis=0).tolist(),
        "rmse": np.sqrt((values * values).mean(axis=0)).tolist(),
        "p95": np.quantile(values, 0.95, axis=0).tolist(),
        "p99": np.quantile(values, 0.99, axis=0).tolist(),
        "maximum": values.max(axis=0).tolist(),
    }


def _timing(values: list[dict]) -> dict:
    result = {}
    for field in ("input_parse_s", "producer_s", "through_output_s", "through_cost_record_s"):
        milliseconds = np.array([float(row[field]) * 1000.0 for row in values])
        result[field] = {
            "count": int(len(milliseconds)),
            "mean_ms": float(milliseconds.mean()),
            "p95_ms": float(np.quantile(milliseconds, 0.95)),
            "p99_ms": float(np.quantile(milliseconds, 0.99)),
            "max_ms": float(milliseconds.max()),
            "miss50": int((milliseconds > 50.0).sum()),
        }
    return result


def _records(path: Path, magic: bytes, expected_count: int, frame_count: int = 601,
             tick_period: int = 601) -> list[np.ndarray]:
    if frame_count <= 0 or tick_period <= 0:
        raise ValueError("binary record dimensions must be positive")
    values = []
    with path.open("rb") as source:
        if source.readline() != magic:
            raise ValueError(f"binary header mismatch: {path}")
        for frame_index in range(frame_count):
            header = source.read(8)
            if len(header) != 8:
                raise ValueError(f"missing frame record {frame_index}: {path}")
            record_tick, count = struct.unpack("<II", header)
            if record_tick != frame_index % tick_period or count not in (0, expected_count):
                raise ValueError(f"frame record identity/count mismatch: {path}")
            payload = source.read(count * 20 * 8)
            if len(payload) != count * 20 * 8:
                raise ValueError(f"truncated frame record {frame_index}: {path}")
            frame = np.frombuffer(payload, dtype="<f8").reshape(count, 20).copy()
            if not np.isfinite(frame).all():
                raise ValueError(f"nonfinite prediction at frame {frame_index}: {path}")
            values.append(frame)
        if source.read(1):
            raise ValueError(f"trailing binary bytes: {path}")
    return values


def _episode_result(profile: dict, protocol: dict, observations: list[dict], metadata: list[dict],
                    timing: list[dict], coarse: list[np.ndarray], dense: list[np.ndarray],
                    expected_epoch: int, error_path: Path | None, *, timing_frame_offset: int = 0,
                    write_error_trace: bool = False) -> dict:
    episode = profile["episode"]
    role = profile["split"]
    scene = profile["scene"]
    seed = int(profile["seed"])
    if role not in ("development", "calibration", "test") or scene not in _SCENES:
        raise ValueError("unregistered episode role or scene")
    scene_index = _SCENES.index(scene)
    domain = protocol["seed_domains"][role]
    replica = seed - domain["base"] - scene_index * 100000
    if not domain["replica_min"] <= replica <= domain["replica_max"]:
        raise ValueError("episode seed is outside its frozen role namespace")
    expected_episode = (f"controller_development_{scene}_{seed}" if role == "development"
                        else f"singer_{role}_{scene}_{seed}")
    if episode != expected_episode or len(observations) != 601 or len(metadata) != 601 or len(timing) != 601:
        raise ValueError("episode identity or 601-tick cardinality mismatch")

    rng = np.random.RandomState(seed)
    random = rng.randint(0, 2**32, size=1 + 601 * 6, dtype=np.uint32)
    phase = int(random[0] % 31)
    if phase != int(profile["dropout_phase"]):
        raise ValueError("episode dropout phase does not match its MT19937 seed")
    noise = np.sqrt(3.0) * np.array([.01, .01, .015, .003, .003, .003]) * (
        2.0 * (random[1:].astype(float).reshape(601, 6) + .5) / 4294967296.0 - 1.0)
    relative_times = np.arange(601) * .05
    truth_p, truth_v, truth_q, truth_w = _truth.profile_truth(profile, relative_times)
    state = np.zeros((3, 3))
    covariance = np.zeros((3, 3, 3))
    anchor = 0.0
    accepted = 0
    support_flags = []
    frame_errors = []
    statuses: dict[str, int] = {}
    missing = invalid = valid_origins = 0
    max_sensor_difference = max_mean_difference = max_dense_difference = 0.0
    error_digest = hashlib.sha256()
    error_digest.update(b"PROCESS_NOISE_ERRORS_V1\n")
    error_stream = error_path.open("xb") if error_path is not None and write_error_trace else None
    if error_stream:
        error_stream.write(b"PROCESS_NOISE_ERRORS_V1\n")
    try:
        for tick, (raw, frame, cost, coarse_row, dense_row) in enumerate(zip(observations, metadata, timing, coarse, dense)):
            now = 1000.0 + tick * .05
            body = np.array([.2 * relative_times[tick], -.1 * relative_times[tick], -5.0])
            expected_rel = truth_p[tick] - body + noise[tick, :3]
            expected_q = _quat_mul(_quat_exp(noise[tick, 3:]), truth_q[tick])
            measured_rel = np.array([float(raw[f"rel_p{k}"]) for k in "xyz"])
            measured_q = np.array([float(raw[k]) for k in ("qw", "qx", "qy", "qz")])
            measured_body = np.array([float(raw[f"uav_p{k}"]) for k in "xyz"])
            measured_velocity = np.array([float(raw[f"uav_v{k}"]) for k in "xyz"])
            sensor_delta = max(float(np.abs(measured_rel - expected_rel).max()),
                               float(np.abs(measured_q - expected_q).max()),
                               float(np.abs(measured_body - body).max()),
                               float(np.abs(measured_velocity - [.2, -.1, 0.0]).max()))
            max_sensor_difference = max(max_sensor_difference, sensor_delta)
            if sensor_delta > 3e-12:
                raise ValueError("sensor observation does not match its frozen MT19937 model")
            available = ((tick + phase) % 31 >= 2 and not (120 <= tick % 300 <= 128)
                         and not (200 <= tick % 300 <= 246))
            if (bool(int(raw["available"])) != available or raw["episode"] != episode or raw["split"] != role
                    or raw["scene"] != scene or int(raw["tick"]) != tick or int(raw["seed"]) != seed
                    or float(raw["time_s"]) != now):
                raise ValueError("sensor identity, time or dropout contract mismatch")
            if (frame["episode"] != episode or frame["split"] != role or frame["scene"] != scene
                    or int(frame["seed"]) != seed or int(frame["epoch"]) != expected_epoch
                    or int(frame["tick"]) != tick or float(frame["time"]) != now
                    or frame["H"] != "0" or frame["scope"] != "NOT_CALIBRATED"):
                raise ValueError("Producer metadata identity/H contract mismatch")

            status = int(frame["status"])
            statuses[str(status)] = statuses.get(str(status), 0) + 1
            valid = bool(int(frame["valid"]))
            age = float(frame["age"])
            z = measured_rel + measured_body
            if status in (0, 2):
                if not available:
                    raise ValueError("estimator initialized without an observation")
                state[:] = 0.0
                state[:, 0] = z
                covariance[:] = np.diag([.04, 1.0, 1.0])
                anchor = now
                accepted = 1
            elif status == 1:
                if not available or now <= anchor:
                    raise ValueError("estimator update violates its observation clock")
                f, q = _transition(now - anchor)
                for axis in range(3):
                    predicted = f @ state[axis]
                    p = f @ covariance[axis] @ f.T + q
                    measurement_variance = (.015 if axis == 2 else .01) ** 2
                    gain = p[:, 0] / (p[0, 0] + measurement_variance)
                    state[axis] = predicted + gain * (z[axis] - predicted[0])
                    c = np.eye(3) - np.outer(gain, [1.0, 0.0, 0.0])
                    covariance[axis] = c @ p @ c.T + measurement_variance * np.outer(gain, gain)
                    covariance[axis] = (covariance[axis] + covariance[axis].T) * .5
                anchor = now
                accepted += 1
            elif status >= 3:
                if not available:
                    raise ValueError("rejected observation status without a measurement")
                accepted = 0
            else:
                if status != -1 or available:
                    raise ValueError("missing observation has an invalid estimator status")
                missing += 1

            supported = valid and status == 1 and age <= 1e-9 and accepted >= 20
            if int(frame["accepted_count"]) != accepted or bool(int(frame["supported"])) != supported:
                raise ValueError("support set or accepted-count mismatch")
            if valid:
                if age != now - anchor:
                    raise ValueError("observation age differs from the accepted image clock")
            else:
                if age != -1.0 or len(coarse_row) or len(dense_row):
                    raise ValueError("invalid prediction was filled or assigned a synthetic age")
                invalid += 1

            if len(coarse_row) != (21 if valid else 0) or len(dense_row) != (201 if valid else 0):
                raise ValueError("validity does not match full21/full201 prediction cardinality")
            error = np.empty((0, 4))
            if valid:
                valid_origins += 1
                if np.max(np.abs(coarse_row[:, 0] - _TAU_COARSE)) > 1e-12 or np.max(np.abs(dense_row[:, 0] - _TAU_DENSE)) > 1e-12:
                    raise ValueError("prediction time grid mismatch")
                if not np.array_equal(dense_row[::10], coarse_row):
                    raise ValueError("dense anchors do not preserve the coarse means")
                expected_dense = np.vstack([
                    coarse_row[index // 10] if index % 10 == 0
                    else _flow(coarse_row[index // 10], (index % 10) * .005)
                    for index in range(201)
                ])
                dense_delta = float(np.abs(expected_dense - dense_row).max())
                max_dense_difference = max(max_dense_difference, dense_delta)
                if dense_delta > 2e-9:
                    raise ValueError("independent Singer/SO(3) dense replay exceeds tolerance")
                for point in dense_row:
                    f, _ = _transition((now + point[0]) - anchor)
                    expected_state = (f @ state.T).reshape(-1)
                    mean_delta = float(np.abs(expected_state - point[1:10]).max())
                    max_mean_difference = max(max_mean_difference, mean_delta)
                    if mean_delta > 2e-9:
                        raise ValueError("independent g=.005 filter mean replay exceeds tolerance")

                gt_p, gt_v, gt_q, gt_w = _truth.profile_truth(profile, (now - 1000.0) + dense_row[:, 0])
                predicted_q = dense_row[:, 10:14]
                if np.max(np.abs(np.linalg.norm(predicted_q, axis=1) - 1.0)) > 1e-12:
                    raise ValueError("non-unit predicted orientation")
                scalar = predicted_q[:, 0] * gt_q[:, 0] + np.sum(predicted_q[:, 1:] * gt_q[:, 1:], axis=1)
                vector = (predicted_q[:, 0:1] * gt_q[:, 1:] - gt_q[:, 0:1] * predicted_q[:, 1:]
                          - np.cross(predicted_q[:, 1:], gt_q[:, 1:]))
                error = np.column_stack((
                    np.linalg.norm(dense_row[:, 1:4] - gt_p, axis=1),
                    np.linalg.norm(dense_row[:, 4:7] - gt_v, axis=1),
                    2.0 * np.arctan2(np.linalg.norm(vector, axis=1), np.abs(scalar)),
                    np.linalg.norm(dense_row[:, 14:17] - gt_w, axis=1),
                ))
                if not np.isfinite(error).all():
                    raise ValueError("nonfinite independent GT error")
                support_flags.append(supported)
                frame_errors.append(error)

            encoded = struct.pack("<II", tick, len(error)) + error.astype("<f8").tobytes()
            error_digest.update(encoded)
            if error_stream:
                error_stream.write(encoded)
            if int(cost["frame"]) != tick + timing_frame_offset:
                raise ValueError("timing row identity mismatch")
            costs = [float(cost[name]) for name in
                     ("input_parse_s", "producer_s", "through_output_s", "through_cost_record_s")]
            if (not np.isfinite(costs).all() or any(value < 0.0 for value in costs)
                    or costs[2] < costs[0] + costs[1] or costs[3] < costs[2]):
                raise ValueError("invalid or nonmonotonic per-frame timing")
        if len(frame_errors) != valid_origins or len(support_flags) != valid_origins:
            raise ValueError("valid-origin error accumulation mismatch")
    finally:
        if error_stream:
            error_stream.flush()
            os.fsync(error_stream.fileno())
            error_stream.close()

    expected_error_sha = error_digest.hexdigest()
    if error_path is not None:
        if not error_path.exists():
            raise ValueError("independent error trace is missing")
        if _sha(error_path) != expected_error_sha:
            raise ValueError("error trace failed its byte/hash check")

    all_errors = np.stack(frame_errors)
    supported_mask = np.asarray(support_flags, dtype=bool)
    supported_errors = all_errors[supported_mask]
    if not len(supported_errors):
        raise ValueError("episode has no supported origin")
    maxima = supported_errors.max(axis=0)
    if role == "development":
        score = None
    else:
        scales = np.asarray(protocol["development_scales_by_scene"][scene], dtype=float)
        if scales.shape != (201, 4) or not np.isfinite(scales).all() or not (scales > 0.0).all():
            raise ValueError("development scales must be finite positive [201,4]")
        score = float(np.max(maxima / scales))
    by_tau = [
        {"tau_s": float(_TAU_DENSE[i]), "supported": _stats(supported_errors[:, i]), "all_valid": _stats(all_errors[:, i])}
        for i in range(201)
    ]
    supported_origins = int(supported_mask.sum())
    supported_fraction = supported_origins / 601.0
    return {
        "pass_": True,
        "episode": episode,
        "role": role,
        "scene": scene,
        "seed": seed,
        "replica": replica,
        "ticks": 601,
        "supported_origins": supported_origins,
        "supported_fraction": supported_fraction,
        "support_gate_pass": supported_fraction >= protocol["minimum_supported_fraction_each_episode"],
        "valid_origins": valid_origins,
        "invalid_origins": invalid,
        "missing_origins": missing,
        "status_counts": statuses,
        "score": score,
        "maxima": maxima.tolist(),
        "by_tau": by_tau,
        "maximum_independent_sensor_difference": max_sensor_difference,
        "maximum_independent_mean_difference": max_mean_difference,
        "maximum_independent_dense_difference": max_dense_difference,
        "error_trace_sha256": expected_error_sha,
        "coarse_points": int(valid_origins * 21),
        "dense_points": int(valid_origins * 201),
        "timing": _timing(timing),
        "model_H_s": 0,
        "real_safety_probability": False,
    }


def evaluate_case(case: Path, protocol: dict, *, write_errors: bool, export_name: str = "primary") -> dict:
    case = Path(case)
    profile_rows = list(csv.DictReader((case / "sensor/episodes.csv").open(newline="")))
    if len(profile_rows) != 1:
        raise ValueError("one sensor episode per case required")
    profile = profile_rows[0]
    role = profile["split"]
    episode = profile["episode"]
    observations = list(csv.DictReader((case / "sensor/observations.csv").open(newline="")))
    exported = case / export_name
    metadata = list(csv.DictReader((exported / "frame_meta.csv").open(newline="")))
    timing = list(csv.DictReader((exported / "timing.csv").open(newline="")))
    coarse = _records(exported / "coarse.bin", b"SINGER_COARSE_V1\n", 21)
    dense = _records(exported / "dense.bin", b"SINGER_DENSE_V1\n", 201)
    error_path = case / "errors.bin"
    return _episode_result(profile, protocol, observations, metadata, timing, coarse, dense, 1,
                           error_path, write_error_trace=write_errors)


def evaluate_development(observations_path: Path, profiles_path: Path, export_path: Path, protocol: dict) -> dict:
    observations = list(csv.DictReader(Path(observations_path).open(newline="")))
    profile_rows = list(csv.DictReader(Path(profiles_path).open(newline="")))
    metadata = list(csv.DictReader((Path(export_path) / "frame_meta.csv").open(newline="")))
    timing = list(csv.DictReader((Path(export_path) / "timing.csv").open(newline="")))
    coarse = _records(Path(export_path) / "coarse.bin", b"SINGER_COARSE_V1\n", 21, 3005, 601)
    dense = _records(Path(export_path) / "dense.bin", b"SINGER_DENSE_V1\n", 201, 3005, 601)
    if len(profile_rows) != 5 or len(observations) != 3005 or len(metadata) != 3005 or len(timing) != 3005:
        raise ValueError("frozen development set must be exactly 5 episodes by 601 ticks")
    if [row["scene"] for row in profile_rows] != list(_SCENES):
        raise ValueError("canonical profile order changed")
    output = {}
    for scene_index, canonical in enumerate(profile_rows):
        scene = canonical["scene"]
        episode_observations = observations[scene_index * 601:(scene_index + 1) * 601]
        episode_meta = metadata[scene_index * 601:(scene_index + 1) * 601]
        episode_timing = timing[scene_index * 601:(scene_index + 1) * 601]
        episode_coarse = coarse[scene_index * 601:(scene_index + 1) * 601]
        episode_dense = dense[scene_index * 601:(scene_index + 1) * 601]
        episode = episode_observations[0]["episode"]
        seed = int(episode_observations[0]["seed"])
        profile = dict(canonical, episode=episode, split="development", scene=scene, seed=seed)
        result = _episode_result(profile, protocol, episode_observations, episode_meta, episode_timing,
                                 episode_coarse, episode_dense, scene_index + 1, None,
                                 timing_frame_offset=scene_index * 601)
        if not result["support_gate_pass"]:
            raise ValueError(f"development episode support gate failed: {episode}")
        scales = np.asarray(result["maxima"], dtype=float)
        if scales.shape != (201, 4) or not np.isfinite(scales).all() or not (scales > 0.0).all():
            raise ValueError(f"invalid development scale: {episode}")
        output[scene] = {
            "episode": episode,
            "seed": seed,
            "supported_origins": result["supported_origins"],
            "support_fraction": result["supported_fraction"],
            "development_scales": scales.tolist(),
            "by_tau": result["by_tau"],
            "maximum_independent_sensor_difference": result["maximum_independent_sensor_difference"],
            "maximum_independent_mean_difference": result["maximum_independent_mean_difference"],
            "maximum_independent_dense_difference": result["maximum_independent_dense_difference"],
        }
    return {
        "pass_": True,
        "source_role": "development",
        "episode_count": 5,
        "frame_count": 3005,
        "development_scales_by_scene": {scene: output[scene]["development_scales"] for scene in _SCENES},
        "episodes": output,
        "source_files_sha256": {
            "observations.csv": _sha(Path(observations_path)),
            "canonical_profiles.csv": _sha(Path(profiles_path)),
            "coarse.bin": _sha(Path(export_path) / "coarse.bin"),
            "dense.bin": _sha(Path(export_path) / "dense.bin"),
            "frame_meta.csv": _sha(Path(export_path) / "frame_meta.csv"),
        },
        "model_g_m_s_5_2": 0.005,
        "model_H_s": 0,
        "source_runtime_registered": False,
        "real_safety_probability": False,
    }
