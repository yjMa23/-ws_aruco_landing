#!/usr/bin/env python3
"""Prospective episode joint/grid conformal qualification, simulation domain only."""
import argparse
import csv
import gzip
import hashlib
import json
import math
import subprocess
from fractions import Fraction
from pathlib import Path

import numpy as np

SCENES = ("static", "constant", "heave", "rollpitch", "combined")
CHANNELS = ("position_m", "velocity_mps", "orientation_rad", "angular_velocity_radps")
ALPHA = Fraction(1, 100)


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(4*1024*1024), b""):
            h.update(block)
    return h.hexdigest()


def save(path, value):
    with Path(path).open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def run(command):
    result = subprocess.run([str(v) for v in command], text=True, capture_output=True)
    assert result.returncode == 0, (command, result.returncode, result.stderr)
    return {"command": [str(v) for v in command], "exit_code": result.returncode,
            "stdout": result.stdout, "stderr": result.stderr}


def conformal_quantile(scores, alpha=ALPHA):
    values = np.asarray(scores, dtype=float)
    assert len(values) and np.isfinite(values).all() and np.all(values >= 0)
    alpha = Fraction(alpha)
    assert 0 < alpha < 1
    fraction = (len(values)+1)*(1-alpha)
    rank = (fraction.numerator+fraction.denominator-1)//fraction.denominator
    assert rank <= len(values), "no finite conformal quantile at requested level"
    return float(np.sort(values)[rank-1]), int(rank)


def profile_truth(profile, time):
    """Independent vectorized analytic world, never uses tested model or estimator."""
    scene = profile["scene"]
    p, v, w = np.zeros((len(time), 3)), np.zeros((len(time), 3)), np.zeros((len(time), 3))
    if scene in ("constant", "combined"):
        velocity = np.array([float(profile[k]) for k in ("vx", "vy", "vz")])
        p += time[:, None]*velocity; v += velocity
    if scene in ("heave", "combined"):
        a, f, phase = [float(profile[k]) for k in ("heave_amp", "heave_freq", "heave_phase")]
        p[:, 2] += a*np.sin(f*time+phase); v[:, 2] += a*f*np.cos(f*time+phase)
    roll = pitch = roll_rate = pitch_rate = np.zeros(len(time))
    if scene in ("rollpitch", "combined"):
        a, f, phase = [float(profile[k]) for k in ("roll_amp", "roll_freq", "roll_phase")]
        roll, roll_rate = a*np.sin(f*time+phase), a*f*np.cos(f*time+phase)
        a, f, phase = [float(profile[k]) for k in ("pitch_amp", "pitch_freq", "pitch_phase")]
        pitch, pitch_rate = a*np.sin(f*time+phase), a*f*np.cos(f*time+phase)
    sr, cr = np.sin(roll/2), np.cos(roll/2)
    sp, cp = np.sin(pitch/2), np.cos(pitch/2)
    q = np.column_stack((-sr*cp, cr*cp, -sr*sp, cr*sp))
    w[:, 0], w[:, 1], w[:, 2] = roll_rate, -np.cos(roll)*pitch_rate, -np.sin(roll)*pitch_rate
    return p, v, q, w


def prediction_groups(path):
    """Keep one episode in memory; full CSV remains immutable on disk."""
    with Path(path).open() as stream:
        header = next(stream).strip().split(",")
        assert len(header) == 31 and header[5] == "origin_time_s" and header[12] == "px"
        episode, rows = None, []
        for line in stream:
            parts = line.strip().split(",")
            assert len(parts) == 31
            if episode is not None and parts[0] != episode:
                yield episode, np.fromstring(",".join(rows), sep=",").reshape(-1, 28)
                rows = []
            episode = parts[0]; rows.append(",".join(parts[3:]))
        if rows:
            yield episode, np.fromstring(",".join(rows), sep=",").reshape(-1, 28)


def evaluate_episode(profile, numbers, ticks):
    assert np.isfinite(numbers).all()
    starts = np.r_[0, np.flatnonzero(np.diff(numbers[:, 1]))+1]
    ends = np.r_[starts[1:], len(numbers)]
    origin = numbers[starts]
    assert len(origin) == ticks and np.array_equal(origin[:, 1], np.arange(ticks))
    assert np.max(np.abs(origin[:, 2]-(1000+origin[:, 1]*.05))) <= 1e-12
    assert np.all(numbers[:, 0] == int(profile["seed"]))
    counter = 0; supported = np.zeros(len(origin), dtype=bool); counts = []
    for i, row in enumerate(origin):
        status = int(row[4])
        if status in (0, 2): counter = 1
        elif status == 1: counter += 1
        elif status >= 3: counter = 0
        supported[i] = bool(row[3] == 1 and status == 1 and row[5] <= 1e-9 and counter >= 20)
        counts.append(counter)
    for start, end, row in zip(starts, ends, origin):
        if row[3] == 0:
            assert end-start == 1 and row[7] == -1
        else:
            assert end-start == 21 and np.max(np.abs(numbers[start:end, 7]-np.arange(21)*.05)) <= 1e-12
    valid = numbers[:, 3] == 1
    selected = np.repeat(supported, ends-starts)[valid]
    n = numbers[valid]; time = n[:, 2]-1000+n[:, 7]
    p, v, q, omega = profile_truth(profile, time)
    pred_q = n[:, 18:22]
    assert np.max(np.abs(np.linalg.norm(pred_q, axis=1)-1)) <= 1e-12
    scalar = pred_q[:, 0]*q[:, 0]+np.sum(pred_q[:, 1:]*q[:, 1:], axis=1)
    rotation_vector = pred_q[:, 0:1]*q[:, 1:]-q[:, 0:1]*pred_q[:, 1:]-np.cross(pred_q[:, 1:], q[:, 1:])
    errors = np.column_stack((np.linalg.norm(n[:, 9:12]-p, axis=1),
        np.linalg.norm(n[:, 12:15]-v, axis=1),
        2*np.arctan2(np.linalg.norm(rotation_vector, axis=1), np.abs(scalar)),
        np.linalg.norm(n[:, 22:25]-omega, axis=1)))
    assert np.isfinite(errors).all()
    indices = np.rint(n[:, 7]/.05).astype(int)
    maxima = np.vstack([np.max(errors[selected & (indices == j)], axis=0) for j in range(21)])
    return {"origin": origin, "counts": counts, "supported": supported, "valid_numbers": n,
            "selected_points": selected, "errors": errors, "indices": indices, "maxima": maxima}


def development(args):
    args.dataset.mkdir()
    commands = []
    profiles = {r["episode"]: r for r in csv.DictReader((args.development/"episodes.csv").open()) if r["split"] == "development"}
    assert len(profiles) == 40
    observations = args.dataset/"development_observations.csv"
    with (args.development/"observations.csv").open() as stream, observations.open("x", newline="") as out:
        reader = csv.DictReader(stream); writer = csv.DictWriter(out, reader.fieldnames, lineterminator="\n"); writer.writeheader()
        for row in reader:
            if row["split"] == "development": writer.writerow(row)
    rows, scales = [], {}
    for config_id in range(4):
        path = args.dataset/f"development_config_{config_id}.csv"
        commands.append(run([args.binary, "replay-inertial-config", observations, path, config_id]))
        scale = {scene: np.zeros((21, 4)) for scene in SCENES}
        supported_count = invalid_count = 0
        for episode, numbers in prediction_groups(path):
            value = evaluate_episode(profiles[episode], numbers, 301)
            scale[profiles[episode]["scene"]] = np.maximum(scale[profiles[episode]["scene"]], value["maxima"])
            supported_count += int(np.sum(value["supported"])); invalid_count += int(np.sum(value["origin"][:, 3] == 0))
        global_scale = np.max(list(scale.values()), axis=0)
        rows.append({"config_id": config_id, "max_position_tau_05_m": float(global_scale[1, 0]),
            "max_velocity_tau_05_mps": float(global_scale[1, 1]), "supported_origins": supported_count,
            "invalid_origins_retained": invalid_count, "global_development_max": global_scale.tolist(),
            "prediction_sha256": sha(path)})
        assert all(np.all(v > 0) for v in scale.values())
        scales[config_id] = scale
    winner = min(rows, key=lambda r: (r["max_position_tau_05_m"], r["max_velocity_tau_05_mps"], r["config_id"]))
    result = {"schema": "simulation_joint_development_freeze_v1", "selection": winner,
        "rule": "lexicographic min development supported tau.05 max position, max velocity, config id",
        "supported_rule": "valid/current Updated/age<=1e-9/20 accepted since initialization or rejection",
        "scales": {k: v.tolist() for k,v in scales[winner["config_id"]].items()}, "candidates": rows,
        "observation_subset_sha256": sha(observations), "original_observation_sha256": sha(args.development/"observations.csv"),
        "old_failed_test_used": False, "new_calibration_test_generated": False, "commands": commands,
        "alpha": .01, "calibration_per_scene": 99, "test_per_scene": 100, "prospective_duration_s": 30,
        "minimum_supported_fraction": .50, "empirical_test_joint_coverage_gate": .95,
        "terminal_foot_gap_original_m": [0., .010], "runtime_qualified": False, "real_H_s": 0}
    result["estimator_parameters_overrides"] = {} if winner["config_id"] == 0 else {
        "measurement_horizontal_std_m":.01, "measurement_vertical_std_m":.015,
        "measurement_orientation_std_rad":.003, "linear_jerk_std_mps3":.02,
        "angular_jerk_std_radps3":.02, "kinematic_fit_window_s":{1:1.,2:1.5,3:.20}[winner["config_id"]]}
    save(args.output, result)
    print(json.dumps({"selected": winner["config_id"], "tau_05_position_max_m": winner["max_position_tau_05_m"], "output": str(args.output)}))


def freeze_artifact(freeze, scores, config_sha, source_sha):
    bounds = {}; q = {}
    for scene in SCENES:
        assert len(scores[scene]) == 99
        q[scene], rank = conformal_quantile(scores[scene]); assert rank == 99
        bounds[scene] = np.asarray(freeze["scales"][scene])*q[scene]
    global_bounds = np.max(list(bounds.values()), axis=0)
    return {"schema": "simulation_joint_trajectory_conformal_v1", "scope": "SIMULATION_STATISTICAL_EPISODE_GRID",
        "joint_scope": "EPISODE_SUPPORTED_ORIGIN_GRID_ALL_FOUR_CHANNELS", "alpha": .01,
        "nominal_coverage_lower_bound_under_exchangeability": .99, "calibration_per_scene": 99, "rank": 99,
        "estimator_config_id": freeze["selection"]["config_id"], "supported_rule": freeze["supported_rule"],
        "estimator_parameters_overrides":freeze["estimator_parameters_overrides"],
        "prediction_frame": "LOCAL_NED_VIRTUAL_INERTIAL_ORIGIN", "odometry_assumption": "exact image-time body position",
        "source_config_sha256": config_sha, "development_freeze_sha256": source_sha,
        "scenes": list(SCENES), "q": q, "scene_bounds": {k:v.tolist() for k,v in bounds.items()},
        "global_bounds": [{"tau_s": .05*j, **dict(zip(CHANNELS, row.tolist()))} for j,row in enumerate(global_bounds)],
        "sim_trusted_horizon_candidate_s": 1., "real_H_s": 0, "runtime_qualified": False,
        "continuous_time_qualified": False, "execution_residual_qualified": False,
        "calibration_scores": scores}


def prospective(args):
    freeze = json.loads(args.freeze.read_text()); freeze_sha = sha(args.freeze)
    assert freeze["new_calibration_test_generated"] is False
    args.dataset.mkdir()
    source = args.dataset/"source"
    commands = [run([args.binary, "generate-prospective", source])]
    config = json.loads((source/"config.json").read_text())
    assert config["duration_s"] == 30 and config["calibration_episodes_per_scene"] == 99 and config["test_episodes_per_scene"] == 100
    profiles = {r["episode"]:r for r in csv.DictReader((source/"episodes.csv").open())}
    assert len(profiles) == 995 and len({p["seed"] for p in profiles.values()}) == 995
    prediction = source/"predictions.csv"
    commands.append(run([args.binary, "replay-inertial-config", source/"observations.csv", prediction, freeze["selection"]["config_id"]]))
    scores = {s:[] for s in SCENES}; test = {s:[] for s in SCENES}; maxima = {s:[] for s in SCENES}
    artifact = None; frozen_artifact_sha = None; origins = residual_rows = invalid = rejected = 0
    episodes = []
    with gzip.open(source/"residual_samples.csv.gz", "xt", newline="") as stream, (source/"origin_gate.csv").open("x", newline="") as gate:
        writer = csv.writer(stream, lineterminator="\n"); gate_writer = csv.writer(gate, lineterminator="\n")
        writer.writerow(["episode", "split", "scene", "seed", "tick", "origin_time_s", "tau_s", "supported_origin"]+list(CHANNELS))
        gate_writer.writerow(["episode", "split", "scene", "seed", "tick", "origin_time_s", "valid", "update_status", "accepted_since_initialization", "supported_origin"])
        for episode, numbers in prediction_groups(prediction):
            profile = profiles[episode]; scene, split = profile["scene"], profile["split"]
            if split == "test" and artifact is None:
                artifact = freeze_artifact(freeze, scores, sha(source/"config.json"), freeze_sha)
                save(source/"calibration_artifact.json", artifact); frozen_artifact_sha = sha(source/"calibration_artifact.json")
            value = evaluate_episode(profile, numbers, 601)
            support_fraction = float(np.mean(value["supported"]))
            origins += 601; invalid += int(np.sum(value["origin"][:, 3] == 0)); rejected += int(np.sum(~value["supported"]))
            normalized_max = float(np.max(value["maxima"]/np.asarray(freeze["scales"][scene])))
            episodes.append({"episode": episode, "split": split, "scene": scene, "score": normalized_max,
                "supported_fraction": support_fraction, "maxima": value["maxima"].tolist(), "invalid_origins": int(np.sum(value["origin"][:, 3] == 0))})
            if split == "calibration": scores[scene].append(normalized_max)
            elif split == "test":
                assert artifact is not None
                global_bounds = np.array([[r[k] for k in CHANNELS] for r in artifact["global_bounds"]])
                violations = value["maxima"] > global_bounds
                test[scene].append({"episode": episode, "joint_inside": bool(not np.any(violations)),
                    "violating_horizon_channels": int(np.sum(violations)), "supported_fraction": support_fraction})
                maxima[scene].append(value["maxima"])
            else: raise AssertionError("unexpected split")
            prefix = [episode, split, scene, profile["seed"]]
            for row, count, supported in zip(value["origin"], value["counts"], value["supported"]):
                gate_writer.writerow(prefix+[int(row[1]), row[2], int(row[3]), int(row[4]), count, int(supported)])
            for row, supported, errors in zip(value["valid_numbers"], value["selected_points"], value["errors"]):
                writer.writerow(prefix+[int(row[1]), row[2], row[7], int(supported)]+errors.tolist()); residual_rows += 1
    assert origins == 597995 and sha(args.freeze) == freeze_sha and sha(source/"calibration_artifact.json") == frozen_artifact_sha
    joint_coverage = {scene:sum(v["joint_inside"] for v in test[scene])/100 for scene in SCENES}
    minimum_fraction = min(v["supported_fraction"] for v in episodes)
    coverage_pass = min(joint_coverage.values()) >= .95 and minimum_fraction >= .50
    report = []
    for scene in SCENES:
        values = np.stack(maxima[scene]); assert values.shape == (100, 21, 4)
        for j in range(21):
            for c, channel in enumerate(CHANNELS):
                v = values[:,j,c]; width = artifact["global_bounds"][j][channel]
                report.append({"scene": scene, "tau_s": .05*j, "channel": channel, "bound": width,
                    "test_episode_coverage": float(np.mean(v <= width)), "violations": int(np.sum(v > width)),
                    "p50":float(np.quantile(v,.5)), "p90":float(np.quantile(v,.9)), "p95":float(np.quantile(v,.95)),
                    "p99":float(np.quantile(v,.99)), "max":float(np.max(v)), "worst_episode":test[scene][int(np.argmax(v))]["episode"]})
    save(source/"episode_scores.json", episodes)
    save(source/"test_coverage.json", {"joint_coverage_by_scene":joint_coverage, "episodes":test, "horizon_channels":report,
        "test_does_not_modify_artifact": True, "calibration_artifact_sha256":frozen_artifact_sha})
    certificate = {"schema":"simulation_joint_trajectory_qualification_v1", "pass":coverage_pass,
        "scope":"SIMULATION_STATISTICAL_EPISODE_GRID", "sim_trusted_horizon_s":1. if coverage_pass else 0.,
        "real_H_s":0, "runtime_qualified":False, "continuous_time_qualified":False, "execution_residual_qualified":False,
        "calibration_artifact_sha256":frozen_artifact_sha, "source_config_sha256":sha(source/"config.json"),
        "development_freeze_sha256":freeze_sha, "joint_coverage_by_scene":joint_coverage,
        "minimum_supported_fraction":minimum_fraction, "target_empirical_joint_coverage":.95}
    save(source/"qualification.json",certificate)
    result = {"pass":coverage_pass, "origin_rows":origins, "episodes":995, "residual_rows":residual_rows,
        "invalid_origins_retained":invalid, "unsupported_origins_retained":rejected, "certificate":certificate,
        "commands":commands, "sha256":{p.name:sha(p) for p in source.iterdir() if p.is_file()}}
    save(args.output,result); print(json.dumps(certificate))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode",choices=("development","prospective"),required=True)
    parser.add_argument("--binary",type=Path,required=True)
    parser.add_argument("--development",type=Path)
    parser.add_argument("--freeze",type=Path)
    parser.add_argument("--dataset",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    if args.mode=="development": assert args.development is not None; development(args)
    else: assert args.freeze is not None; prospective(args)


if __name__=="__main__": main()
