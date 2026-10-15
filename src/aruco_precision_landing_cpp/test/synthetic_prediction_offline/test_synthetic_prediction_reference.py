#!/usr/bin/env python3
"""Independent simulation-only residual/split evaluation; never qualifies runtime."""
import argparse
import csv
import hashlib
import json
import math
import subprocess
from collections import defaultdict
from pathlib import Path

import numpy as np

CHANNELS = ("position_m", "velocity_mps", "orientation_rad", "angular_velocity_radps")


def sha(path):
    value = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


def run(command, expected=0):
    result = subprocess.run([str(v) for v in command], text=True, capture_output=True)
    assert result.returncode == expected, (command, result.returncode, result.stderr)
    return {"command": [str(v) for v in command], "exit_code": result.returncode,
            "stdout": result.stdout, "stderr": result.stderr}


def qm(a, b):
    w, x, y, z = a
    v, i, j, k = b
    return np.array([w*v-x*i-y*j-z*k, w*i+x*v+y*k-z*j,
                     w*j-x*k+y*v+z*i, w*k+x*j-y*i+z*v])


def exp(v):
    angle = np.linalg.norm(v)
    return np.r_[1., v*.5] if angle < 1e-12 else np.r_[math.cos(angle/2), v*math.sin(angle/2)/angle]


def rotation_error(a, b):
    q = qm(a*np.array([1., -1., -1., -1.]), b)
    return 2*math.atan2(np.linalg.norm(q[1:]), abs(q[0]))


def truth(profile, t):
    """Rebuild analytic sensor world independently, with spatial NED twist."""
    scene = profile["scene"]
    p = np.zeros(3)
    v = np.zeros(3)
    if scene in ("constant", "combined"):
        v = np.array([float(profile[k]) for k in ("vx", "vy", "vz")])
        p += t*v
    if scene in ("heave", "combined"):
        a, f, phase = [float(profile[k]) for k in ("heave_amp", "heave_freq", "heave_phase")]
        p[2] += a*math.sin(f*t+phase)
        v[2] += a*f*math.cos(f*t+phase)
    r = s = rd = sd = 0.
    if scene in ("rollpitch", "combined"):
        a, f, phase = [float(profile[k]) for k in ("roll_amp", "roll_freq", "roll_phase")]
        r, rd = a*math.sin(f*t+phase), a*f*math.cos(f*t+phase)
        a, f, phase = [float(profile[k]) for k in ("pitch_amp", "pitch_freq", "pitch_phase")]
        s, sd = a*math.sin(f*t+phase), a*f*math.cos(f*t+phase)
    q = qm(qm([0., 1., 0., 0.], [math.cos(r/2), math.sin(r/2), 0., 0.]),
           [math.cos(s/2), 0., math.sin(s/2), 0.])
    return p, v, q, np.array([rd, -math.cos(r)*sd, -math.sin(r)*sd])


def vec(row, names):
    return np.array([float(row[k]) for k in names])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    assert not args.output.exists(), "new independent output required"
    commands = []
    if not args.dataset.exists():
        commands.append(run([args.binary, "generate", args.dataset]))
    obs_path, prediction_path = args.dataset/"observations.csv", args.dataset/"predictions.csv"
    if not prediction_path.exists():
        commands.append(run([args.binary, "replay", obs_path, prediction_path]))
    config = json.loads((args.dataset/"config.json").read_text())
    assert config["runtime_qualified"] is False and config["real_H_s"] == 0
    profiles = {r["episode"]: r for r in csv.DictReader((args.dataset/"episodes.csv").open())}
    assert len(profiles) == 120
    observations = {}
    episode_bytes = defaultdict(hashlib.sha256)
    split_seeds = defaultdict(set)
    split_episodes = defaultdict(set)
    max_noise = np.zeros(4)
    sensor_rows = []
    for row in csv.DictReader(obs_path.open()):
        episode, tick = row["episode"], int(row["tick"])
        profile = profiles[episode]
        assert all(row[k] == profile[k] for k in ("split", "scene", "seed"))
        assert tick in range(301) and abs(float(row["time_s"])-(1000+.05*tick)) <= 1e-12
        split_seeds[row["split"]].add(int(row["seed"]))
        split_episodes[row["split"]].add(episode)
        episode_bytes[episode].update(json.dumps(row, sort_keys=True).encode())
        observations[(episode, tick)] = row
        t = .05*tick
        p, _, q, _ = truth(profile, t)
        uav = vec(row, ("uav_px", "uav_py", "uav_pz"))
        assert np.max(np.abs(uav-np.array([.2*t, -.1*t, -5.]))) <= 1e-12
        noise = vec(row, ("rel_px", "rel_py", "rel_pz"))-(p-uav)
        attitude_noise = rotation_error(q, vec(row, ("qw", "qx", "qy", "qz")))
        max_noise[:3] = np.maximum(max_noise[:3], np.abs(noise))
        max_noise[3] = max(max_noise[3], attitude_noise)
        assert np.all(np.abs(noise) <= np.sqrt(3)*np.array([.01, .01, .015])+1e-12)
        assert attitude_noise <= .009+1e-12
        available = ((tick+int(row["seed"]) % 31) % 31 >= 2 and
                     not 120 <= tick <= 128 and not 200 <= tick <= 246)
        assert int(row["available"]) == available
        if episode == next(iter(profiles)):
            sensor_rows.append(row)
    assert len(observations) == 36120
    for a in split_seeds:
        assert len(split_seeds[a]) == len(split_episodes[a]) == 40
        for b in split_seeds:
            if a != b:
                assert not split_seeds[a] & split_seeds[b]
                assert not split_episodes[a] & split_episodes[b]
    raw_hashes = {k: v.hexdigest() for k, v in episode_bytes.items()}
    assert len(set(raw_hashes.values())) == 120
    twist_error = 0.
    for profile in profiles.values():
        for t in (0., 1.3, 7.1, 15.):
            _, _, q, omega = truth(profile, t)
            left, right = truth(profile, t-1e-5)[2], truth(profile, t+1e-5)[2]
            derivative = (right-left)/2e-5
            reconstructed = 2*qm(derivative, q*np.array([1., -1., -1., -1.]))[1:]
            twist_error = max(twist_error, float(np.max(np.abs(reconstructed-omega))))
    assert twist_error <= 1e-10

    # Re-run from only the observation file, never from world/profile parameters.
    replay_path = args.dataset/"independent_input_replay.csv"
    commands.append(run([args.binary, "replay", obs_path, replay_path]))
    assert sha(replay_path) == sha(prediction_path)
    cutoff = 160
    for mode in ("causal_original", "causal_future_changed"):
        path = args.dataset/(mode+".csv")
        with path.open("x", newline="") as stream:
            writer = csv.DictWriter(stream, list(sensor_rows[0]), lineterminator="\n")
            writer.writeheader()
            for original in sensor_rows:
                row = dict(original)
                if mode.endswith("changed") and int(row["tick"]) > cutoff:
                    row["rel_px"] = str(float(row["rel_px"])+.2)
                writer.writerow(row)
        commands.append(run([args.binary, "replay", path, args.dataset/(mode+"_prediction.csv")]))
    causal = []
    for mode in ("causal_original", "causal_future_changed"):
        rows = list(csv.DictReader((args.dataset/(mode+"_prediction.csv")).open()))
        causal.append(([r for r in rows if int(r["tick"]) <= cutoff], rows))
    assert causal[0][0] == causal[1][0] and causal[0][1] != causal[1][1]
    malformed = args.dataset/"malformed.csv"
    lines = obs_path.read_text().splitlines()[:2]
    fields = lines[1].split(","); fields[7] = "nan"
    malformed.write_text(lines[0]+"\n"+",".join(fields)+"\n")
    bad_output = args.dataset/"malformed_prediction.csv"
    commands.append(run([args.binary, "replay", malformed, bad_output], 2))
    assert not bad_output.exists()

    maxima = defaultdict(lambda: np.zeros(4))
    residual_count = invalid_origins = 0
    origin_points = defaultdict(list)
    residual_path = args.dataset/"residual_samples.csv"
    propagation_max = np.zeros(4)
    with residual_path.open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["episode", "split", "scene", "seed", "tick", "origin_time_s", "tau_s", "observation_age_s", "legacy_trusted"]+list(CHANNELS))
        origin, base = None, None
        for row in csv.DictReader(prediction_path.open()):
            episode, tick = row["episode"], int(row["tick"])
            observation = observations[(episode, tick)]
            assert all(row[k] == observation[k] for k in ("split", "scene", "seed"))
            assert float(row["origin_time_s"]) == float(observation["time_s"])
            if row["valid"] == "0":
                assert float(row["tau_s"]) == -1. and row["legacy_trusted"] == "0"
                invalid_origins += 1
                origin_points[(episode, tick)].append(-1)
                continue
            tau = float(row["tau_s"])
            index = round(tau/.05)
            assert 0 <= index <= 20 and abs(tau-index*.05) < 1e-12
            origin_points[(episode, tick)].append(index)
            predicted_p = vec(row, ("px", "py", "pz"))
            predicted_v = vec(row, ("vx", "vy", "vz"))
            predicted_a = vec(row, ("ax", "ay", "az"))
            predicted_q = vec(row, ("qw", "qx", "qy", "qz"))
            predicted_w = vec(row, ("wx", "wy", "wz"))
            alpha = vec(row, ("alphax", "alphay", "alphaz"))
            assert abs(np.linalg.norm(predicted_q)-1.) <= 1e-12
            if origin != (episode, tick):
                origin, base = (episode, tick), (predicted_p, predicted_v, predicted_a, predicted_q, predicted_w, alpha)
                propagated_q = predicted_q
            elif index:
                propagated_q = qm(exp((base[4]+(tau-.025)*alpha)*.05), propagated_q)
                propagated_q /= np.linalg.norm(propagated_q)
            expected_p = base[0]+tau*base[1]+.5*tau*tau*base[2]
            expected_v, expected_w = base[1]+tau*base[2], base[4]+tau*alpha
            propagation_max = np.maximum(propagation_max, [np.max(np.abs(expected_p-predicted_p)),
                np.max(np.abs(expected_v-predicted_v)), rotation_error(propagated_q, predicted_q),
                np.max(np.abs(expected_w-predicted_w))])
            assert np.max(propagation_max) <= 1e-10
            truth_p, truth_v, truth_q, truth_w = truth(profiles[episode], .05*tick+tau)
            uav = vec(observation, ("uav_px", "uav_py", "uav_pz"))
            errors = np.array([np.linalg.norm(predicted_p-(truth_p-uav)), np.linalg.norm(predicted_v-truth_v),
                               rotation_error(predicted_q, truth_q), np.linalg.norm(predicted_w-truth_w)])
            assert np.isfinite(errors).all()
            maxima[(episode, index)] = np.maximum(maxima[(episode, index)], errors)
            writer.writerow([episode, row["split"], row["scene"], row["seed"], tick,
                row["origin_time_s"], tau, row["observation_age_s"], row["legacy_trusted"]]+errors.tolist())
            residual_count += 1
    assert len(origin_points) == 36120
    assert all(v == [-1] or v == list(range(21)) for v in origin_points.values())
    calibration_rows, test_rows = [], []
    for scene in ("static", "constant", "heave", "rollpitch", "combined"):
        calibration = [e for e, p in profiles.items() if p["split"] == "calibration" and p["scene"] == scene]
        for index in range(21):
            # 8 independent episode maxima: frozen maximum, no distribution-free 95% claim.
            bound = np.max([maxima[(e, index)] for e in calibration], axis=0)
            for channel, width in zip(CHANNELS, bound):
                calibration_rows.append({"scene": scene, "horizon_s": .05*index, "channel": channel,
                    "bound": float(width), "calibration_episodes": calibration, "calibration_count": 8})
    artifact = {"schema": "synthetic_episode_maximum_bounds_v1", "scope": "SIMULATION_EMPIRICAL_ONLY",
        "runtime_qualified": False, "real_H_s": 0, "joint_scope": "NOT_QUALIFIED",
        "nominal_coverage_target": .95, "distribution_free_95_percent_qualified": False,
        "reason": "8 independent calibration episodes per scene, empirical maxima; test never tunes bounds",
        "rows": calibration_rows}
    artifact_path = args.dataset/"simulation_calibration_bounds.json"
    artifact_path.write_text(json.dumps(artifact, indent=2)+"\n")
    frozen_sha = sha(artifact_path)
    for bound_row in json.loads(artifact_path.read_text())["rows"]:
        scene, horizon, channel = [bound_row[k] for k in ("scene", "horizon_s", "channel")]
        test = [e for e,p in profiles.items() if p["split"] == "test" and p["scene"] == scene]
        index, channel_index = round(horizon/.05), CHANNELS.index(channel)
        values = np.asarray([maxima[(e, index)][channel_index] for e in test])
        width = bound_row["bound"]
        test_rows.append({"scene": scene, "horizon_s": horizon, "channel": channel,
            "bound": width, "test_episode_coverage": float(np.mean(values <= width)),
            "violations": int(np.sum(values > width)), "count": 8,
            "p50": float(np.quantile(values,.5)), "p90": float(np.quantile(values,.9)),
            "p95": float(np.quantile(values,.95)), "p99": float(np.quantile(values,.99)),
            "max": float(np.max(values)), "worst_episode": test[int(np.argmax(values))]})
    assert sha(artifact_path) == frozen_sha
    report_path = args.dataset/"simulation_test_coverage.json"
    report_path.write_text(json.dumps({"scope": "SIMULATION_EMPIRICAL_ONLY", "rows": test_rows}, indent=2)+"\n")
    result = {"pass": True, "scope": "OBSERVATION_ESTIMATOR_RESIDUAL_SPLIT_ONLY",
        "episodes": 120, "origin_rows": 36120, "prediction_residual_rows": residual_count,
        "invalid_origins_retained": invalid_origins, "observation_replay_sha_identical": True,
        "future_observation_causal_check": True, "malformed_nonfinite_rejected_without_output": True,
        "split_episode_seeds": {k: sorted(v) for k,v in split_seeds.items()},
        "episode_raw_sha256": raw_hashes, "sensor_max_noise": max_noise.tolist(),
        "independent_truth_spatial_twist_max_error": twist_error,
        "independent_prediction_propagation_max_error": propagation_max.tolist(),
        "calibration_uses_only_split": "calibration", "test_uses_frozen_artifact": True,
        "test_bounds_never_tuned": True, "runtime_qualified": False, "real_H_s": 0,
        "legacy_trusted_is_not_calibration": True,
        "sha256": {p.name: sha(p) for p in [obs_path, prediction_path, residual_path, artifact_path, report_path,
            args.dataset/"episodes.csv", args.dataset/"config.json"]}, "commands": commands}
    args.output.write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps({k: result[k] for k in ("pass", "episodes", "origin_rows", "prediction_residual_rows", "invalid_origins_retained", "real_H_s")}))


if __name__ == "__main__":
    main()
