"""Independent SciPy replay of the frozen development-only process-noise grid."""
from functools import lru_cache
from pathlib import Path
import argparse
import csv
import hashlib
import importlib.util
import json
import lzma
import math
import numpy as np
from scipy.linalg import expm

parser = argparse.ArgumentParser()
parser.add_argument("--inputs", type=Path, required=True)
parser.add_argument("--manifest", type=Path, required=True)
parser.add_argument("--run", type=Path, required=True)
parser.add_argument("--output", type=Path, required=True)
args = parser.parse_args()
if args.output.exists():
    raise SystemExit("refuse existing independent output")

def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()

manifest = json.loads(args.manifest.read_text())
for member in manifest["rows"]:
    path = args.inputs / member["name"]
    if not path.is_file() or path.stat().st_size != member["bytes"] or sha(path) != member["sha256"]:
        raise SystemExit(f"input member identity mismatch: {member['name']}")
proof_path = args.inputs / "source_proof.json"
proof = json.loads(proof_path.read_text())
if sha(proof_path) != "c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5" or proof["source_role"] != "development":
    raise SystemExit("development source proof mismatch")
module = Path(__file__).resolve().parents[1] / "synthetic_joint_uncertainty_offline/qualify_joint_uncertainty.py"
spec = importlib.util.spec_from_file_location("independent_development_evaluator", module)
evaluator = importlib.util.module_from_spec(spec)
spec.loader.exec_module(evaluator)
profiles = {row["episode"]: row for row in csv.DictReader((args.inputs / "episodes.csv").open())}
if len(profiles) != 5 or any(row["split"] != "development" for row in profiles.values()):
    raise SystemExit("only the five development episodes are permitted")
observations = {(row["episode"], int(row["tick"])): row for row in csv.DictReader((args.inputs / "observations.csv").open())}
if len(observations) != 3005:
    raise SystemExit("incomplete development observations")
base = dict(evaluator.prediction_groups(args.inputs / "original_predictions.csv"))

@lru_cache(maxsize=None)
def transition(dt, amplitude):
    if not math.isfinite(dt) or dt < 0 or dt > 2:
        raise ValueError("development replay interval outside model domain")
    a = np.zeros((3, 3)); a[0, 1] = a[1, 2] = 1.0; a[2, 2] = -1.0 / .25
    block = np.zeros((6, 6)); block[:3, :3] = a; block[3:, 3:] = -a.T
    block[2, 5] = amplitude * amplitude
    e = expm(block * dt); f = e[:3, :3]; q = e[:3, 3:] @ f.T
    return f, (q + q.T) / 2

def read_predictions(path):
    groups = {}; digest = hashlib.sha256(); size = 0
    with lzma.open(path, "rb") as stream:
        header = next(stream); digest.update(header); size += len(header)
        if len(header.split(b",")) != 31: raise ValueError("CSV schema mismatch")
        for line in stream:
            digest.update(line); size += len(line)
            parts = line.decode().rstrip("\n").split(",")
            if len(parts) != 31 or parts[1] != "development": raise ValueError("row schema/split mismatch")
            groups.setdefault(parts[0], []).append([float(value) for value in parts[3:]])
    return {key: np.asarray(rows) for key, rows in groups.items()}, digest.hexdigest(), size

def summarize(values):
    values = np.asarray(values)
    return {"count": int(values.shape[0]), "mean": np.mean(values, axis=0).tolist(),
        "rmse": np.sqrt(np.mean(values * values, axis=0)).tolist(),
        "p95": np.quantile(values, .95, axis=0).tolist(), "p99": np.quantile(values, .99, axis=0).tolist(),
        "maximum": np.max(values, axis=0).tolist()}

def cost(values):
    ms = np.asarray(values) * 1000.0
    return {"count": int(len(ms)), "mean_ms": float(ms.mean()), "p95_ms": float(np.quantile(ms, .95)),
        "p99_ms": float(np.quantile(ms, .99)), "max_ms": float(ms.max()), "deadline_ms": 50,
        "miss50": int((ms > 50).sum())}

parent_root = Path("build/contact_singer_translation_model_20261016")
parent = {}
for role in ["primary", "reproduced"]:
    folder = parent_root / role / "1"
    values, digest, size = read_predictions(folder / "predictions.csv.xz")
    result = json.loads((folder / "result.json").read_text())
    if digest != result["uncompressed_sha256"] or size != result["uncompressed_bytes"]:
        raise SystemExit("frozen g=.02 parent output digest mismatch")
    parent[role] = values

candidate_metrics = {}; timing = {}; maxima = {}; differences = {}; rows_checked = 0
errors_path = args.output.with_suffix(".errors.csv.xz")
with lzma.open(errors_path, "wt", preset=3) as errors_stream:
    writer = csv.writer(errors_stream, lineterminator="\n")
    writer.writerow(["g", "episode", "tick", "tau", "supported", "position_m", "velocity_mps", "orientation_rad", "angular_velocity_radps"])

    def evaluate(label, episode, values):
        result = evaluator.evaluate_episode(profiles[episode], values, 601)
        by_tau = []
        for index in range(21):
            at = result["indices"] == index
            by_tau.append({"tau_s": index * .05,
                "supported": summarize(result["errors"][at & result["selected_points"]]),
                "all_valid": summarize(result["errors"][at])})
        for row, keep, error in zip(result["valid_numbers"], result["selected_points"], result["errors"]):
            writer.writerow([label, episode, int(row[1]), row[7], int(keep), *error])
        candidate_metrics.setdefault(label, {})[episode] = {
            "supported_origins": int(result["supported"].sum()),
            "invalid_origins": int((result["origin"][:, 3] == 0).sum()), "by_tau": by_tau}
        return result

    for episode, values in base.items():
        evaluate("original_baseline", episode, values)

    amplitudes = [.005, .01, .02, .04]
    for candidate_index, amplitude in enumerate(amplitudes):
        label = f"g_{amplitude:.3f}"
        case = args.run / "primary" / label
        values, digest, size = read_predictions(case / "predictions.csv.xz")
        run_result = json.loads((case / "result.json").read_text())
        if run_result["exit_code"] != 0 or digest != run_result["uncompressed_sha256"] or size != run_result["uncompressed_bytes"]:
            raise SystemExit(f"candidate payload identity mismatch: {label}")
        if values.keys() != base.keys() or values.keys() != profiles.keys():
            raise SystemExit(f"candidate episode set mismatch: {label}")
        if candidate_index == 2:
            for role in ["primary", "reproduced"]:
                for episode in values:
                    if not np.array_equal(values[episode], parent[role][episode]):
                        raise SystemExit("g=.02 is not byte-value identical to the frozen model")

        trace = list(csv.DictReader((case / "filter_trace.csv").open()))
        if len(trace) != 3005:
            raise SystemExit(f"candidate trace frame count mismatch: {label}")
        max_state = max_cov = max_forecast = 0.0; stage_times = [[], [], [], []]
        for scene, (episode, profile) in enumerate(profiles.items()):
            original = base[episode]; candidate = values[episode]
            if original.shape != candidate.shape or not np.array_equal(original[:, :9], candidate[:, :9]) or not np.array_equal(original[:, 18:], candidate[:, 18:]):
                raise SystemExit(f"source/status/angle channel changed: {label}/{episode}")
            state = np.zeros((3, 3)); covariance = np.zeros((3, 3, 3)); anchor = 0.0; initialized = False
            episode_trace = [row for row in trace if int(row["scene"]) == scene]
            if len(episode_trace) != 601: raise SystemExit("trace scene frame count mismatch")
            starts = np.r_[0, np.flatnonzero(np.diff(original[:, 1])) + 1]
            ends = np.r_[starts[1:], len(original)]
            for tick, (start, end, row) in enumerate(zip(starts, ends, episode_trace)):
                raw = observations[(episode, tick)]; now = 1000.0 + tick * .05
                status = int(original[start, 4])
                if int(row["tick"]) != tick or float(row["time"]) != now or int(row["status"]) != status:
                    raise SystemExit("original tick/time/status changed")
                z = np.array([float(raw[f"rel_p{k}"]) + float(raw[f"uav_p{k}"]) for k in "xyz"])
                if status in (0, 2):
                    if raw["available"] != "1": raise SystemExit("accepted status lacks observation")
                    state[:] = 0.0; state[:, 0] = z; covariance[:] = np.diag([.04, 1.0, 1.0]); anchor = now; initialized = True
                elif status == 1:
                    if raw["available"] != "1" or not initialized or now <= anchor:
                        raise SystemExit("UPDATED observation identity/clock failure")
                    f, q = transition(now - anchor, amplitude)
                    for axis in range(3):
                        x = f @ state[axis]; p = f @ covariance[axis] @ f.T + q
                        r = (.015 if axis == 2 else .01) ** 2
                        k = p[:, 0] / (p[0, 0] + r); state[axis] = x + k * (z[axis] - x[0])
                        c = np.eye(3) - np.outer(k, [1.0, 0.0, 0.0])
                        covariance[axis] = c @ p @ c.T + r * np.outer(k, k)
                        covariance[axis] = .5 * (covariance[axis] + covariance[axis].T)
                    anchor = now
                if float(row["anchor"]) != anchor or bool(int(row["initialized"])) != initialized:
                    raise SystemExit("filter anchor/initialization trace mismatch")
                reported_state = np.array([[float(row[name + str(axis)]) for name in ["p", "v", "a"]] for axis in range(3)])
                reported_cov = np.array([[[float(row[f"P{axis}{i}{j}"]) for j in range(3)] for i in range(3)] for axis in range(3)])
                max_state = max(max_state, float(np.abs(reported_state - state).max()))
                max_cov = max(max_cov, float(np.abs(reported_cov - covariance).max()))
                if np.linalg.eigvalsh(reported_cov).min() < -1e-10: raise SystemExit("non-PSD reported covariance")
                if original[start, 3] == 1:
                    for point in candidate[start:end]:
                        f, _ = transition((now + point[7]) - anchor, amplitude)
                        predicted = np.array([f @ axis for axis in state]).T
                        max_forecast = max(max_forecast, float(np.abs(predicted.flatten() - point[9:18]).max()))
                elif not np.array_equal(candidate[start:end], original[start:end]):
                    raise SystemExit("invalid source row was changed")
                row_times = [float(row[k]) for k in ["original_estimator_s", "frozen_reference_s", "candidate_s", "through_output_s"]]
                if any(not math.isfinite(v) or v < 0.0 for v in row_times): raise SystemExit("invalid stage timing")
                stage_times[0].append(row_times[0]); stage_times[1].append(row_times[1]); stage_times[2].append(row_times[2]); stage_times[3].append(row_times[3])
                rows_checked += end - start
            if max_state > 2e-9 or max_cov > 2e-9 or max_forecast > 2e-9:
                raise SystemExit(f"independent numeric mismatch: {label}")
            differences.setdefault(label, {})[episode] = {"state": max_state, "covariance": max_cov, "forecast": max_forecast}
            candidate_result = evaluate(label, episode, candidate)
            original_result = evaluator.evaluate_episode(profile, original, 601)
            if not np.array_equal(candidate_result["supported"], original_result["supported"]) or not np.array_equal(candidate_result["errors"][:, 2:], original_result["errors"][:, 2:]):
                raise SystemExit("support or attitude output changed")
        timing[label] = {key: cost(values) for key, values in zip(
            ["original_estimator", "frozen_reference_model", "candidate_model", "through_output"], stage_times)}

for label, episode_metrics in candidate_metrics.items():
    maxima[label] = np.max([[episode_metrics[episode]["by_tau"][i]["supported"]["maximum"] for i in [1, 20]]
        for episode in episode_metrics], axis=0).tolist()
baseline_max = np.asarray(maxima["g_0.020"])
decisions = []
for index, amplitude in enumerate([.005, .01, .02, .04]):
    values = np.asarray(maxima[f"g_{amplitude:.3f}"])
    accepted = bool(np.all(values[:, :2] <= baseline_max[:, :2]) and values[0, 0] < baseline_max[0, 0])
    ratios = values[:, :2] / baseline_max[:, :2]
    ratio = float(np.max(ratios))
    decisions.append({"candidate_index": index, "g_m_s_5_2": amplitude, "accepted": accepted,
        "decision": "DEVELOPMENT_ACCEPTED_FOR_NEW_CALIBRATION_ONLY" if accepted else "DEVELOPMENT_REJECTED",
        "failed_components": [{"tau_s": [.05, 1.0][i], "channel": ["position_m", "velocity_mps"][j],
            "candidate": float(values[i, j]), "baseline": float(baseline_max[i, j])}
            for i in range(2) for j in range(2) if values[i, j] > baseline_max[i, j]],
        "strict_position_improvement_at_50ms": bool(values[0, 0] < baseline_max[0, 0]),
        "maximum_channel_ratio": ratio,
        "order_key": [ratio, float(values[0, 0]), float(values[1, 0]), index]})
selected = next((x["candidate_index"] for x in sorted([d for d in decisions if d["accepted"]], key=lambda d: d["order_key"])), None)
result = {"pass_": True, "independent_mathematical_replay_pass": True, "complete_rows_checked": int(rows_checked),
    "episodes": 5, "frames_per_candidate": 3005, "maximum_differences": differences,
    "supported_maxima_tau_05_and_1": maxima, "model_decisions": decisions, "selected_candidate_index": selected,
    "decision": "MEAN_MODEL_SELECTED_FOR_NEW_CALIBRATION_ONLY" if selected is not None else "ALL_PROCESS_NOISE_CANDIDATES_REJECTED",
    "metrics": candidate_metrics, "timing": timing, "all_original_status_support_preserved": True,
    "orientation_angular_outputs_exact": True, "g_020_matches_both_frozen_builds": True,
    "model_H_s": 0, "new_calibration_or_test_started": False, "runtime_or_control_output": False,
    "landing_success": None, "GOAL": "ACTIVE", "errors_path": str(errors_path.resolve()),
    "errors_sha256": sha(errors_path), "reader_sha256": sha(__file__), "evaluator_sha256": sha(module)}
args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
print(json.dumps({k: v for k, v in result.items() if k not in ["metrics", "timing"]}), flush=True)
