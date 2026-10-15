#!/usr/bin/env python3
"""Read only sealed simulation inputs; export unconsumed observed prediction DTOs."""
import argparse
import csv
import hashlib
import json
import math
import subprocess
import time
from pathlib import Path

ARTIFACT_SHA = "1410b2ac52f2d8411c4e3e3b37f59b8730277c00fabb8df5d5d204df06cdd868"
QUALIFICATION_SHA = "d7b2edd197cc5a4ed1015583522cbd1ea31ff57af4a0e53032d34fe0142308ad"
SCENES = ("static", "constant", "heave", "rollpitch", "combined")
INPUTS = ("observations.csv", "predictions.csv", "origin_gate.csv", "episodes.csv", "config.json",
          "calibration_artifact.json", "qualification.json")
CHANNELS = ("position_m", "velocity_mps", "orientation_rad", "angular_velocity_radps")


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def save(path, value):
    with Path(path).open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def metadata(source, sealed):
    """Fail closed before output: exact sealed artifact, qualification and source identities."""
    result = json.loads(sealed.read_text())
    if not result.get("pass") or "sha256" not in result:
        raise ValueError("unrecognized sealed qualification result")
    identities = {name: sha(source / name) for name in INPUTS}
    if any(identities[name] != result["sha256"].get(name) for name in INPUTS):
        raise ValueError("sealed input SHA mismatch")
    if identities["calibration_artifact.json"] != ARTIFACT_SHA or identities["qualification.json"] != QUALIFICATION_SHA:
        raise ValueError("unknown artifact or qualification")
    artifact = json.loads((source / "calibration_artifact.json").read_text())
    qualification = json.loads((source / "qualification.json").read_text())
    config = json.loads((source / "config.json").read_text())
    if (artifact.get("scope") != "SIMULATION_STATISTICAL_EPISODE_GRID" or
        artifact.get("joint_scope") != "EPISODE_SUPPORTED_ORIGIN_GRID_ALL_FOUR_CHANNELS" or
        qualification.get("scope") != artifact["scope"] or qualification.get("pass") is not True or
        qualification.get("calibration_artifact_sha256") != ARTIFACT_SHA or
        qualification.get("sim_trusted_horizon_s") != 1. or artifact.get("real_H_s") != 0 or
        qualification.get("real_H_s") != 0 or artifact.get("runtime_qualified") is not False or
        qualification.get("runtime_qualified") is not False or artifact.get("continuous_time_qualified") is not False or
        config.get("profile_contract") != "canonical_reference_scenario_fixed_five" or
        config.get("odometry_assumption") != "exact_image_time_body_position"):
        raise ValueError("scope/domain/qualification mismatch")
    if artifact["source_config_sha256"] != identities["config.json"] or artifact["rank"] != 99:
        raise ValueError("configuration/rank mismatch")
    grid = artifact["global_bounds"]
    if len(grid) != 21:
        raise ValueError("incomplete joint grid")
    for j, row in enumerate(grid):
        if abs(row["tau_s"] - .05*j) > 1e-12 or any(not math.isfinite(row[k]) or row[k] < 0 for k in CHANNELS):
            raise ValueError("invalid bounds")
    return identities, artifact, qualification, config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--sealed-result", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    started = time.monotonic()
    identities, artifact, qualification, config = metadata(args.source, args.sealed_result)
    episodes = list(csv.DictReader((args.source / "episodes.csv").open()))
    if len(episodes) != 995 or len({r["seed"] for r in episodes}) != 995:
        raise ValueError("episode identity domain mismatch")
    selected = [min((r for r in episodes if r["split"] == "test" and r["scene"] == scene),
                    key=lambda r: int(r["seed"])) for scene in SCENES]
    chosen = {row["episode"] for row in selected}
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / "selected.csv").open("x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n"); writer.writerow(("episode", "epoch"))
        writer.writerows((r["episode"], j+1) for j,r in enumerate(selected))
    with (args.output / "bounds.csv").open("x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n"); writer.writerow(("tau_s",)+CHANNELS)
        writer.writerows([row["tau_s"]]+[row[k] for k in CHANNELS] for row in artifact["global_bounds"])
    # Extract original lines, preserving byte identity and missing/unsupported observations.
    extracted = {}
    for name in ("observations.csv", "origin_gate.csv"):
        count = 0
        with (args.source / name).open("rb") as source, (args.output / name).open("xb") as target:
            target.write(next(source))
            for line in source:
                if line.split(b",", 1)[0].decode() in chosen:
                    target.write(line); count += 1
        if count != 3005:
            raise ValueError("incomplete fixed selected episode")
        extracted[name] = {"rows":count, "sha256":sha(args.output / name)}
    save(args.output / "metadata.json", {
        "schema":"observed_prediction_simulation_joint_dto_v1",
        "scope":"OFFLINE_SIMULATION_JOINT_CONTINUOUS_DERIVATION_UNCONSUMED",
        "selected_rule":"fixed canonical scene minimum test seed; no errors or results consulted",
        "selected":[{"episode":r["episode"],"scene":r["scene"],"seed":r["seed"],"epoch":j+1} for j,r in enumerate(selected)],
        "source_directory":str(args.source.resolve()), "source_sha256":identities,
        "sealed_result_sha256":sha(args.sealed_result), "binary_sha256":sha(args.binary),
        "extracted":extracted, "grid_joint_horizon_s":1., "continuous_derivation_horizon_s":1.,
        "whole_motion":{"speed_mps":2.,"acceleration_mps2":5.,"angular_speed_radps":3.,"angular_acceleration_radps2":1.},
        "continuous_mean":"piecewise original 0.05s coarse-anchored midpoint Exp and CA",
        "coarse_match_budget":1e-12, "offgrid_roundoff_budget":2e-12,
        "grid_certificate_continuous_time_qualified":False,
        "real_H_s":0,"runtime_qualified":False,"execution_residual_qualified":False,
        "consumer":"UNCONSUMED","controller_witnesses":0,"commands":0,"plant_advance":0})
    command = [str(args.binary), "--predictions", str(args.source / "predictions.csv"), "--gate",
        str(args.source / "origin_gate.csv"), "--bounds", str(args.output / "bounds.csv"),
        "--selected", str(args.output / "selected.csv"), "--output", str(args.output)]
    begin = time.monotonic(); result = subprocess.run(command, text=True, capture_output=True)
    save(args.output / "command.json", {"command":command,"exit_code":result.returncode,
        "elapsed_s":time.monotonic()-begin,"stdout":result.stdout,"stderr":result.stderr})
    if result.returncode:
        raise RuntimeError(result.stderr)
    summary = json.loads((args.output / "source_validation.json").read_text())
    if summary["episodes"] != 995 or summary["origins"] != 597995 or summary["supported_origins"] != 398361:
        raise ValueError("full original coverage mismatch")
    if summary["selected_origins"] != 3005 or summary["endpoint_rows"] != 60100:
        raise ValueError("fixed selected output incomplete")
    save(args.output / "export_result.json", {"pass":True,"elapsed_s":time.monotonic()-started,
        "summary":summary,"input_sha256":identities,
        "output_sha256":{p.name:sha(p) for p in args.output.iterdir() if p.is_file()},
        "qualified_scope":"conditional simulation distribution joint-grid implication only",
        "original_grid_certificate_unmodified":True,"real_H_s":0,"runtime":False,"consumer":"UNCONSUMED"})
    compact = {k:v for k,v in summary.items() if k != "episode_origins"}
    print(json.dumps({"pass":True,"elapsed_s":time.monotonic()-started,"summary":compact},ensure_ascii=False))


if __name__ == "__main__":
    main()
