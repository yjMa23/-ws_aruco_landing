#!/usr/bin/env python3
"""One fixed offline episode: two predictors, independent errors, literal restore and replay."""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
import resource
import shutil
import subprocess
import time
import traceback
from pathlib import Path

from episode_evaluation import evaluate_case
from joint_calibration_math import SCENES, test_episode

ROOT = Path(__file__).resolve().parents[4]
_codec_path = Path(__file__).resolve().parents[1] / "contact_singer_calibration_offline/literal_codec.py"
_spec = importlib.util.spec_from_file_location("process_noise_literal_codec", _codec_path)
_codec = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_codec)


def sha(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def save(path: Path, value: dict) -> None:
    with path.open("x") as output:
        json.dump(value, output, indent=2, allow_nan=False)
        output.write("\n")
        output.flush()
        os.fsync(output.fileno())


def command(case: Path, label: str, argv: list, cwd: Path, env: dict) -> dict:
    argv = list(map(str, argv))
    save(case / f"{label}.command.json", {
        "argv": argv, "cwd": str(cwd), "env": env,
        "binary_sha256": sha(Path(argv[0])), "utc_epoch": time.time(),
    })
    before = resource.getrusage(resource.RUSAGE_CHILDREN)
    start = time.monotonic()
    stdout = case / f"{label}.stdout.log"
    stderr = case / f"{label}.stderr.log"
    with stdout.open("xb") as out, stderr.open("xb") as err:
        completed = subprocess.run(argv, cwd=cwd, env=env, stdout=out, stderr=err, check=False)
    after = resource.getrusage(resource.RUSAGE_CHILDREN)
    result = {
        "exit_code": completed.returncode, "wall_s": time.monotonic() - start,
        "user_cpu_s": after.ru_utime - before.ru_utime,
        "system_cpu_s": after.ru_stime - before.ru_stime,
        "stdout_sha256": sha(stdout), "stderr_sha256": sha(stderr),
    }
    save(case / f"{label}.exit.json", result)
    if completed.returncode:
        raise RuntimeError(f"{label} exited {completed.returncode}; all failed evidence retained")
    return result


def verify_frozen(args, protocol: dict) -> None:
    if sha(args.protocol) != args.protocol_sha256:
        raise ValueError("protocol SHA mismatch")
    if args.role == "development":
        return
    if not protocol["frozen"] or not protocol["source_sha256"]:
        raise ValueError("calibration/test require a frozen source protocol")
    for name, expected in protocol["source_sha256"].items():
        if sha(ROOT / name) != expected:
            raise ValueError(f"frozen implementation changed: {name}")
    for name, expected in protocol.get("external_runtime_sha256", {}).items():
        if sha(Path(name)) != expected:
            raise ValueError(f"frozen runtime dependency changed: {name}")
    for name, path in (("sensor_generator", args.generator), ("primary_exporter", args.primary),
                       ("secondary_exporter", args.secondary)):
        if path is None or sha(path) != protocol["binary_sha256"][name]:
            raise ValueError(f"frozen binary mismatch: {name}")
    if sha(args.profiles) != protocol["canonical_profiles_sha256"]:
        raise ValueError("canonical profiles changed")


def run(args) -> int:
    protocol = json.loads(args.protocol.read_text())
    verify_frozen(args, protocol)
    domain = protocol["seed_domains"][args.role]
    if not 0 <= args.scene < len(SCENES) or not domain["replica_min"] <= args.replica <= domain["replica_max"]:
        raise ValueError("unregistered scene/replica")
    if (args.role == "development") != (args.sensor_input is not None):
        raise ValueError("development requires frozen sensor input; cal/test require fresh registered generation")
    if args.role != "development" and args.generator is None:
        raise ValueError("sensor generator required")
    if args.role != "test" and (args.artifact is not None or args.artifact_receipt is not None):
        raise ValueError("calibration artifacts are only inputs to the independent test role")
    scene = SCENES[args.scene]
    seed = domain["base"] + args.scene * 100000 + args.replica
    artifact = None
    artifact_sha = None
    if args.role == "test":
        if args.artifact is None or args.artifact_receipt is None:
            raise ValueError("test requires sealed calibration artifact and restore receipt")
        artifact_sha = sha(args.artifact)
        receipt = json.loads(args.artifact_receipt.read_text())
        artifact = json.loads(args.artifact.read_text())
        if (not receipt["pass"] or receipt["artifact_sha256"] != artifact_sha
                or receipt["calibration_episodes"] != 495 or not receipt["independent_bounds_recomputed"]
                or not receipt["actual_restore"]["all_full_files_actually_written_fsynced_reread"]
                or artifact["protocol_sha256"] != args.protocol_sha256):
            raise ValueError("calibration seal/restore gate failed")

    args.output.mkdir(parents=True, exist_ok=False)
    case = args.output / "case"
    case.mkdir()
    env = {"PATH": "/usr/bin:/bin", "LC_ALL": "C", "TZ": "UTC", "OMP_NUM_THREADS": "1",
           "OPENBLAS_NUM_THREADS": "1", "TMPDIR": str(args.output / "tmp")}
    if os.environ.get("LD_LIBRARY_PATH"):
        env["LD_LIBRARY_PATH"] = os.environ["LD_LIBRARY_PATH"]
    Path(env["TMPDIR"]).mkdir()
    started = time.monotonic()
    try:
        save(case / "configuration.json", {
            "role": args.role, "scene": scene, "seed": seed, "replica": args.replica,
            "protocol_sha256": args.protocol_sha256, "canonical_profiles_sha256": sha(args.profiles),
            "artifact_sha256": artifact_sha, "H_s": 0, "controller_or_plant": False,
        })
        if args.sensor_input is not None:
            sensor = case / "sensor"
            sensor.mkdir()
            copied = {}
            for name in ("observations.csv", "episodes.csv", "config.json"):
                source = args.sensor_input / name
                if source.is_symlink() or not source.is_file():
                    raise ValueError("frozen development sensor input must be a regular file")
                target = sensor / name
                with source.open("rb") as inp, target.open("xb") as out:
                    shutil.copyfileobj(inp, out)
                    out.flush()
                    os.fsync(out.fileno())
                copied[name] = {"source": str(source), "sha256": sha(target)}
            save(case / "frozen_sensor_copy.json", copied)
        else:
            cwd = case / "sensor_cwd"
            cwd.mkdir()
            command(case, "sensor", [args.generator, "--profiles", args.profiles, "--role", args.role,
                    "--scene", args.scene, "--replica", args.replica, "--output", case / "sensor"], cwd, env)

        processes = {}
        for name, binary in (("primary", args.primary), ("secondary", args.secondary)):
            cwd = case / f"{name}_cwd"
            cwd.mkdir()
            processes[name] = command(case, name, [binary, "--input", case / "sensor/observations.csv",
                                      "--output", case / name], cwd, env)
        parity = {}
        for name in ("coarse.bin", "dense.bin", "frame_meta.csv", "summary.json"):
            parity[name] = sha(case / "primary" / name)
            if parity[name] != sha(case / "secondary" / name):
                raise ValueError(f"two actual builds differ: {name}")
        save(case / "build_parity.json", parity)
        evaluation_start = time.monotonic()
        result = evaluate_case(case, protocol, write_errors=True)
        secondary = evaluate_case(case, protocol, write_errors=False, export_name="secondary")
        if {k: v for k, v in result.items() if k != "timing"} != {k: v for k, v in secondary.items() if k != "timing"}:
            raise ValueError("independent two-build evaluations differ")
        evaluation_s = time.monotonic() - evaluation_start
        save(case / "evaluation.json", result)
        save(case / "secondary_evaluation.json", secondary)
        verdict = test_episode(result, artifact["global_bounds"]) if artifact is not None else None
        statistical_pass = result["support_gate_pass"] and (verdict is None or verdict["joint_inside"])
        if verdict is not None:
            save(case / "test_verdict.json", {**verdict, "artifact_sha256": artifact_sha})
        archive_start = time.monotonic()
        archive = _codec.pack_case(case, args.output / "case.literal.sjc")
        save(args.output / "archive_manifest.json", archive)
        restored = args.output / "restored"
        actual_restore = _codec.restore_case(Path(archive["path"]), restored, archive)
        archive_restore_s = time.monotonic() - archive_start
        replay_start = time.monotonic()
        independent = evaluate_case(restored, protocol, write_errors=False)
        if independent != result:
            raise ValueError("full restored episode independent replay differs")
        replay_s = time.monotonic() - replay_start
        verify_frozen(args, protocol)
        if args.artifact is not None and sha(args.artifact) != artifact_sha:
            raise ValueError("test artifact changed during episode")
        receipt = {
            "pass": bool(statistical_pass), "role": args.role, "scene": scene, "seed": seed,
            "replica": args.replica, "protocol_sha256": args.protocol_sha256,
            "artifact_sha256": artifact_sha, "archive": archive, "actual_restore": actual_restore,
            "independent_full_restored_replay_equal": True, "build_parity_sha256": parity,
            "score": result["score"], "maxima": result["maxima"],
            "supported_origins": result["supported_origins"], "support_gate_pass": result["support_gate_pass"],
            "coarse_points": result["coarse_points"], "dense_points": result["dense_points"],
            "maximum_independent_sensor_difference": result["maximum_independent_sensor_difference"],
            "maximum_independent_mean_difference": result["maximum_independent_mean_difference"],
            "maximum_independent_dense_difference": result["maximum_independent_dense_difference"],
            "timing": {"primary": result["timing"], "secondary": secondary["timing"]},
            "processes": processes, "evaluation_s": evaluation_s, "archive_and_restore_s": archive_restore_s,
            "restored_replay_s": replay_s, "total_s": time.monotonic() - started,
            "verdict": verdict, "successful_duplicate_caches_reclaimed": bool(statistical_pass),
            "original_cache": str(case), "restored_cache": str(restored),
            "H_s": 0, "real_safety_probability": False, "GOAL": "ACTIVE",
        }
        save(args.output / "receipt.json", receipt)
        if statistical_pass:
            shutil.rmtree(case)
            shutil.rmtree(restored)
        print(json.dumps({key: receipt[key] for key in
                          ("pass", "role", "scene", "seed", "supported_origins", "total_s", "GOAL")}), flush=True)
        return 0 if statistical_pass else 1
    except BaseException as error:
        save(args.output / "FAILED.json", {"error": repr(error), "traceback": traceback.format_exc(),
              "role": args.role, "scene": scene, "seed": seed, "all_failed_files_retained": True})
        raise


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--protocol", type=Path, required=True)
    parser.add_argument("--protocol-sha256", required=True)
    parser.add_argument("--profiles", type=Path, required=True)
    parser.add_argument("--primary", type=Path, required=True)
    parser.add_argument("--secondary", type=Path, required=True)
    parser.add_argument("--generator", type=Path)
    parser.add_argument("--sensor-input", type=Path)
    parser.add_argument("--role", choices=("development", "calibration", "test"), required=True)
    parser.add_argument("--scene", type=int, required=True)
    parser.add_argument("--replica", type=int, required=True)
    parser.add_argument("--artifact", type=Path)
    parser.add_argument("--artifact-receipt", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    for name, value in vars(args).items():
        if isinstance(value, Path):
            setattr(args, name, value.resolve())
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
