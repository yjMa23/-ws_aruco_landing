#!/usr/bin/env python3
"""Run only the five frozen development sensor seeds and compare exact CSV bytes."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
import subprocess
from pathlib import Path

SCENES = ("static", "constant", "heave", "rollpitch", "combined")


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--primary", type=Path, required=True)
    parser.add_argument("--secondary", type=Path, required=True)
    parser.add_argument("--profiles", type=Path, required=True)
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(f"refuse existing parity evidence: {args.output}")

    reference_bytes = args.reference.read_bytes()
    reference_lines = reference_bytes.splitlines(keepends=True)
    if not reference_lines or not reference_lines[0].startswith(b"episode,split,scene,"):
        raise ValueError("frozen development observation schema mismatch")
    by_scene = {scene: [reference_lines[0]] for scene in SCENES}
    for line in reference_lines[1:]:
        fields = next(csv.reader([line.decode("utf-8")]))
        if len(fields) != 20 or fields[1] != "development" or fields[2] not in by_scene:
            raise ValueError("frozen development row identity mismatch")
        by_scene[fields[2]].append(line)
    if any(len(rows) != 602 for rows in by_scene.values()):
        raise ValueError("frozen development input must contain five 601-row scenes")

    args.output.mkdir(parents=True)
    env = os.environ.copy()
    env.update({"LC_ALL": "C", "TZ": "UTC", "OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1"})
    results = []
    for label, binary in (("primary", args.primary), ("secondary", args.secondary)):
        for scene_index, scene in enumerate(SCENES):
            case = args.output / label / scene
            output_dir = case / "sensor"
            case.mkdir(parents=True)
            argv = [str(binary), "--profiles", str(args.profiles), "--role", "development",
                    "--scene", str(scene_index), "--replica", "1", "--output", str(output_dir)]
            selected_env = {key: env[key] for key in
                            ("LC_ALL", "TZ", "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS")}
            (case / "command.json").write_text(json.dumps(
                {"argv": argv, "cwd": str(Path.cwd()), "env": selected_env}, indent=2) + "\n")
            completed = subprocess.run(argv, cwd=Path.cwd(), env=env, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, check=False)
            (case / "run.log").write_text(completed.stdout)
            (case / "exit.json").write_text(json.dumps({"exit_code": completed.returncode}) + "\n")
            generated = output_dir / "observations.csv"
            actual = generated.read_bytes() if generated.is_file() else b""
            expected = b"".join(by_scene[scene])
            comparison = {
                "binary": label,
                "scene": scene,
                "seed": 1100000000 + scene_index * 100000 + 1,
                "generator_exit_code": completed.returncode,
                "byte_identical_to_frozen_development": actual == expected,
                "expected_sha256": sha256(expected),
                "actual_sha256": sha256(actual),
                "expected_bytes": len(expected),
                "actual_bytes": len(actual),
                "calibration_or_test_generated": False,
            }
            (case / "comparison.json").write_text(json.dumps(comparison, indent=2) + "\n")
            results.append(comparison)

    report = {
        "pass": all(row["generator_exit_code"] == 0 and row["byte_identical_to_frozen_development"]
                     for row in results),
        "reference_sha256": sha256(reference_bytes),
        "episode_count": len(results),
        "development_only": True,
        "calibration_or_test_generated": False,
        "results": results,
    }
    (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({"pass": report["pass"], "episodes": len(results),
                      "all_byte_identical": report["pass"]}, indent=2))
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
