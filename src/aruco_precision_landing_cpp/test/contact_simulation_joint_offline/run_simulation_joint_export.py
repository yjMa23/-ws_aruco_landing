#!/usr/bin/env python3
"""Verify immutable derived-proof/export identities before the offline C++ consumer."""
import argparse
import hashlib
import json
import subprocess
import time
from pathlib import Path

PROOF_SHA = "bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b"


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--proof", type=Path, required=True)
    parser.add_argument("--export", type=Path, required=True)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--fixture", choices=("fixed_first_state", "estimated_current_mean_math"), required=True)
    args = parser.parse_args()
    started = time.monotonic()
    if sha(args.proof) != PROOF_SHA:
        raise ValueError("unknown derived proof")
    proof = json.loads(args.proof.read_text())
    for name, key in (("metadata.json", "export_metadata_sha256"),
                      ("export_result.json", "export_result_sha256"),
                      ("source_validation.json", "full_source_validation_sha256")):
        if sha(args.export / name) != proof[key]:
            raise ValueError("derived proof dependency mismatch: " + name)
    metadata = json.loads((args.export / "metadata.json").read_text())
    result = json.loads((args.export / "export_result.json").read_text())
    if (proof["pass"] is not True or proof["real_H_s"] != 0 or
            proof["runtime_qualified"] is not False or proof["execution_residual_qualified"] is not False or
            proof["original_stats_continuous_time_qualified"] is not False or
            metadata["real_H_s"] != 0 or metadata["runtime_qualified"] is not False or
            result["pass"] is not True or result["input_sha256"] != proof["source_sha256"]):
        raise ValueError("original/derived qualification flags or source identities changed")
    identities = {}
    for name, expected in result["output_sha256"].items():
        actual = sha(args.export / name)
        if actual != expected:
            raise ValueError("tampered immutable export: " + name)
        identities[name] = actual
    if metadata["source_sha256"] != proof["source_sha256"]:
        raise ValueError("mixed original sources")
    source_identities = {}
    for name, expected in proof["source_sha256"].items():
        actual = sha(args.source/name)
        if actual != expected:
            raise ValueError("tampered original source: " + name)
        source_identities[name] = actual
    command = [str(args.binary), str(args.export / "packets.csv"), str(args.export / "dense.csv"),
               PROOF_SHA, str(args.output), args.fixture]
    run = subprocess.run(command, capture_output=True, text=True)
    record = {"command": command, "exit_code": run.returncode, "stdout": run.stdout,
              "stderr": run.stderr, "elapsed_s": time.monotonic() - started,
              "proof_sha256": PROOF_SHA, "immutable_export_sha256": identities,
              "original_source_directory":str(args.source),"original_source_sha256":source_identities,
              "binary_sha256": sha(args.binary), "real_H_s": 0, "runtime": False,
              "scope": "conditional simulation joint continuous derived; forecast conversion/current-anchor fixture only"}
    with args.report.open("x") as stream:
        json.dump(record, stream, indent=2, allow_nan=False)
    if run.returncode:
        raise RuntimeError(run.stderr)
    print(run.stdout.strip())


if __name__ == "__main__":
    main()
