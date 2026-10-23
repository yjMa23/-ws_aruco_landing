"""Measure one cold six-query process through output close/fsync and exit.

The receipt and provenance hashes are outside the measured interval. This is a
matched static algorithm screen, not observation-to-command source timing.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1048576), b""):
            digest.update(block)
    return digest.hexdigest()


def save(path, value):
    with path.open("x") as output:
        json.dump(value, output, indent=2, allow_nan=False)
        output.write("\n")
        output.flush()
        os.fsync(output.fileno())


def run(root, output, mode):
    # The containing directory is exclusive so a failed run cannot replace raw.
    output.mkdir()
    begin = time.monotonic_ns()
    protocol = json.loads((root / "protocol_before_execution.json").read_text())
    binary, inputs = Path(protocol["binary"]), Path(protocol["input"])
    assert mode in ("work", "full")
    assert sha(binary) == protocol["binary_sha256"]
    assert sha(inputs) == protocol["input_sha256"]
    command = [str(binary), "--" + mode]
    environment = os.environ.copy()
    environment.update(protocol["environment"])
    failure = None
    with inputs.open("rb") as source, (output / "native_raw.jsonl").open("xb") as out, \
            (output / "native_stderr.txt").open("xb") as err:
        try:
            child = subprocess.run(command, stdin=source, stdout=out, stderr=err,
                                   env=environment, timeout=60)
            code = child.returncode
        except (subprocess.TimeoutExpired, OSError) as error:
            code, failure = -1, repr(error)
        for stored in (out, err):
            stored.flush()
            os.fsync(stored.fileno())
    end = time.monotonic_ns()
    receipt = dict(mode=mode, argv=command, exit_code=code, failure=failure,
        start_monotonic_ns=begin, end_monotonic_ns=end, outer_wall_ns=end-begin,
        binary_sha256=sha(binary), input_sha256=sha(inputs),
        raw_path=str(output / "native_raw.jsonl"), stderr_path=str(output / "native_stderr.txt"),
        raw_sha256=sha(output / "native_raw.jsonl"), stderr_sha256=sha(output / "native_stderr.txt"),
        runner_sha256=sha(Path(__file__)), environment=protocol["environment"],
        scope="protocol/read/hash/input/open/spawn/all6/native proofs/output flush/close/fsync/child exit",
        excluded=["receipt and post-run provenance hashing", "static input preparation",
                  "causal source initialization/update/reacquisition", "remaining3850/source/control/plant"],
        H_s=0, source_gate_pass=False, full_offline_goal_pass=False)
    save(output / "outer_receipt.json", receipt)
    assert code == 0 and failure is None, "source process failed; raw prefix retained"
    print(json.dumps({"mode": mode, "exit_code": code, "outer_wall_ns": end-begin}), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--mode", required=True, choices=("work", "full"))
    arguments = parser.parse_args()
    run(arguments.run.resolve(), arguments.output.resolve(), arguments.mode)
