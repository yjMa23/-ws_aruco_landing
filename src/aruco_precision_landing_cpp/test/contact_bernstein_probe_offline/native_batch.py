"""Retain every input/output of one certified native mathematical operation."""
import argparse
import hashlib
import json
import lzma
import os
from pathlib import Path
import subprocess
import threading
import time


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1048576), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--operation", choices=["power", "support", "range"], required=True)
    args = parser.parse_args()
    run, op = args.run.resolve(), args.operation
    protocol = json.loads((run / "protocol_before_implementation.json").read_text())
    binary = run.parents[1] / protocol["kernel_binary"]
    assert sha(binary) == protocol["kernel_binary_sha256"]
    source_path = run / (op + "_requests.jsonl.xz")
    expected = json.loads((run / (op + "_construction_receipt.json")).read_text())
    assert sha(source_path) == expected["input_sha256"]
    output = run / (op + "_native.jsonl.xz")
    errors, count, start = [], 0, time.monotonic()
    with (run / (op + "_native_stderr.txt")).open("xb") as stderr:
        child = subprocess.Popen([str(binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=stderr)

        def feed():
            try:
                with lzma.open(source_path, "rb") as source:
                    for block in iter(lambda: source.read(1048576), b""):
                        child.stdin.write(block)
                child.stdin.close()
            except Exception as error:
                errors.append(repr(error))

        writer = threading.Thread(target=feed)
        writer.start()
        try:
            with lzma.open(output, "xb", preset=1) as target:
                for line in child.stdout:
                    assert line.endswith(b"\n")
                    target.write(line)
                    count += 1
            rc = child.wait(timeout=10)
        except BaseException:
            child.kill()
            child.wait()
            raise
        finally:
            child.stdout.close()
            writer.join(timeout=5)
            assert not writer.is_alive()
            stderr.flush()
            os.fsync(stderr.fileno())
    with output.open("rb") as source:
        os.fsync(source.fileno())
    result = dict(exit_code=rc, writer_errors=errors, records=count, expected_records=expected["records"],
                  raw_sha256=sha(output), raw_bytes=output.stat().st_size, elapsed_s=time.monotonic()-start,
                  not_source_or_controller_timing=True)
    with (run / (op + "_native_receipt.json")).open("x") as target:
        json.dump(result, target, indent=2)
        target.write("\n")
        target.flush()
        os.fsync(target.fileno())
    print(json.dumps(result), flush=True)
    assert rc == 0 and not errors and count == expected["records"]


if __name__ == "__main__":
    main()
