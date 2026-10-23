"""Materialize exact decoded/wire artifacts from a frozen base and timing overlay.

The protocol supplies all expected hashes. Only the pre-existing explicit
computation-time keys may vary; physical seconds and H_s are never substituted.
"""
import argparse
import json
import lzma
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "contact_persistent_forest_offline"))
from replay_cold_stream import KEYS, restore, sha


def encode(converter, decoded, target, stderr_path):
    errors = []
    with stderr_path.open("xb") as stderr:
        child = subprocess.Popen([str(converter), "--encode"], stdin=subprocess.PIPE,
                                 stdout=subprocess.PIPE, stderr=stderr)

        def feed():
            try:
                with lzma.open(decoded, "rb") as source:
                    shutil.copyfileobj(source, child.stdin, 1048576)
                child.stdin.close()
            except Exception as error:
                errors.append(repr(error))

        writer = threading.Thread(target=feed)
        writer.start()
        try:
            with lzma.open(target, "xb", preset=1) as output:
                shutil.copyfileobj(child.stdout, output, 1048576)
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
    with target.open("rb") as output:
        os.fsync(output.fileno())
    if rc != 0 or errors:
        raise RuntimeError(("encode failed; partial outputs retained", rc, errors))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--protocol", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    protocol = json.loads(args.protocol.read_text())
    base = (args.protocol.resolve().parent / protocol["base"]).resolve()
    overlay = (args.protocol.resolve().parent / protocol["overlay"]).resolve()
    assert protocol["timing_keys"] == KEYS
    assert sha(base) == protocol["base_sha256"]
    assert sha(overlay) == protocol["overlay_sha256"]
    converter = None
    if "wire_sha256" in protocol:
        converter = (args.protocol.resolve().parent / protocol["converter"]).resolve()
        assert sha(converter) == protocol["converter_sha256"]
    target = args.output_dir.resolve()
    target.mkdir()
    start = time.monotonic()
    decoded = target / "native_raw.jsonl.xz"
    restore(base, overlay, decoded, protocol["decoded_sha256"])
    files = [dict(name=decoded.name, bytes=decoded.stat().st_size, sha256=sha(decoded),
                  actual_written_fsync_reread=True)]
    if converter is not None:
        wire = target / "native_wire.bin.xz"
        encode(converter, decoded, wire, target / "encoder_stderr.txt")
        assert sha(wire) == protocol["wire_sha256"]
        files.append(dict(name=wire.name, bytes=wire.stat().st_size, sha256=sha(wire),
                          actual_written_fsync_reread=True))
    receipt = dict(files=files, protocol_sha256=sha(args.protocol),
                   elapsed_s=time.monotonic()-start, source_or_controller_timing=False,
                   caller_may_reclaim_only_these_successful_duplicate_outputs=True)
    with (target / "restore_receipt.json").open("x") as output:
        json.dump(receipt, output, indent=2)
        output.write("\n")
        output.flush()
        os.fsync(output.fileno())
    print(json.dumps(receipt), flush=True)


if __name__ == "__main__":
    main()
