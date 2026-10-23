"""Retain every source byte; parse trajectory records only in framed mode.

This is an offline collector, not an adopted-command or plant timing harness.
The per-run protocol must freeze binary, input, mode and expected frame count.
"""
import csv
import hashlib
import json
import lzma
import os
from pathlib import Path
import resource
import subprocess
import sys
import threading
import time
import traceback


def sha(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1048576), b""):
            result.update(block)
    return result.hexdigest()


def save(path, value):
    with path.open("x") as output:
        json.dump(value, output, indent=2, allow_nan=False)
        output.write("\n")
        output.flush()
        os.fsync(output.fileno())


def main():
    run = Path(sys.argv[1]).resolve()
    protocol = json.loads((run / "protocol_before_execution.json").read_text())
    binary, inputs = Path(protocol["binary"]), Path(protocol["inputs"])
    assert sha(binary) == protocol["binary_sha256"]
    assert sha(inputs) == protocol["inputs_sha256"]
    mode = protocol["mode"]
    assert mode in ("json", "cbor")
    frames = json.loads(inputs.read_text())
    assert len(frames) == protocol["frames"]
    raw = run / ("native_wire.bin.xz" if mode == "cbor" else "native_raw.jsonl.xz")
    snapshots = run / "snapshots"
    snapshots.mkdir()
    timing, errors = [], []
    counts = dict(records=0, frames=0, proof_packets=0, trajectory_packets=0)
    current = summary = None
    exception = None
    start, cpu_start = time.monotonic(), time.process_time()
    last_parent = start
    before = resource.getrusage(resource.RUSAGE_CHILDREN)
    with (run / "native_stderr.txt").open("xb") as stderr:
        command = [str(binary), "--current-state-taylor-cbor-proof" if mode == "cbor" else "--current-state-taylor"]
        child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=stderr)
        save(run / "native_process_identity.json", dict(pid=child.pid, argv=command,
             start_stat=Path("/proc/" + str(child.pid) + "/stat").read_text(), epoch=time.time()))

        def feed():
            try:
                for frame in frames:
                    child.stdin.write((json.dumps(frame, separators=(",", ":"), allow_nan=False) + "\n").encode())
                child.stdin.close()
            except Exception as error:
                errors.append(repr(error))

        writer = threading.Thread(target=feed)
        writer.start()

        def receive(record):
            nonlocal current, summary, last_parent
            if record["record"] == "frame":
                assert record["id"] == counts["frames"]
                counts["frames"] += 1
                current = record
                if record["proof_snapshot"]:
                    name = str(record["episode"]) + "_" + str(record["tick"]) + ".json.xz"
                    with lzma.open(snapshots / name, "xt", preset=1) as output:
                        json.dump(record, output, separators=(",", ":"), allow_nan=False)
                        output.write("\n")
            elif record["record"] == "frame_timing":
                assert current is not None and current["id"] == record["id"]
                now = time.monotonic()
                timing.append(dict(id=record["id"], episode=current["episode"], tick=current["tick"],
                    ready=record["ready"], includes_initialization=record["includes_initialization"],
                    whole_native_through_frame_flush_s=record["through_frame_json_flush_s"],
                    parent_timing_processed_elapsed_s=now-start,
                    parent_inter_timing_processed_s=now-last_parent,
                    **{k: current[k] for k in ["parse_s", "append_s", "initialize_s", "predict_s", "continuous_s"]}))
                last_parent = now
            elif record["record"] == "summary":
                assert summary is None
                summary = record

        try:
            with lzma.open(raw, "xb", preset=1) as output:
                if mode == "cbor":
                    magic = child.stdout.read(8)
                    output.write(magic)
                    assert magic == b"CPJCB001"
                while True:
                    if os.statvfs(run).f_bavail * os.statvfs(run).f_frsize < 8 * 1024 * 1024:
                        raise OSError("logging reserve exhausted; retain prefix")
                    if mode == "json":
                        packet = child.stdout.readline()
                        if not packet:
                            break
                        output.write(packet)
                        assert packet.endswith(b"\n")
                        record = json.loads(packet)
                        receive(record)
                    else:
                        header = child.stdout.read(5)
                        if not header:
                            break
                        output.write(header)
                        assert len(header) == 5 and header[0] in (0, 1)
                        size = int.from_bytes(header[1:], "little")
                        assert 1 <= size <= 16 * 1024 * 1024
                        payload = child.stdout.read(size)
                        output.write(payload)
                        assert len(payload) == size
                        if header[0] == 1:
                            counts["trajectory_packets"] += 1
                            receive(json.loads(payload))
                        else:
                            counts["proof_packets"] += 1
                    counts["records"] += 1
        except Exception as error:
            exception = dict(error=repr(error), traceback=traceback.format_exc())
            child.terminate()
        finally:
            try:
                rc = child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                rc = child.wait()
            child.stdout.close()
            writer.join(timeout=5)
            assert not writer.is_alive()
            stderr.flush()
            os.fsync(stderr.fileno())
    with raw.open("rb") as output:
        os.fsync(output.fileno())
    after = resource.getrusage(resource.RUSAGE_CHILDREN)
    report = dict(exit_code=rc, **counts, native_summary=summary, writer_errors=errors,
        reader_exception=exception, raw_sha256=sha(raw), raw_bytes=raw.stat().st_size,
        wrapper_whole_through_close_and_fsync_s=time.monotonic()-start,
        parent_process_cpu_s=time.process_time()-cpu_start,
        child_user_cpu_s=after.ru_utime-before.ru_utime, child_system_cpu_s=after.ru_stime-before.ru_stime,
        native_scope="parse/append/init/contraction/all supports/reference/200cells/all proof encoding+writes/frame JSON flush",
        parent_scope="startup/feed/native/read/compression/trajectory parsing/snapshot writes/final timing+summary/close/fsync; includes backpressure",
        parent_inter_sample_scope="between processed frame_timing records; first includes startup; not task adoption latency",
        excluded=["pixels/observation upstream", "coordinate/time alignment", "window/owner/NMPC", "actual command adoption", "plant/contact"],
        H_s=0, not_actual_control_or_plant=True, GT_read=False)
    save(run / "native_wrapper.json", report)
    if timing:
        with (run / "timing_samples.csv").open("x") as output:
            table = csv.DictWriter(output, fieldnames=timing[0])
            table.writeheader()
            table.writerows(timing)
            output.flush()
            os.fsync(output.fileno())
    print(json.dumps(report), flush=True)
    assert rc == 0 and exception is None and not errors
    assert counts["frames"] == len(timing) == protocol["frames"] and summary is not None


if __name__ == "__main__":
    main()
