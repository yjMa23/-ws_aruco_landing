"""Collect the fixed CBOR stream without decoding proof packets online.

Parent phases are disjoint; the feeder thread is concurrent and never added.
The outer process measures the worker through its final files and exit.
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
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1048576), b""):
            digest.update(block)
    return digest.hexdigest()


def save(path, value):
    with path.open("x") as output:
        json.dump(value, output, indent=2, allow_nan=False)
        output.write("\n")
        output.flush()
        os.fsync(output.fileno())


def collect(run):
    started = time.monotonic_ns()
    protocol = json.loads((run / "protocol_before_execution.json").read_text())
    binary, inputs = Path(protocol["binary"]), Path(protocol["inputs"])
    assert sha(binary) == protocol["binary_sha256"]
    assert sha(inputs) == protocol["inputs_sha256"]
    frames = json.loads(inputs.read_text())
    assert len(frames) == protocol["frames"] == 251
    phases = {key: 0 for key in ("read_wait", "compression_write", "trajectory_parse",
              "snapshot", "reserve_check", "final_close", "final_fsync", "wait_join")}
    timing, errors = [], []
    counts = dict(records=0, frames=0, proof_packets=0, trajectory_packets=0,
                  payload_bytes=0, header_bytes=8)
    current = summary = exception = None
    snapshots = run / "snapshots"
    snapshots.mkdir()
    raw = run / "native_wire.bin.xz"
    profile = run / "profile.json"
    start, cpu_start = time.monotonic(), time.process_time()
    last_parent = start
    previous_phases = dict(phases)
    before = resource.getrusage(resource.RUSAGE_CHILDREN)
    feed_wall = []
    with (run / "native_stderr.txt").open("xb") as stderr:
        command = [str(binary), "--current-state-taylor-cbor-proof"]
        environment = os.environ.copy()
        environment["CONTACT_COST_PROFILE"] = str(profile)
        child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                 stderr=stderr, env=environment)
        save(run / "native_process_identity.json", dict(pid=child.pid, argv=command,
             epoch=time.time(), profile_path=str(profile)))

        def feed():
            begin = time.monotonic_ns()
            try:
                for frame in frames:
                    child.stdin.write((json.dumps(frame, separators=(",", ":"),
                                                  allow_nan=False) + "\n").encode())
                child.stdin.close()
            except Exception as error:
                errors.append(repr(error))
            finally:
                feed_wall.append(time.monotonic_ns() - begin)

        writer = threading.Thread(target=feed)
        writer.start()

        def receive(record):
            nonlocal current, summary, last_parent, previous_phases
            if record["record"] == "frame":
                assert record["id"] == counts["frames"]
                counts["frames"] += 1
                current = record
                if record["proof_snapshot"]:
                    begin = time.monotonic_ns()
                    name = str(record["episode"]) + "_" + str(record["tick"]) + ".json.xz"
                    with lzma.open(snapshots / name, "xt", preset=1) as output:
                        json.dump(record, output, separators=(",", ":"), allow_nan=False)
                        output.write("\n")
                    phases["snapshot"] += time.monotonic_ns() - begin
            elif record["record"] == "frame_timing":
                assert current is not None and current["id"] == record["id"]
                now = time.monotonic()
                timing.append(dict(id=record["id"], episode=current["episode"], tick=current["tick"],
                    ready=record["ready"], includes_initialization=record["includes_initialization"],
                    whole_native_through_frame_flush_s=record["through_frame_json_flush_s"],
                    parent_timing_processed_elapsed_s=now-start,
                    parent_inter_timing_processed_s=now-last_parent,
                    **{k: current[k] for k in ["parse_s", "append_s", "initialize_s", "predict_s", "continuous_s"]},
                    **{"parent_" + k + "_ns": phases[k]-previous_phases[k] for k in phases}))
                previous_phases = dict(phases)
                last_parent = now
            elif record["record"] == "summary":
                assert summary is None
                summary = record

        def read(size):
            begin = time.monotonic_ns()
            result = child.stdout.read(size)
            phases["read_wait"] += time.monotonic_ns() - begin
            return result

        output = None

        def write(packet):
            begin = time.monotonic_ns()
            output.write(packet)
            phases["compression_write"] += time.monotonic_ns() - begin

        try:
            output = lzma.open(raw, "xb", preset=1)
            magic = read(8)
            write(magic)
            assert magic == b"CPJCB001"
            while True:
                begin = time.monotonic_ns()
                stat = os.statvfs(run)
                if stat.f_bavail * stat.f_frsize < 8 * 1024 * 1024:
                    raise OSError("logging reserve exhausted; retain prefix")
                phases["reserve_check"] += time.monotonic_ns() - begin
                header = read(5)
                if not header:
                    break
                write(header)
                assert len(header) == 5 and header[0] in (0, 1)
                size = int.from_bytes(header[1:], "little")
                assert 1 <= size <= 16 * 1024 * 1024
                payload = read(size)
                write(payload)
                assert len(payload) == size
                counts["payload_bytes"] += size
                counts["header_bytes"] += 5
                if header[0] == 1:
                    counts["trajectory_packets"] += 1
                    begin = time.monotonic_ns()
                    record = json.loads(payload)
                    phases["trajectory_parse"] += time.monotonic_ns() - begin
                    receive(record)
                else:
                    counts["proof_packets"] += 1
                counts["records"] += 1
        except Exception as error:
            exception = dict(error=repr(error), traceback=traceback.format_exc())
            child.terminate()
        finally:
            begin = time.monotonic_ns()
            try:
                if output is not None:
                    output.close()
            except Exception as error:
                if exception is None:
                    exception = dict(error=repr(error), traceback=traceback.format_exc())
                child.terminate()
            phases["final_close"] += time.monotonic_ns() - begin
            begin = time.monotonic_ns()
            try:
                rc = child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                child.kill()
                rc = child.wait()
            child.stdout.close()
            writer.join(timeout=10)
            assert not writer.is_alive()
            phases["wait_join"] += time.monotonic_ns() - begin
            begin = time.monotonic_ns()
            stderr.flush()
            os.fsync(stderr.fileno())
            if raw.is_file():
                with raw.open("rb") as stored:
                    os.fsync(stored.fileno())
            phases["final_fsync"] += time.monotonic_ns() - begin
    after = resource.getrusage(resource.RUSAGE_CHILDREN)
    report = dict(exit_code=rc, **counts, native_summary=summary, writer_errors=errors,
        reader_exception=exception, raw_sha256=sha(raw) if raw.is_file() else None,
        raw_bytes=raw.stat().st_size if raw.is_file() else 0,
        wrapper_whole_through_close_and_fsync_s=time.monotonic()-start,
        parent_process_cpu_s=time.process_time()-cpu_start,
        child_user_cpu_s=after.ru_utime-before.ru_utime, child_system_cpu_s=after.ru_stime-before.ru_stime,
        native_scope="old through_frame_json_flush_s excludes frame_timing output; profile frame includes it",
        parent_scope="worker includes feed/native/read/compression/snapshot/close/fsync; outer includes final files and exit",
        parent_inter_sample_scope="between processed frame_timing records; first includes startup; not adoption latency",
        excluded=["pixels/observation upstream", "coordinate/time alignment", "window/owner/NMPC",
                  "actual command adoption", "plant/contact", "3850 causal endpoint supports"],
        H_s=0, source_gate_pass=False, full_offline_goal_pass=False, GT_read=False)
    save(run / "native_wrapper.json", report)
    if timing:
        with (run / "timing_samples.csv").open("x") as destination:
            table = csv.DictWriter(destination, fieldnames=timing[0])
            table.writeheader()
            table.writerows(timing)
            destination.flush()
            os.fsync(destination.fileno())
    wall_ns = time.monotonic_ns()-started
    save(run / "parent_cost.json", dict(exclusive_phases_ns=phases,
        measured_parent_wall_ns=wall_ns, exclusive_residual_ns=wall_ns-sum(phases.values()),
        concurrent_feeder_wall_ns=feed_wall[0],
        rule="exclusive phases may be summed; feeder and child are overlapping, never added",
        frames=counts["frames"], H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
    assert rc == 0 and exception is None and not errors
    assert counts["frames"] == len(timing) == 251 and summary is not None
    assert profile.is_file()
    print(json.dumps({"frames": counts["frames"], "records": counts["records"], "exit_code": rc}), flush=True)


def main():
    run = Path(sys.argv[1]).resolve()
    if len(sys.argv) == 3 and sys.argv[2] == "--worker":
        collect(run)
        return
    start_ns = time.monotonic_ns()
    command = [sys.executable, str(Path(__file__).resolve()), str(run), "--worker"]
    with (run / "collector_stdout.txt").open("xb") as out, (run / "collector_stderr.txt").open("xb") as err:
        result = subprocess.run(command, stdout=out, stderr=err)
        for stored in (out, err):
            stored.flush()
            os.fsync(stored.fileno())
    end_ns = time.monotonic_ns()
    save(run / "outer_receipt.json", dict(command=command, exit_code=result.returncode,
        start_monotonic_ns=start_ns, end_monotonic_ns=end_ns, outer_wall_ns=end_ns-start_ns,
        scope="before worker spawn through fully exited worker and collector stdout/stderr fsync; receipt itself excluded",
        collector_sha256=sha(Path(__file__)), H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
    assert result.returncode == 0


if __name__ == "__main__":
    main()
