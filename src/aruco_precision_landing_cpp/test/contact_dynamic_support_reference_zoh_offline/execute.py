"""Register and consume one plant execution. Check mode performs point evaluations only."""
import datetime
import hashlib
import json
from pathlib import Path
import resource
import shutil
import subprocess
import sys
import time

D = Path(__file__).parent
OUT = Path("build/contact_dynamic_support_reference_zoh_20261202")
P = D.parent.parent
LIMIT = 16 * 1024**2


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def dump(path, value):
    with path.open("x") as f:
        json.dump(value, f, sort_keys=True, indent=2, allow_nan=False)
        f.write("\n")


def stamp():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def load(path):
    return json.loads(Path(path).read_bytes())


def prepare():
    refpath = Path("build/contact_dynamic_support_moving_reference_20261202/points.json")
    with refpath.open() as stream:
        # Stop reading at the first complete row. Later rows are opaque to both executables.
        first = ""
        if next(stream).strip() != "[":
            raise ValueError("REFERENCE_ARRAY")
        for line in stream:
            first += line
            if line.rstrip() == "  },":
                break
    ref = json.loads(first.rstrip().removesuffix(","))
    if ref["time_abs_s"] != 1001.8 or ref["original_quiet"] is not True:
        raise ValueError("ARCHIVED_FIRST_ROW")
    pair = Path("build/contact_dynamic_causal_pair_20261201/CONTACT_POINT.jsonl")
    with pair.open("rb") as stream:
        for line, raw in enumerate(stream, 1):
            row = json.loads(raw)
            if (row.get("kind"), row.get("time_abs_s"), row.get("identity")) == (
                    "ADOPT", 1001.75, "SEALED_FIXED:35"):
                break
        else:
            raise ValueError("ARCHIVED_PREVIOUS_MISSING")
    old = {k: row[k] for k in ("identity", "epoch", "sequence", "created_abs_s", "u")}
    old["adopted_abs_s"] = row["time_abs_s"]
    old["archive_line"] = line
    old["archive_row_sha256"] = hashlib.sha256(raw).hexdigest()
    old["archive_file"] = str(pair)
    cfg = load(P / "config/terminal_nmpc_synthetic_development.json")
    frozen = load("build/contact_window_rl_interface_20261201/portable-runtime/pair/frozen_input.json")
    if old["epoch"] != frozen["epoch"]:
        raise ValueError("ARCHIVE_EPOCH")
    state = dict(p=ref["com_ned_m"], v=ref["velocity_ned_mps"], q=ref["quaternion_wxyz"],
                 omega=ref["omega_body_radps"], contacted=True)
    inputs = dict(evidence=cfg["evidence"], model=cfg["model"], epoch=frozen["epoch"],
                  origin=frozen["epoch_origin_s"], deadline=frozen["mission_deadline_abs_s"],
                  start=ref["time_abs_s"], scene=frozen["scene"], state=state, previous=old,
                  target=frozen["target_offset_deck_m"])
    return inputs, ref["command"]


def child_limits():
    resource.setrlimit(resource.RLIMIT_FSIZE, (LIMIT, LIMIT))
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))


def main():
    exe = Path(sys.argv[1])
    mode = sys.argv[2]
    inputs, expected = prepare()
    with (OUT / "check.jsonl").open("xb") as log:
        subprocess.run([exe, "check"], input=json.dumps(dict(inputs, first_command=expected)).encode(),
                       stdout=log, stderr=subprocess.STDOUT, timeout=30, check=True,
                       preexec_fn=child_limits)
    if mode == "check":
        return
    if mode != "run":
        raise ValueError("MODE")
    for path in (OUT, Path("/tmp")):
        if shutil.disk_usage(path).free < 512 * 1024**2:
            raise ValueError("RESOURCE_FREE_SPACE")
    pins = {}
    for line in (D / "inputs.sha256").read_text().splitlines():
        expected_sha, path = line.split("  ", 1)
        if sha(path) != expected_sha:
            raise ValueError(f"PIN_CHANGED {path}")
        pins[path] = expected_sha
    sources = sorted(p for p in D.iterdir() if p.is_file())
    sources += [Path("docs/reference/CONTACT_DYNAMIC_SUPPORT_REFERENCE_ZOH.md"),
                Path("docs/guides/CONTACT_DYNAMIC_SUPPORT_REFERENCE_ZOH_BUILD.md")]
    dump(OUT / "run.input.json", inputs)
    dump(OUT / "preregistration.json", dict(
        created_utc=stamp(), plant_runs=1, max_adoptions=4, max_steps=40,
        task_limit_s=2700, review_limit_s=900, utc_daily_limit=24,
        task_limit_count=2, same_root_revision_limit=1,
        physical_pair="0/1", complete_research_items="2/8",
        max_log_bytes=LIMIT, min_free_bytes=512 * 1024**2,
        controller="CRITICAL_DAMPING_NORMAL_AND_SO3_LOCAL", lambda_per_s=10,
        first_reference_command=expected, reference_row_index=0,
        elf_sha256=sha(exe), elf=exe.name, input_sha256=sha(OUT / "run.input.json"),
        check_sha256=sha(OUT / "check.jsonl"), sources={str(p): sha(p) for p in sources},
        pins=pins, input=inputs))
    with (OUT / exe.name).open("xb") as out:
        out.write(exe.read_bytes())
    start = stamp()
    dump(OUT / "run.started.json", dict(start_utc=start, run_number=1,
                                        registration_sha256=sha(OUT / "preregistration.json")))
    t = time.monotonic()
    rc, failure = None, None
    try:
        with (OUT / "actual.jsonl").open("xb") as log, (OUT / "run.input.json").open("rb") as data:
            rc = subprocess.run([exe, "run"], stdin=data, stdout=log,
                                stderr=subprocess.STDOUT, timeout=30,
                                preexec_fn=child_limits).returncode
    except (OSError, subprocess.TimeoutExpired) as err:
        failure = str(err)
    finally:
        raw = OUT / "actual.jsonl"
        report = dict(start_utc=start, finish_utc=stamp(), elapsed_s=time.monotonic() - t,
                      returncode=rc, failure=failure, raw_sha256=sha(raw) if raw.exists() else None)
        dump(OUT / ("run.finished.json" if rc == 0 else "run.failed.json"), report)


if __name__ == "__main__":
    main()
