"""Verify frozen provenance and execute exactly one registered offline pair."""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import resource
import shutil
import subprocess
import sys
import time

from negative_test import test

HERE = Path(__file__).parent
PAIR = Path("build/contact_window_rl_interface_20261201/portable-runtime/pair")
JOINT = Path("build/contact_dynamic_joint_first_touch_witness_20261201/evaluation")
SIGNED = Path("build/contact_dynamic_signed_crossing_20261201")
OUT = Path("build/contact_dynamic_causal_pair_20261201")
ARMS = ("CENTER_RELATIVE", "CONTACT_POINT")
LIMIT = 16 * 1024**2


def load(path):
    return json.loads(path.read_text())


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, data):
    with path.open("x") as output:
        json.dump(data, output, indent=2, sort_keys=True, allow_nan=False)
        output.write("\n")
        output.flush()
        import os
        os.fsync(output.fileno())


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def budget(out):
    need(datetime.now(timezone.utc).strftime("%Y-%m-%d") == "2026-12-01", "UTC_DAY")
    need(shutil.disk_usage(out).free >= 512 * 1024**2, "INSUFFICIENT_DISK")
    used = sum(p.stat().st_size for p in out.rglob("*") if p.is_file())
    need(used < LIMIT, "EVIDENCE_LIMIT")
    return LIMIT - used


def frozen_inputs():
    frozen = load(PAIR / "frozen_input.json")
    prior_inputs = load(JOINT / "inputs.json")["arms"]
    old_pair = {x["arm"]: x for x in load(PAIR / "pair.json")}
    result = {}
    for arm in ARMS:
        archive = rows(PAIR / f"{arm}.jsonl")
        need(archive[0]["request"] == frozen, f"{arm} INIT_MISMATCH")
        final = archive[-1]
        frozen_final = {k: v for k, v in final.items() if k != "trace"}
        need(frozen_final == old_pair[arm]["terminal"] and old_pair[arm]["process_rc"] == 0 and
             final["status"] == "TIMEOUT" and final["decision_time_abs_s"] == 1002 and
             final["first_contact"] is None and final["contacted"] is False and
             [final["dwell_100ms"], final["dwell_1s"]] == ["NOT_OBSERVED"] * 2,
             f"{arm} OLD_OUTCOME")
        trace = final["trace"]
        tasks = [x for x in trace if x["kind"] == "TASK"]
        adopted = [x for x in tasks if "witness_u0" in x]
        need(len(adopted) == 18 and [x["time_s"] for x in adopted] ==
             [1000 + k * .05 for k in range(2, 20)] and
             all(x["applied"] == x["witness_u0"] for x in adopted), f"{arm} OLD_ADOPTIONS")
        last, handoff = adopted[-1], tasks[-1]
        prior = prior_inputs[arm]
        capture = next(x for x in trace if x["kind"] == "CAPTURE_ADOPTION")
        need(last["actual_after"] == prior["actual_state"] and
             last["applied"] == prior["previous"] == handoff["previous_control"] == capture["previous"]
             and prior["previous_identity"] == handoff["previous_identity"] ==
             capture["previous_identity"] == "TERMINAL_U0:19" and
             last["time_s"] == prior["previous_adopted_abs_s"] == handoff["previous_adopted_s"] ==
             1000.95 and handoff["time_s"] == capture["time_s"] == 1001 and
             handoff["owner_terminal_eligible"] is False and
             handoff["actual_metrics"] == prior["archived_tc_metrics"] and
             prior["old_outcome"] == final["status"], f"{arm} TC_HANDOFF")
        candidate_path = SIGNED / f"{arm}.candidate.json"
        old_path = JOINT / f"{arm}.candidate.json"
        candidate, baseline = load(candidate_path), load(old_path)
        u, old_u = candidate["controls"], baseline["controls"]
        need(candidate["arm"] == arm and candidate["status"] == "SEALED" and
             candidate["prior_sha256"] == digest(old_path) and
             candidate["inputs_sha256"] == digest(JOINT / "inputs.json") and
             len(u) == len(old_u) == 16 and all(len(v) == 4 for v in u) and
             u[:-1] == old_u[:-1] and u[-1][1:] == old_u[-1][1:] and
             old_u[-1][0] == candidate["old_thrust_N"] and
             u[-1][0] - old_u[-1][0] == candidate["delta_thrust_N"], f"{arm} SEALED_SEQUENCE")
        result[arm] = {
            "arm": arm, "epoch": frozen["epoch"], "epoch_origin_s": frozen["epoch_origin_s"],
            "tc_abs_s": frozen["precontact_terminal_time_abs_s"],
            "mission_deadline_abs_s": frozen["mission_deadline_abs_s"],
            "control_units": ["N", "rad/s", "rad/s", "rad/s"],
            "scene": frozen["scene"], "target_offset_deck_m": frozen["target_offset_deck_m"],
            "actual_state": last["actual_after"], "old_outcome": final["status"],
            "previous": {"identity": prior["previous_identity"], "u": last["applied"],
                         "epoch": frozen["epoch"], "sequence": 19, "adopted_abs_s": last["time_s"]},
            "schedule": [
                {"epoch": frozen["epoch"], "sequence": i + 20, "time_abs_s": 1001 + i * .05,
                 "identity": f"SEALED_FIXED:{i+20}",
                 "old_id": f"SEALED_FIXED:{i+19}" if i else prior["previous_identity"], "u": v}
                for i, v in enumerate(u)
            ],
        }
    return result


def check_inputs(out, inputs):
    runner = out / "runner"
    for data in inputs.values():
        subprocess.run([runner, "check"], input=json.dumps(data), text=True, check=True, timeout=5)
    test(runner, inputs[ARMS[0]])


def main():
    mode, target = sys.argv[1:]
    out = Path(target)
    need(out == OUT and mode in ("preflight", "seal"), "STAGE_PATH_OR_MODE")
    budget(out)
    subprocess.run(["sha256sum", "-c", "--quiet", HERE / "pins.sha256"], check=True, timeout=10)
    inputs = frozen_inputs()
    check_inputs(out, inputs)
    provenance = {str(p): digest(p) for p in sorted(HERE.iterdir()) if p.is_file()}
    prereg = {"inputs": inputs, "runner_sha256": digest(out / "runner"),
              "sources_sha256": provenance, "start_date_utc": "2026-12-01",
              "upstream_remote_verified_sha": "01bb7d54d836d1031b94b302692fc0a8932dbd4d"}
    if mode == "preflight":
        write(out / "preflight.json", prereg)
        return
    need(load(out / "preflight.json") == prereg, "PREFLIGHT_IDENTITY_MISMATCH")
    started = datetime.now(timezone.utc).isoformat()
    write(out / "pair.started.json", dict(prereg, started_utc=started))
    clock = time.monotonic()
    for arm in ARMS:
        stdout, stderr = out / f"{arm}.jsonl", out / f"{arm}.stderr"
        details = {"arm": arm, "started_utc": datetime.now(timezone.utc).isoformat()}
        try:
            remaining = budget(out)
            resource.setrlimit(resource.RLIMIT_FSIZE, (remaining // 4, resource.RLIM_INFINITY))
            with stdout.open("x") as stream, stderr.open("x") as errors:
                result = subprocess.run([out / "runner", "run"], input=json.dumps(inputs[arm]),
                                        text=True, stdout=stream, stderr=errors, timeout=30)
            details["process_rc"] = result.returncode
        except (OSError, ValueError, subprocess.TimeoutExpired) as error:
            details["execution_failure"] = str(error)
        details["pair_elapsed_s"] = time.monotonic() - clock
        details["files"] = {p.name: digest(p) for p in (stdout, stderr) if p.exists()}
        write(out / f"{arm}.receipt.json", details)
    write(out / "pair.finished.json", {"elapsed_s": time.monotonic() - clock,
                                       "finished_utc": datetime.now(timezone.utc).isoformat()})
    budget(out)


if __name__ == "__main__":
    main()
