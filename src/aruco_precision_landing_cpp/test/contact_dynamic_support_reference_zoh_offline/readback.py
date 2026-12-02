"""Read-only audit of sealed records, with no model execution."""
import hashlib
import json
import math
from pathlib import Path
import sys

BEGIN = 1.8
DT = .005
SLEW = (3., .15, .15, .15)
LOW = (0., -1.5, -1.5, -1.5)
HIGH = (30., 1.5, 1.5, 1.5)


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def metrics(row, half):
    rho, velocity, load = (row[k] for k in ("rho_m", "relative_mps", "normal_n"))
    require(len(rho) == len(velocity) == len(load) == 4 and
            all(len(v) == 3 for v in rho + velocity + row["force_ned_n"]) and
            all(math.isfinite(v) for vec in rho + velocity + row["force_ned_n"] for v in vec)
            and all(math.isfinite(v) and v >= 0 for v in load), "METRICS")
    out = dict(load_n=sum(load), attitude_rad=math.hypot(*row["attitude_rad"]),
               rate_radps=math.hypot(*row["rate_radps"]), gap_m=max(abs(p[2]) for p in rho),
               normal_mps=max(abs(v[2]) for v in velocity),
               tangent_mps=max(math.hypot(*v[:2]) for v in velocity),
               footprint_margin_m=min(h - abs(v) for p in rho for h, v in zip(half, p)))
    require(all(math.isfinite(v) for v in out.values()), "NONFINITE_METRICS")
    gates = (out["load_n"] >= .02, out["attitude_rad"] <= .10, out["rate_radps"] <= .20,
             out["gap_m"] <= .002, out["normal_mps"] <= .01, out["tangent_mps"] <= .02,
             out["footprint_margin_m"] >= 0)
    require(row["quiet"] is all(gates) and row["loaded_feet"] == sum(f > 0 for f in load)
            and row["separated_feet"] == [p[2] > 0 for p in rho], "ORIGINAL_GATE_PARITY")
    out["violations"] = [name for name, ok in zip(out, gates) if not ok]
    return out


def check_command(row):
    for u, old, req, lo, hi, d in zip(row["u"], row["old"], row["requested"], LOW, HIGH, SLEW):
        require(all(map(math.isfinite, (u, old, req))) and lo <= old <= hi, "COMMAND_FINITE_BOX")
        projected = min(max(req, max(lo, old - d)), min(hi, old + d))
        if abs(projected - old) > d:
            projected = math.nextafter(projected, old)
        require(u == projected and lo <= u <= hi and abs(u - old) <= d, "ADOPTED_PROJECTION")


def check_registration(out):
    regpath = out / "preregistration.json"
    reg = json.loads(regpath.read_bytes())
    started = json.loads((out / "run.started.json").read_bytes())
    require(started["registration_sha256"] == sha(regpath) and started["run_number"] == 1,
            "STARTED_REGISTRATION")
    for files in (reg["pins"], reg["sources"]):
        for name, expected in files.items():
            require(sha(Path(name)) == expected, f"FILE_SHA {name}")
    for name, key in ((reg["elf"], "elf_sha256"), ("run.input.json", "input_sha256"),
                      ("check.jsonl", "check_sha256")):
        require(sha(out / name) == reg[key], f"SEALED_SHA {name}")
    require(json.loads((out / "run.input.json").read_bytes()) == reg["input"], "INPUT_CONTENT")
    checks = [json.loads(line) for line in (out / "check.jsonl").read_bytes().splitlines()]
    m = reg["input"]["model"]
    half = (m["deck_half_length_x_m"], m["deck_half_width_y_m"])
    require(not metrics(checks[0]["metrics"], half)["violations"] and len(checks) == 18
            and all(row["kind"] == "NEGATIVE_CHECK" for row in checks[1:]), "CHECK_RECORDS")
    for key in ("requested", "adoptable"):
        require(max(abs(a - b) for a, b in zip(checks[0][key], reg["first_reference_command"]))
                <= 1e-10, "FIRST_COMMAND_PARITY")
    finished_paths = [p for p in (out / "run.finished.json", out / "run.failed.json") if p.is_file()]
    require(len(finished_paths) == 1, "FINISH_RECEIPT")
    finished = json.loads(finished_paths[0].read_bytes())
    require(finished["start_utc"] == started["start_utc"] and
            finished["raw_sha256"] == sha(out / "actual.jsonl"), "RAW_SHA")
    return reg, finished, half


def audit(out):
    reg, receipt, half = check_registration(out)
    raw = out / "actual.jsonl"
    require(raw.stat().st_size <= reg["max_log_bytes"], "LOG_BUDGET")
    rows = [json.loads(line) for line in raw.read_bytes().splitlines()]
    start = rows[0]
    require(start["kind"] == "START" and start["physical_first_contact"] == "NOT_APPLICABLE",
            "START")
    state = start["state"]
    inp = reg["input"]
    x = inp["state"]
    require(state == dict(packed=x["p"] + x["v"] + x["q"] + x["omega"], contacted=True)
            and start["preset_previous"] == inp["previous"]["u"]
            and start["epoch_s"] == BEGIN and start["absolute_s"] == 1001.8
            and start["deck_half_extent_m"] == list(half), "INITIAL_STATE")
    last = BEGIN
    active = None
    u = start["preset_previous"]
    old = None
    adopted = attempted = accepted = 0
    points = []
    endpoints = []
    stop = None
    bound = None
    for row in rows[1:]:
        kind = row["kind"]
        require(stop is None, "RECORD_AFTER_END")
        if kind == "ADOPT":
            require(attempted == adopted * 10 and adopted < 4 and row["state"] == state
                    and row["old"] == u and row["previous_identity"] == active, "ADOPT_CHAIN")
            check_command(row)
            ident, node = row["identity"], row["node"]
            now = 1000. + (BEGIN + adopted * .05)
            require(row["absolute_s"] == now and abs(row["epoch_s"] - last) <= 1e-12
                    and ident == dict(epoch=inp["epoch"], source_epoch=inp["epoch"],
                                      sequence=36 + adopted, source="LOCAL_ZOH",
                                      created_abs_s=now, adopted_abs_s=now, input_abs_s=now)
                    and node["epoch"] == inp["epoch"] and node["sequence"] == ident["sequence"]
                    and node["source"] == "KNOWN_MOTION_SYNTHETIC_analytic_heave_roll"
                    and node["issued_abs_s"] == node["node_abs_s"] == now, "CAUSAL_IDENTITY")
            m = metrics(row["metrics"], half)
            require(metrics(row["old_metrics"], half) == m, "ADOPT_STATE_ONLY_GATE")
            if adopted == 0:
                points.append((BEGIN, row["metrics"]["quiet"]))
                endpoints.append((BEGIN, m))
            else:
                require(points[-1][1] is row["metrics"]["quiet"], "ADOPT_QUIET_CONTINUITY")
            active, old, u = ident, u, row["u"]
            adopted += 1
        elif kind == "STEP":
            require(0 < adopted <= 4 and attempted < adopted * 10 and row["start_epoch_s"] == last
                    and row["start_abs_s"] == 1000. + last and row["dt_s"] == DT
                    and row["identity"] == active and row["u"] == u and row["old"] == old
                    and row["before"] == state, "STEP_CHAIN")
            attempted += 1
            for point in row["internal"]:
                t, q = point["epoch_s"], point["quiet"]
                require(points[-1][0] < t <= last + DT + 1e-12 and
                        (q is None or type(q) is bool), "INTERNAL_QUIET_ORDER")
                points.append((t, q))
            if row["accepted"]:
                require(not row["first_contact"] and row["precontact_duration_s"] == 0
                        and not row["failure"] and row["next_or_trial"]["contacted"]
                        and len(row["integrals"]) == 13 and all(map(math.isfinite, row["integrals"]))
                        and abs(sum(row["post_dt"]) - DT) <= 1e-14
                        and abs(row["end_epoch_s"] - last - DT) < 1e-12
                        and row["end_abs_s"] == 1000. + row["end_epoch_s"]
                        and row["internal"] and points[-1][0] == row["end_epoch_s"], "ACCEPTED_STEP")
                state, last = row["next_or_trial"], row["end_epoch_s"]
                require(len(state["packed"]) == 13 and all(map(math.isfinite, state["packed"])),
                        "ACCEPTED_STATE")
                if row["metrics"] is not None:
                    m = metrics(row["metrics"], half)
                    endpoints.append((last, m))
                    require(row["metrics"]["quiet"] is points[-1][1], "ENDPOINT_INTERNAL_PARITY")
                accepted += 1
            else:
                require(row["failure"] and row["end_epoch_s"] == last, "FAILED_STEP")
        elif kind == "DWELL_EXCLUSION":
            require(bound is None, "DUPLICATE_BOUND")
            bound = row
        elif kind == "END":
            stop = row
        else:
            raise ValueError(f"RECORD_KIND {kind}")
    require(stop and (stop["adoptions"], stop["attempted"], stop["accepted"], stop["last_epoch_s"])
            == (adopted, attempted, accepted, last) and
            (receipt["returncode"] == 0) == (not stop["failure"]), "END_COUNTERS")
    if not stop["failure"]:
        require((adopted, attempted, accepted, stop["last_abs_s"]) == (4, 40, 40, 1002.),
                "DEADLINE_BUDGET")
    # Exclude any internal points saved from a failed step's unaccepted trial.
    points = [(t, q) for t, q in points if t <= last]
    bad = [t for t, q in points if q is False]
    anchors = [BEGIN] + bad + [last]
    upper = max(math.nextafter(b - a, math.inf) for a, b in zip(anchors, anchors[1:]))
    if bound is not None:
        require(bound["domain_end_epoch_s"] == last and bound["upper_s"] == upper, "EXCLUSION_PARITY")
    segments = []
    start_quiet = previous_quiet = None
    for t, q in points + [(last, None)]:
        if q is True:
            if start_quiet is None:
                start_quiet = t
            previous_quiet = t
        elif start_quiet is not None:
            segments.append([start_quiet, previous_quiet])
            start_quiet = None
    violations = [(t, m["violations"]) for t, m in endpoints if m["violations"]]
    samples = [m for _, m in endpoints]
    result = dict(raw_sha256=sha(raw), adoptions=adopted, attempted_steps=attempted,
                  accepted_steps=accepted, failure=stop["failure"], known_violation_count=len(bad),
                  unknown_sample_count=sum(q is None for _, q in points),
                  first_violation_epoch_s=next(iter(bad), None),
                  first_endpoint_violation=next(iter(violations), None),
                  quiet_sample_count=sum(q is True for _, q in points), quiet_sample_segments_epoch_s=segments,
                  longest_quiet_sample_span_s=max((b - a for a, b in segments), default=0.),
                  exclusion_upper_s=upper, continuous_100ms=("EXCLUDED" if upper < .1 and
                      not stop["failure"] else "UNKNOWN"), one_second_observation="INSUFFICIENT",
                  physical_first_contact="NOT_APPLICABLE", first_touch_rebound="NOT_APPLICABLE",
                  any_total_unload_at_endpoint=any(m["load_n"] == 0 for m in samples),
                  any_foot_unload_at_endpoint=any(r["metrics"]["loaded_feet"] < 4 for r in rows
                                                 if r.get("metrics") and r["kind"] in {"ADOPT","STEP"}),
                  physical_pair="0/1", complete_research_items="2/8")
    if samples:
        result["endpoint_extrema"] = {k: [min(m[k] for m in samples), max(m[k] for m in samples)]
                                     for k in samples[0] if k != "violations"}
    return result


if __name__ == "__main__":
    print(json.dumps(audit(Path(sys.argv[1])), indent=2, allow_nan=False))
