"""Read-only reconstruction of the two frozen registrations and Pair 1 trace."""
import argparse
import ast
from collections import Counter
import copy
from fractions import Fraction
import hashlib
import io
import json
import math
from pathlib import Path
import subprocess
import sys
import tarfile
import zlib

HERE = Path(__file__).resolve().parent
ARCHIVE = "build/contact_dynamic_causal_pair_20261201/"
SERIES = "mpc_dynamic_ab_20261203/"
COMMIT = "4d36aee40d6bfc7286c7c00e1fed10723518aca4"
DELIVERY = COMMIT + ":experiments/" + SERIES + "pair-1/"
TEST = "src/aruco_precision_landing_cpp/test/"
MODEL = "src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json"
SPEC = SERIES + "pairs/pair-{}/spec.json"
ARMS = ("A", "B")
LOW = (0., -1.5, -1.5, -1.5)
HIGH = (30., 1.5, 1.5, 1.5)
SLEW = (3., .15, .15, .15)
IMPACT_CAPS = (.1, .005, .02)
ALLOWANCE = 1e-10
CAP = 8 << 20


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def descriptor(raw):
    return {"bytes": len(raw), "sha256": digest(raw)}


def finite(values, length):
    require(len(values) == length and
            all(type(v) in (int, float) and math.isfinite(v) for v in values),
            f"expected {length} finite numeric components")
    return values


def load_inputs(root, management, delivery, adapter):
    data = {}
    for line in (HERE / "inputs.sha256").read_text().splitlines():
        wanted, name = line.split("  ", 1)
        scope, path = name.split(":", 1)
        if scope == "delivery":
            raw = subprocess.check_output(
                ["git", "-C", delivery, "cat-file", "blob", DELIVERY + path], timeout=10,
                env={"PATH": "/usr/bin:/bin", "GIT_CONFIG_NOSYSTEM": "1",
                     "GIT_CONFIG_GLOBAL": "/dev/null", "GIT_NO_LAZY_FETCH": "1",
                     "GIT_ALLOW_PROTOCOL": ""})
        elif scope == "adapter":
            raw = adapter.read_bytes()
        else:
            base = {"root": root, "management": management}[scope]
            raw = (base / path).read_bytes()
        require(digest(raw) == wanted, f"input SHA-256 mismatch: {name}")
        data[name] = raw
    return data


def frozen_adapter(raw, archive):
    # Compile only the hash-verified read/encode call graph. No adapter module import or CLI.
    names = {"require", "raw_hash", "strict_json", "pinned", "inputs", "encode"}
    tree = ast.parse(raw)
    recorded_files, = [ast.literal_eval(node.value) for node in tree.body
                       if isinstance(node, ast.Assign) and any(
                           isinstance(t, ast.Name) and t.id == "FILES" for t in node.targets)]
    tree.body = [node for node in tree.body
                 if isinstance(node, ast.FunctionDef) and node.name in names]
    require({node.name for node in tree.body} == names, "read-only adapter functions missing")
    scope = dict(ARCHIVE=archive, FILES=recorded_files, copy=copy,
                 math=math, hashlib=hashlib, json=json)
    exec(compile(tree, "frozen permit.py (read-only functions)", "exec"), scope)
    return scope


def project(request, previous):
    finite(request, 4)
    finite(previous, 4)
    values = []
    for req, old, low, high, step in zip(request, previous, LOW, HIGH, SLEW):
        require(low <= old <= high, "previous command outside frozen box")
        value = min(max(req, max(low, old-step)), min(high, old+step))
        if abs(value-old) > step:
            value = math.nextafter(value, old)
        require(low <= value <= high and abs(value-old) <= step, "frozen projection invalid")
        values.append(value)
    return values


def difference(u, v):
    return [a-b for a, b in zip(u, v)]


def adoption_differences(actual, request, previous):
    projected = project(request, previous)
    return {"conditional_projection": projected, "actual_minus_request": difference(actual, request),
            "projection_minus_request": difference(projected, request),
            "actual_minus_projection": difference(actual, projected)}


def schedule(preflight, encoded, prereg, arm, spec):
    previous = preflight["previous"]
    result = []
    require(len(encoded["schedule"]) == len(preflight["schedule"]) == 16, "schedule size")
    for tick, (original, row) in enumerate(zip(preflight["schedule"], encoded["schedule"])):
        key = {k: original[k] for k in ("time_abs_s", "epoch", "identity", "old_id", "sequence")}
        require(key == {k: row[k] for k in key} and key == {
            "time_abs_s": spec["start_abs_s"] + tick*spec["control_tick_s"],
            "epoch": preflight["epoch"], "identity": f"SEALED_FIXED:{20+tick}",
            "old_id": previous["identity"], "sequence": 20+tick}, "schedule key mismatch")
        biased = arm == "B" and prereg["first_tick"] <= tick <= prereg["last_tick"]
        request = original["u"].copy()
        if biased:
            request[1] += prereg["roll_rate_bias_rad_s"]
        projected = project(request, previous["u"])
        require(projected == row["u"], "static projection disagrees with frozen bytes")
        result.append({**key, "tick": tick, "unbiased_preflight_u": original["u"],
                       "request": request, "projection": projected,
                       "projection_minus_request": difference(projected, request),
                       "registered_roll_bias_rad_s": prereg["roll_rate_bias_rad_s"] if biased else 0.,
                       "predecessor": previous["u"], "predecessor_time_abs_s": previous.get(
                           "time_abs_s", preflight["previous"]["adopted_abs_s"]),
                       "request_source": [f"/inputs/CENTER_RELATIVE/schedule/{tick}/u",
                                          "/prereg/roll_rate_bias_rad_s" if biased else None]})
        previous = row
    return result


def decode_trace(raw, parse, limit):
    stream = zlib.decompressobj(16 + zlib.MAX_WBITS)
    opened = stream.decompress(raw, limit + 1)
    require(len(opened) <= limit and stream.eof and not stream.unused_data and
            not stream.unconsumed_tail and opened.endswith(b"\n"),
            "UNKNOWN: incomplete, oversized or trailing gzip/JSONL data")
    rows = [(line, parse(record)) for line, record in enumerate(opened.splitlines(), 1)]
    require(len(rows) >= 2 and rows[0][1]["kind"] == "START" and
            rows[-1][1]["kind"] == "END" and
            all(r["kind"] not in ("START", "END") for _, r in rows[1:-1]),
            "UNKNOWN: missing or duplicate START/END")
    return opened, rows


def match_adopt(expected_context, observed_context, expected, row, previous):
    keys = ("time_abs_s", "epoch", "identity", "old_id", "sequence")
    require(expected_context == observed_context, "cross-pair, cross-arm or cross-episode adoption")
    require(all(row[k] == expected[k] for k in keys) and
            row["source_epoch"] == expected["epoch"] and
            row["source"] == expected["identity"].split(":")[0],
            "adoption clock, source or identity mismatch")
    require(row["old_id"] == previous["identity"] and row["old"] == previous["u"],
            "wrong observed adoption predecessor")
    require(row["u"] == project(row["u"], previous["u"]), "adoption violates frozen box/slew")


def unmatched_adoption(end, expected_time):
    if end is not None and end["reason"] == "ADOPTION_REJECTED" and end["time_abs_s"] == expected_time:
        return "NOT_ADOPTED"
    return "UNKNOWN"


def margin_status(value, low=None, high=None, error=None, strict_upper=False):
    if error is None:
        return "UNKNOWN"
    e_low, e_high = finite(error, 2)
    require(e_low <= e_high, "reversed error interval")
    left = Fraction(value) + Fraction(e_low)
    right = Fraction(value) + Fraction(e_high)
    within_low = low is None or left >= low
    within_high = high is None or (right < high if strict_upper else right <= high)
    return "PASS" if within_low and within_high else "NOT_GUARANTEED"


def gate(name, value, low=None, high=None, *, unit, source, strict_upper=False):
    status = margin_status(value, low, high, (0, 0), strict_upper)
    return dict(name=name, value=value, unit=unit, source=source,
                threshold=[low, high], strict_upper=strict_upper,
                lower_margin=None if low is None else value-low,
                upper_margin=None if high is None else high-value,
                original_point="PASS" if status == "PASS" else "OBSERVED_VIOLATION",
                error_bound=None, error_bound_source=None,
                propagation="[value+eL,value+eU] subset of original gate",
                robust=margin_status(value, low, high, None, strict_upper))


def normalized_gate(name, value, source):
    result = gate(name, value, 0., unit="1", source=source)
    # The recorded evaluator allowance is specific to sample comparison.
    result.update(sample_comparison_allowance=ALLOWANCE,
                  sample_comparison_margin=value+ALLOWANCE,
                  original_point="PASS" if value >= -ALLOWANCE else "OBSERVED_VIOLATION")
    return result


def window_status(gates):
    statuses = [g["robust"] for g in gates]
    if "NOT_GUARANTEED" in statuses:
        return "NOT_GUARANTEED"
    return "PASS" if statuses and all(s == "PASS" for s in statuses) else "UNKNOWN"


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return (y*w-z*v, z*u-x*w, x*v-y*u)


def impact_proxies(event, preflight, model):
    amplitude, rate, phase = preflight["scene"]["roll"]
    roll = amplitude * math.sin(rate * event["time_epoch_s"] + phase)
    normal = (0., math.sin(roll), -math.cos(roll))
    qw, qx, qy, qz = event["left"]["packed"][6:10]
    qi = (-qx, -qy, -qz)
    t = [2*x for x in cross(qi, normal)]
    body_normal = [x+qw*y+z for x, y, z in zip(normal, t, cross(qi, t))]
    inertia = model["inertia_com_body_kgm2"]
    require(all(inertia[i][j] == 0 for i in range(3) for j in range(3) if i != j),
            "expected frozen diagonal inertia")
    result = []
    for point, vn in zip(model["support_points_body_m"], event["metrics"]["vn_mps"]):
        arm = difference(point, model["r_bg_body_m"])
        lever = cross(arm, body_normal)
        mass = 1/(1/model["mass_kg"] + math.fsum(x*x/inertia[i][i] for i, x in enumerate(lever)))
        root = math.hypot(vn, model["smooth_positive_epsilon_mps"])
        close = (root-vn)/2
        rest = model["restitution"]
        result.append((mass, (1+rest)*mass*close, mass*close**2/2, (root+vn)/2+rest*close))
    return body_normal, result


def first_touch(line, step, adopted, preflight, model):
    event = step["event"]
    metrics = event["metrics"]
    path = finite(metrics["path39"], 39)
    terminal = finite(metrics["terminal42"], 42)
    vn = finite(metrics["vn_mps"], 4)
    vt = finite(metrics["vt_mps"], 4)
    gaps = finite(metrics["gap_m"], 4)
    foot = event["foot"]
    require(type(foot) is int and 0 <= foot < 4 and
            event["left"]["contacted"] is False and step["before"]["contacted"] is False and
            step["next_or_trial"]["contacted"] is True and
            step["event_provenance"] == "ORIGINAL_EVALUATOR_EVENT" and
            step["start_abs_s"] < event["time_abs_s"] <= step["end_abs_s"] and
            event["time_abs_s"] == preflight["epoch_origin_s"] + event["time_epoch_s"] and
            event["left"]["packed"][10:13] == adopted["u"][1:],
            "unbound accepted event left state")
    normal, proxies = impact_proxies(event, preflight, model)
    proxy_names = ("normal_impulse", "incident_energy", "separating_speed")
    proxy_units = ("N s", "J", "m/s")
    gates = [normalized_gate("terminal42", min(terminal), "/event/metrics/terminal42"),
             gate("first_foot_gap", gaps[foot], high=0., unit="m",
                  source=f"/event/metrics/gap_m/{foot}"),
             gate("first_foot_closing", vn[foot], high=0., unit="m/s",
                  source=f"/event/metrics/vn_mps/{foot}", strict_upper=True)]
    for i in range(5*foot+1, 5*foot+5):
        gates.append(gate("first_foot_footprint", path[i], 0., unit="1",
                          source=f"/event/metrics/path39/{i}"))
    for i, (key, unit, cap) in enumerate(zip(proxy_names, proxy_units, IMPACT_CAPS)):
        margin = terminal[39+i]
        gates.append(gate("terminal42_nominal_point_" + key, cap*(1-margin),
                          high=cap, unit=unit, source=f"/event/metrics/terminal42/{39+i}"))
    feet = []
    for i, (mass, *values) in enumerate(proxies):
        velocity = [
            gate("normal_speed", vn[i], -.05, .02, unit="m/s", source=f"/event/metrics/vn_mps/{i}"),
            gate("tangential_speed", vt[i], high=.15, unit="m/s", source=f"/event/metrics/vt_mps/{i}")]
        require(math.isclose(terminal[24+2*i], velocity[0]["lower_margin"]/.05, abs_tol=1e-14)
                and math.isclose(terminal[25+2*i], velocity[0]["upper_margin"]/.05, abs_tol=1e-14)
                and math.isclose(terminal[32+i], 1-(vt[i]/.15)**2, abs_tol=1e-14),
                "velocity fields disagree with frozen terminal42 rows")
        impact = [gate(key, value, high=cap, unit=unit,
                       source=[f"/event/metrics/vn_mps/{i}", "/event/left/packed/6:10",
                               "/inputs/CENTER_RELATIVE/scene/roll", "/event/time_epoch_s",
                               f"/model/support_points_body_m/{i}"])
                  for key, value, cap, unit in zip(proxy_names, values, IMPACT_CAPS, proxy_units)]
        feet.append(dict(foot=i, effective_mass_kg=mass, velocity=velocity, impact=impact))
    all_gates = gates + [g for p in feet for g in p["velocity"] + p["impact"]]
    spread = max(gaps) - min(gaps)
    return dict(line=line, held_adopt_line=adopted["line"], held_identity=step["identity"],
                held_u=step["u"], event=event, event_provenance=step["event_provenance"],
                normal_body_frd=normal, original_gates=gates, feet=feet,
                first_foot_impact_status=point_status(feet[foot]["impact"]),
                four_foot_impact_status=point_status([g for p in feet for g in p["impact"]]),
                observed_point_status=point_status(all_gates), robust=window_status(all_gates),
                support_geometry_necessary_only=gate("gap_spread_4mm", spread, high=.004, unit="m",
                                                     source="/event/metrics/gap_m"))


def point_status(gates):
    return ("PASS" if all(g["original_point"] == "PASS" for g in gates)
            else "OBSERVED_VIOLATION")


def forecast_attempt(row=None):
    missing = ("ADOPT.u" if row is None else "ADOPT.forecast_available_abs_s"
               if row["forecast_available_abs_s"] is None else "forecast_publication.publication_id")
    request_missing = (
        "ADOPT.request" if row and row["source"] == "SYNTHETIC_CAPTURE" else None)
    effect = {"ADOPT.u": "no observed control; stop joint pairing",
              "ADOPT.forecast_available_abs_s": "no causal forecast availability; stop publication pairing",
              "forecast_publication.publication_id": "availability alone does not bind a publication"}
    return dict(first_forecast_block=missing, first_joint_missing_field=request_missing or missing,
                publication_pairs=0, independent_target_pairs=0,
                same_semantics_event_pairs=0, joint_pairs=0,
                command_request_first_missing_field=request_missing,
                availability_abs_s=row["forecast_available_abs_s"] if row else None,
                independent_observation_search="STOPPED_AT_UPSTREAM_BINDING",
                effect=effect[missing], residuals=None, robust_status="UNKNOWN")


def sampled_path(line, row):
    margins = finite(row["metrics"]["path39"], 39)
    index = margins.index(min(margins))
    return line, index, margins[index]


def support(steps, event, end):
    if event is None:
        return {"100ms": "NOT_OBSERVED", "1s": "NOT_OBSERVED", "continuous": "UNKNOWN"}
    t0 = event["event"]["time_abs_s"]
    changes, ever_loaded = [], set()
    last_loaded, first_rebound, first_all_four = [], None, None
    quiet = []
    for line, row in steps:
        if not row["next_or_trial"]["contacted"]:
            continue
        metrics = row["metrics"]
        loaded = [i for i, force in enumerate(metrics["fn_model_n"]) if force > 0.]
        require(len(loaded) == metrics["loaded_feet"], "inconsistent recorded foot load")
        ever_loaded.update(loaded)
        if loaded != last_loaded:
            changes.append([line, row["end_abs_s"], loaded])
            last_loaded = loaded
        if first_all_four is None and len(loaded) == 4:
            first_all_four = [line, row["end_abs_s"]]
        if (first_rebound is None and not loaded and min(metrics["gap_m"]) > 1e-7
                and max(metrics["vn_mps"]) > 0.):
            first_rebound = [line, row["end_abs_s"]]
        for t, ok in row["quiet_points"]:
            require(t0 <= t <= row["end_abs_s"] + 1e-12 and
                    (not quiet or quiet[-1][0] <= t) and ok in (None, False, True),
                    "invalid quiet point chronology")
            quiet.append((t, ok))
    longest, first = 0., None
    for t, ok in quiet:
        if ok is True:
            first = t if first is None else first
            longest = max(longest, t-first)
        else:
            first = None
    coverage = end["time_abs_s"] - t0

    def dwell(target):
        if coverage + ALLOWANCE < target:
            return "NOT_OBSERVED"
        return "OBSERVED" if longest + ALLOWANCE >= target else "NOT_MET"

    return {"100ms": dwell(.1), "1s": dwell(1.), "continuous": "UNKNOWN",
            "coverage_s": coverage, "quiet_samples": len(quiet),
            "false_quiet_samples": sum(q is False for _, q in quiet),
            "longest_sampled_quiet_s": longest, "ever_loaded_feet": sorted(ever_loaded),
            "loaded_transitions": changes, "first_rebound": first_rebound,
            "first_all_four_loaded": first_all_four}


def audit_trace(rows, context, preflight, fixed, spec, model):
    start_line, start = rows[0]
    end_line, end = rows[-1]
    previous = {"line": start_line, **preflight["previous"]}
    tc, tick, dt, deadline = (spec[k] for k in ("start_abs_s", "control_tick_s",
                                               "plant_step_s", "deadline_abs_s"))
    state = start["state"]
    expected_state = preflight["actual_state"]
    require(start["arm"] == spec["prereg"]["baseline"] and start["time_abs_s"] == tc and
            start["previous_identity"] == previous["identity"] and start["previous"] == previous["u"]
            and state["contacted"] is False and state["packed"] == [
                value for key in ("p_com_ned_m", "v_com_ned_mps", "quaternion_wxyz",
                                  "omega_body_frd_radps") for value in expected_state[key]],
            "START does not bind archived handoff")
    records, steps, per_tick_path = [], [], []
    touched, event = None, None
    seen = set()
    last, substeps = tc, 10
    for line, row in rows[1:-1]:
        kind = row["kind"]
        if kind == "ADOPT":
            i = len(records)
            now = tc + i*tick
            capture = state["contacted"]
            require(substeps == 10 and last == now and now < deadline and row["before"] == state
                    and row["created_abs_s"] == now and (not capture or event is not None),
                    "UNKNOWN: missing or invalid adoption boundary")
            key = fixed[i] if not capture and i < len(fixed) else {
                "time_abs_s": now, "epoch": preflight["epoch"],
                "identity": f"SYNTHETIC_CAPTURE:{20+i}", "sequence": 20+i,
                "old_id": previous["identity"]}
            require(capture or i < len(fixed), "airborne adoption after fixed sequence")
            # A fixed schedule is arm-indexed by its pin. Capture uses the accepted event and
            # the same trace's latest adoption, including the first handoff from SEALED_FIXED.
            match_adopt(key.get("context", context), context, key, row, previous)
            identity_key = tuple(row[k] for k in ("time_abs_s", "epoch", "identity", "old_id"))
            require(identity_key not in seen, "duplicate adoption key")
            seen.add(identity_key)
            old = previous
            previous = dict(line=line, identity=row["identity"], u=row["u"], adopted_abs_s=now)
            record = dict(tick=i, line=line, time_abs_s=now, epoch=row["epoch"], identity=row["identity"],
                          old_id=row["old_id"], source=row["source"], actual=row["u"],
                          previous_adopt_line=old["line"], previous_time_abs_s=old["adopted_abs_s"],
                          previous_actual=row["old"], observed_status="ADOPTED",
                          actual_pointer="/u", predecessor_pointer="/old",
                          forecast_attempt=forecast_attempt(row))
            if capture:
                require(row["state"] == state, "capture must preserve actual state across adoption")
                record.update(request=None, request_source=None, accepted_event_line=touched,
                              frozen_projection=None, conditional_projection=None, projection_minus_request=None,
                              actual_minus_request=None, actual_minus_projection=None)
            else:
                require(row["state"] == {"contacted": False, "packed": state["packed"][:10]+row["u"][1:]},
                        "fixed adoption state does not match adopted ideal rate")
                errors = adoption_differences(row["u"], key["request"], row["old"])
                record.update(request=key["request"], request_source=key["request_source"],
                              frozen_projection=key["projection"],
                              registered_roll_bias_rad_s=key["registered_roll_bias_rad_s"], **errors)
                record["adopt_path39"] = finite(row["metrics"]["path39"], 39)
            records.append(record)
            per_tick_path.append([] if capture else [sampled_path(line, row)])
            state, substeps = row["state"], 0
            continue

        require(kind == "STEP" and records and substeps < 10, "UNKNOWN: nonaccepted or missing STEP")
        adopt = records[-1]
        i = adopt["tick"]
        now = adopt["time_abs_s"]
        expected_end = tc+(i+1)*tick if substeps == 9 else now+(substeps+1)*dt
        require(row["identity"] == adopt["identity"] and row["u"] == adopt["actual"] and
                row["old"] == adopt["previous_actual"] and row["before"] == state and
                row["start_abs_s"] == last and row["end_abs_s"] == expected_end and
                row["start_epoch_s"] == now-preflight["epoch_origin_s"]+substeps*dt and
                row["dt_s"] == dt and not row["failure"], "UNKNOWN: STEP is not bound to held adoption")
        if row["event"] is not None:
            require(event is None, "repeated first-touch event")
            event = first_touch(line, row, previous, preflight, model)
            touched = line
        else:
            require(row["event_provenance"] is None and
                    state["contacted"] == row["next_or_trial"]["contacted"], "unobserved contact transition")
        state = row["next_or_trial"]
        if not state["contacted"]:
            per_tick_path[-1].append(sampled_path(line, row))
        steps.append((line, row))
        last, substeps = expected_end, substeps+1

    require(end["time_abs_s"] == last and end["identity"] == previous["identity"] and
            end["state"] == state and substeps == 10 and end["landing_success"] is None,
            "UNKNOWN: missing accepted rows before END")
    reason = end["reason"]
    if reason == "ORIGINAL_DEADLINE":
        require(last == deadline, "UNKNOWN: incomplete deadline coverage")
    elif reason == "FIXED_SEQUENCE_EXHAUSTED_NO_CONTACT":
        require(last == tc+len(fixed)*tick and event is None, "UNKNOWN: invalid no-touch boundary")
    else:
        require(unmatched_adoption(end, tc+len(records)*tick) == "NOT_ADOPTED",
                "UNKNOWN: termination does not establish adoption or complete coverage")

    start_min = sampled_path(start_line, start)
    for record, samples in zip(records, per_tick_path):
        if samples:
            line, index, value = min(samples, key=lambda p: p[2])
            record["held_path39"] = {
                "samples": len(samples), "lines": [p[0] for p in samples], "min_line": line,
                "gate": normalized_gate("path39", value, f"/metrics/path39/{index}")}
        if event:
            phase = ("POSTCONTACT" if record["source"] == "SYNTHETIC_CAPTURE" else
                     "HELD_AT_FIRST_TOUCH" if record["line"] == event["held_adopt_line"] else
                     "EARLIER_SAME_ARM")
            record["event_gate_link"] = dict(relation=phase, line=touched)
        else:
            record["event_gate_link"] = dict(relation="NOT_OBSERVED", end_line=end_line)
        record["joint_inference"] = "UNKNOWN"
    if reason == "ADOPTION_REJECTED":
        records.append(dict(tick=len(records), time_abs_s=last, observed_status="NOT_ADOPTED",
                            end_line=end_line, forecast_attempt=forecast_attempt()))

    return dict(context=context, start_line=start_line, start_previous=preflight["previous"],
                start_path39_min=dict(index=start_min[1], value=start_min[2]),
                end=dict(line=end_line, time_abs_s=last, identity=end["identity"], reason=reason),
                adoptions=records, first_touch_status="OBSERVED" if event else "NOT_OBSERVED",
                first_touch=event, support=support(steps, event, end),
                accepted_steps=len(steps), record_kinds=dict(Counter(r["kind"] for _, r in rows)))


def crosscheck_supplement(supplement, arm, rows, sha):
    paths = ("time_abs_s", "created_abs_s", "forecast_available_abs_s", "source", "sequence")
    expected = [[line, *(row[k] for k in paths), row["state"]["contacted"],
                 *(row["metrics"][k] for k in ("gap_m", "vn_mps", "vt_mps"))]
                for line, row in rows if row["kind"] == "ADOPT"]
    require(supplement["arms"][arm]["sha256"] == sha and
            supplement["arms"][arm]["rows"] == expected, "supplement/trace crosscheck mismatch")
    return len(expected)


def crosscheck_touch(observations, arm, trace):
    original = observations["first_touch_gates"][arm]
    touch = trace["first_touch"]
    if touch is None:
        require(original["first_touch"] == "NOT_OBSERVED", "supplement event discrepancy")
        return
    ev = touch["event"]
    require((original["step_line"], original["foot"], original["event_abs_s"],
             original["measured_vn_mps"], original["measured_vt_mps"]) ==
            (touch["line"], ev["foot"], ev["time_abs_s"], ev["metrics"]["vn_mps"],
             ev["metrics"]["vt_mps"]), "supplement event discrepancy")
    for expected, foot in zip(original["per_foot_impact_proxies"], touch["feet"]):
        keys = ("impulse_proxy_ns", "energy_proxy_j", "separating_speed_proxy_mps")
        require(all(math.isclose(expected[k], gate["value"], abs_tol=1e-15)
                    for k, gate in zip(keys, foot["impact"])), "supplement impact discrepancy")


def reconstruct(root, data, specs, source_bindings):
    archived = source_bindings["preflight"]
    baseline = archived["inputs"]["CENTER_RELATIVE"]
    adapter_raw = data["adapter:permit.py"]
    adapter = frozen_adapter(adapter_raw, root / ARCHIVE)
    encode, parse = adapter["encode"], adapter["strict_json"]
    pairs = {}
    for pair, spec in specs.items():
        prereg_name = f"{TEST}t3_dynamic_contact_pair_{pair}_offline/pair-permit.json"
        prereg_raw = data["root:" + prereg_name]
        prereg = parse(prereg_raw)
        require(spec["pair"] == prereg["pair"] == pair and spec["prereg_path"] == prereg_name and
                digest(prereg_raw) == spec["prereg_sha256"] and prereg == spec["prereg"] and
                (prereg["scene"], prereg["seed"], prereg["baseline"], prereg["policy"]) ==
                (baseline["scene"]["id"], baseline["scene"]["seed"], baseline["arm"], "early_roll_rate_bias"),
                f"pair-{pair} preregistration binding")
        require(spec["historical_files"] == adapter["FILES"] and
                archived["runner_sha256"] == spec["program_sha256"]
                and digest(adapter_raw) == spec["adapter_sha256"] and
                digest(encode({k: v for k, v in spec.items() if k != "permit_digest"})) ==
                spec["permit_digest"], f"pair-{pair} frozen permit binding")
        inputs = adapter["inputs"](prereg)
        arms = {}
        for arm in ARMS:
            raw = encode(inputs[arm])
            require(digest(raw) == spec["input_sha256"][arm], f"pair-{pair} {arm} input SHA-256 mismatch")
            static = schedule(baseline, inputs[arm], prereg, arm, spec)
            for row in static:
                row["context"] = {"pair": pair, "arm": arm, "scene": prereg["scene"], "seed": prereg["seed"],
                                  "episode": None, "epoch": baseline["epoch"]}
                if pair == 2:
                    row.update(actual=None, observed_status="NOT_OBSERVED",
                               first_touch_status="NOT_OBSERVED", support_status="NOT_OBSERVED",
                               forecast_attempt=forecast_attempt())
            arms[arm] = dict(input=descriptor(raw), schedule=static)
        if pair == 2:
            require((arms["A"]["input"]["bytes"], arms["B"]["input"]["bytes"]) == (4231, 4230),
                    "pair-2 frozen input sizes")
        pairs[pair] = dict(permit_digest=spec["permit_digest"], preregistration=descriptor(prereg_raw),
                           prereg_pointer="/prereg", arms=arms,
                           tick12_b_projection_minus_a_rad_s=arms["B"]["schedule"][12]["projection"][1]
                           - arms["A"]["schedule"][12]["projection"][1])
    return pairs, parse


def frozen_sources(data):
    preflight = json.loads(data["root:" + ARCHIVE + "preflight.json"])
    manifest = json.loads(data["root:" + ARCHIVE + "manifest.json"])
    for name in ("preflight.json", "runner", "source_snapshot.tar.gz", "CENTER_RELATIVE.jsonl",
                 "CONTACT_POINT.jsonl"):
        require(descriptor(data["root:" + ARCHIVE + name]) == manifest["artifacts"][name],
                f"manifest artifact mismatch: {name}")
    sources = {}
    with tarfile.open(fileobj=io.BytesIO(data["root:" + ARCHIVE + "source_snapshot.tar.gz"]),
                      mode="r:gz") as snapshot:
        for name in (MODEL, TEST + "contact_dynamic_causal_pair_offline/runner.cpp",
                     TEST + "contact_postcapture_offline/contact_postcapture_evaluator.cpp",
                     TEST + "contact_window_interface_offline/window_safety.hpp",
                     "src/aruco_precision_landing_cpp/src/terminal_nominal_model.cpp"):
            raw = snapshot.extractfile(name).read()
            recorded = manifest["source_files"][name]
            require(descriptor(raw) == recorded, f"manifest source mismatch: {name}")
            sources[name] = recorded
            if name == MODEL:
                model = json.loads(raw)
    return dict(preflight=preflight, source_files=sources, model=model)


def main(root, management, delivery, adapter_path):
    data = load_inputs(root, management, delivery, adapter_path)
    sources = frozen_sources(data)
    preflight = sources["preflight"]["inputs"]["CENTER_RELATIVE"]
    specs = {i: json.loads(data["management:" + SPEC.format(i)]) for i in (1, 2)}
    require(data["delivery:spec.json"] == data["management:" + SPEC.format(1)],
            "published pair-1 spec differs from management spec")
    for spec in specs.values():
        for name, sha in spec["historical_files"].items():
            require(digest(data["root:" + ARCHIVE + name]) == sha, "historical source pin mismatch")
    pairs, parse = reconstruct(root, data, specs, sources)
    supplement = parse(data["delivery:supplement/window-decisions.json"])
    observations = parse(data["delivery:supplement/observations.json"])
    review = parse(data["delivery:supplement/review.json"])
    review_digest = review["result_digest"]
    require(review_digest ==
            "aac0c56599c4236dea819a30318cb5726b0794c3a15798937558c7aced5c25ab" and review["pair"] == 1,
            "independent review subject mismatch")
    crosschecks = {}
    for arm in ARMS:
        data_key = "delivery:" + arm + "/trace.jsonl.gz"
        ledger_key = "management:" + SERIES + f"ledger/pair-1/{arm}/trace.jsonl"
        opened, rows = decode_trace(data[data_key], parse, specs[1]["output_limits"]["trace.jsonl"])
        require(opened == data[ledger_key], f"{arm} published trace differs from frozen raw ledger")
        sha = digest(opened)
        if arm == "A":
            require(opened == data["root:" + ARCHIVE + "CENTER_RELATIVE.jsonl"], "A historical trace mismatch")
        static = pairs[1]["arms"][arm]["schedule"]
        # The trace schema has no native episode ID. Bind this exact episode through its
        # own ledger object's SHA, permit and arm; do not borrow the other arm's identity.
        for row in static:
            row["context"]["episode"] = digest(data[ledger_key])
        context = dict(pair=1, arm=arm, scene=specs[1]["prereg"]["scene"],
                       seed=specs[1]["prereg"]["seed"], epoch=preflight["epoch"], episode=sha)
        trace = audit_trace(rows, context, preflight, static, specs[1], sources["model"]["model"])
        trace["archive"] = dict(compressed_source=data_key, decompressed=descriptor(opened),
                                line_numbering="one-based LF JSONL", ledger_source=ledger_key,
                                native_episode_id=None, episode_binding_fields=[
                                    "pair", "arm", "permit_digest", "decompressed.sha256"])
        trace["archive"]["adopt_keys"] = sorted({k for _, r in rows if r["kind"] == "ADOPT" for k in r})
        pairs[1]["arms"][arm]["trace"] = trace
        crosschecks[arm] = crosscheck_supplement(supplement, arm, rows, sha)
        crosscheck_touch(observations, arm, trace)

    all_rows = [row for arm in ARMS for row in pairs[1]["arms"][arm]["trace"]["adoptions"]]
    attempts = [r["forecast_attempt"] for r in all_rows]
    a = pairs[1]["arms"]["A"]["trace"]["first_touch"]
    require(a and a["event"]["time_abs_s"] == 1001.7999013725895 and
            a["event"]["foot"] == 0 and a["held_identity"] == "SEALED_FIXED:35",
            "first-touch lookup cue differs from accepted event")
    return dict(
        schema="adoption_error_to_touch_margin", inputs={k: descriptor(v) for k, v in data.items()},
        delivery_git_object_prefix=DELIVERY, frozen_sources=sources["source_files"],
        units=["N", "rad/s FRD roll", "rad/s FRD pitch", "rad/s FRD yaw"],
        pairs=pairs, review_result_digest=review_digest, window_supplement_verified_rows=crosschecks,
        joint_inference=dict(pair1_attempts=len(attempts), pair2_static_attempts=32,
                             pair1_first_joint_missing_fields=dict(Counter(
                                 a["first_joint_missing_field"] for a in attempts)),
                             pair1_first_forecast_blocks=dict(Counter(
                                 a["first_forecast_block"] for a in attempts)),
                             complete_pairs=sum(a["joint_pairs"] for a in attempts),
                             nominal_window="UNKNOWN", robust_window="UNKNOWN",
                             first_missing_gate_bound="same_candidate_error_to_event_time_and_foot_velocity",
                             actual_window_action="NOT_OBSERVED"),
        guardrails=dict(launches=0, episodes=0, solves=0, plant_steps=0, new_samples=0,
                        used_pairs=[1, 3], charged_starts=[2, 6], remaining_starts=4,
                        research_qualification=[2, 8], reachability="UNKNOWN",
                        realtime="NOT_EVALUATED", pair2_dispatch="STOPPED"))


def evidence_rows(result):
    yield {"kind": "sources_and_scope", **{k: v for k, v in result.items() if k != "pairs"}}
    for pair, details in result["pairs"].items():
        yield {"kind": "registration", "pair": pair,
               **{k: v for k, v in details.items() if k != "arms"}}
        for arm, record in details["arms"].items():
            key = {"pair": pair, "arm": arm}
            yield {"kind": "encoded_input", **key, **record["input"]}
            for row in record["schedule"]:
                yield {"kind": "static_schedule", **key, **row}
            if "trace" in record:
                trace = record["trace"]
                yield {"kind": "trace", **key, **{
                    k: v for k, v in trace.items() if k not in ("adoptions", "first_touch")}}
                for row in trace["adoptions"]:
                    yield {"kind": "adoption", **key, **row}
                if trace["first_touch"]:
                    yield {"kind": "first_touch", **key, **trace["first_touch"]}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("management", type=Path, help="frozen build/chatgpt_codex")
    parser.add_argument("delivery", type=Path, help="local publication Git object library")
    parser.add_argument("adapter", type=Path, help="frozen read-only permit.py")
    args = parser.parse_args()
    try:
        result = main(args.root.resolve(), args.management, args.delivery, args.adapter)
        for row in evidence_rows(result):
            print(json.dumps(row, ensure_ascii=False, allow_nan=False, sort_keys=True))
    except (OSError, ValueError, KeyError, zlib.error, subprocess.SubprocessError) as exc:
        sys.exit(f"OFFLINE_EVIDENCE_BLOCKED: {exc}")
