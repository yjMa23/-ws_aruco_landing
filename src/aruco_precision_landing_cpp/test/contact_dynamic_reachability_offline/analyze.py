"""Read-only reconstruction of the frozen dynamic contact pair."""
import argparse
import csv
import hashlib
import json
import math
import tarfile
from pathlib import Path

ARMS = ("CENTER_RELATIVE", "CONTACT_POINT")
AXIS_Z = (0., 0., 1.)
ARMS_FRD = [(x-.02, y+.01, .227-.03)
            for y in (-.132, .132) for x in (-.125, .125)]
METRICS = ("gap_m", "vn_mps", "vt_mps")
BOX = (30., 1.5, 1.5, 1.5)
SLEW = (3., .15, .15, .15)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def checksums(data):
    return {name.removeprefix("./"): code
            for code, name in (line.split(maxsplit=1) for line in data.splitlines())}


def verify(repo, runtime, reviews):
    roots = dict(repo=repo, runtime=runtime, reviews=reviews)
    pins = checksums(Path(__file__).with_name("pins.sha256").read_text())
    for key, code in pins.items():
        namespace, name = key.split("/", 1)
        require(digest((roots[namespace]/name).read_bytes()) == code, key)
    manifest = json.loads((runtime/"runtime-manifest.json").read_text())
    for name, code in manifest["source_sha256"].items():
        require(digest((repo/name).read_bytes()) == code, name)
    payload = manifest["files_sha256"] | {"manifest.json": pins["runtime/runtime-manifest.json"]}
    with tarfile.open(runtime/"contact-window-offline-20261201.tar.gz", "r:gz") as archive:
        require(checksums(archive.extractfile("SHA256SUMS").read().decode()) == payload,
                "archive checksum index")
        for name, code in payload.items():
            require(digest(archive.extractfile(name).read()) == code, name)
    require(checksums((runtime/"runtime-payload.sha256").read_text()) == payload,
            "runtime payload index")
    evidence = checksums((runtime/"evidence.sha256").read_text())
    for name, code in evidence.items():
        require(digest((runtime/name).read_bytes()) == code, name)
    return {"pins": pins, "runtime_evidence": evidence, "archive_payload": payload,
            "source": manifest["source_sha256"],
            "manifest_only_generated_header_hashes": manifest["generated_headers_sha256"]}


def add(a, b):
    return tuple(x+y for x, y in zip(a, b))


def scale(k, a):
    return tuple(k*x for x in a)


def sub(a, b):
    return add(a, scale(-1, b))


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y*w-z*v, z*u-x*w, x*v-y*u


def qmul(q, r):
    return (q[0]*r[0]-dot(q[1:], r[1:]),
            *add(add(scale(q[0], r[1:]), scale(r[0], q[1:])), cross(q[1:], r[1:])))


def rot(q, v):
    uv = cross(q[1:], v)
    return add(v, scale(2., add(scale(q[0], uv), cross(q[1:], uv))))


def conjugate(q):
    return q[0], *scale(-1., q[1:])


def advance_attitude(q, rate, dt):
    w = math.hypot(*rate)
    angle = w*dt/2
    return qmul(q, (math.cos(angle), *scale(math.sin(angle)/w if w else dt/2, rate)))


def harmonic(params, t):
    amplitude, frequency, phase = params
    arg = frequency*t+phase
    value = amplitude*math.sin(arg)
    return value, amplitude*frequency*math.cos(arg), -frequency**2*value


def deck(scene, absolute, offset):
    t = absolute-1000.
    z, vz, az = harmonic(scene["heave"], t)
    phi, rollrate, rollacc = harmonic(scene["roll"], t)
    q = (math.cos(phi/2), math.sin(phi/2), 0., 0.)
    n = (0., math.sin(phi), -math.cos(phi))
    r = rot(q, (offset[0], -offset[1], -offset[2]))
    w, alpha = (rollrate, 0., 0.), (rollacc, 0., 0.)
    p, v, a = (0., 0., z), (0., 0., vz), (0., 0., az)
    return dict(p=p, v=v, a=a, q_level=q, n=n, ndot=cross(w, n), w=w,
                pt=add(p, r), vt=add(v, cross(w, r)),
                angular_accel=cross(alpha, r), centripetal=cross(w, cross(w, r)))


def foot_metrics(state, d):
    p, v = state["p_com_ned_m"], state["v_com_ned_mps"]
    q, w = state["quaternion_wxyz"], state["omega_body_frd_radps"]
    result = {key: [] for key in METRICS}
    errors = []
    for arm in ARMS_FRD:
        pi = add(p, rot(q, arm))
        vi = add(v, rot(q, cross(w, arm)))
        delta = sub(pi, d["pt"])
        gap = dot(d["n"], delta)
        gapdot = dot(d["n"], sub(vi, d["vt"]))+dot(d["ndot"], delta)
        projected = sub(pi, scale(gap, d["n"]))
        relative = sub(vi, add(d["v"], cross(d["w"], sub(projected, d["p"]))))
        vn = dot(d["n"], relative)
        vt = math.hypot(*sub(relative, scale(vn, d["n"])))
        errors.append(abs(vn-gapdot))
        for key, value in zip(METRICS, (gap, gapdot, vt)):
            result[key].append(value)
    return result, max(errors)


def audit_state(state, d, observed):
    computed, identity_error = foot_metrics(state, d)
    err = max(abs(x-y) for k in METRICS for x, y in zip(computed[k], observed[k]))
    require(err <= 3e-11 and identity_error <= 3e-14, "independent foot geometry")
    return err


def audit_sample(sample, expected):
    require(abs(sample["time_s"]-expected) < 3e-12, "sample grid")
    require(all(len(sample[k]) == 4 and all(math.isfinite(v) for v in sample[k])
                for k in METRICS), "foot metrics")
    require(min(sample["gap_m"]) > 0 and sample["loaded_feet"] == 0
            and sample["fn_model_n"] == [0]*4 and not sample["quiet_points"]
            and sample["longest_sampled_quiet_s"] == 0, "contact/quiet inconsistency")


def audit_command(old, new):
    require(len(old) == len(new) == 4, "command dimension")
    require(new[0] >= 0 and all(abs(v) <= b for v, b in zip(new, BOX)), "command box")
    require(all(abs(v-p) <= s for p, v, s in zip(old, new, SLEW)), "command slew")


def trapezoid_errors(left, right, jumps):
    dt = right["time_s"]-left["time_s"]
    gl, gr = left["gap_m"], right["gap_m"]
    vl = add(left["vn_mps"], jumps)
    vr = right["vn_mps"]
    error = [gr[i]-gl[i]-dt*(vl[i]+vr[i])/2 for i in range(4)]
    i, j = min(range(4), key=gl.__getitem__), min(range(4), key=gr.__getitem__)
    envelope = gr[j]-gl[i]-dt*(vl[i]+vr[j])/2
    return error, envelope, i != j


def feedback_check(q, row, d, vn):
    alignment = dot(d["n"], rot(q, (0., 0., -1.)))
    require(alignment > .5, "capture alignment")
    thrust = (1.5*d["n"][2]*(d["a"][2]-9.81)-.1-35*vn)/alignment
    error = qmul(conjugate(q), d["q_level"])
    if error[0] < 0:
        error = scale(-1, error)
    n = math.hypot(*error[1:])
    angle = 2*math.atan2(n, error[0])
    rate = add(rot(conjugate(q), d["w"]), scale(25*angle/n if n else 0, error[1:]))
    raw = (thrust, *rate)
    projected = [max(0. if j == 0 else -BOX[j], old-SLEW[j],
                     min(BOX[j], old+SLEW[j], value))
                 for j, (value, old) in enumerate(zip(raw, row["previous"]))]
    require(max(abs(x-y) for x, y in zip(projected, row["applied"])) <= 3e-11,
            "feedback reconstruction")
    return alignment, raw


def gap_terms(state, d, foot):
    pp = state["p_com_ned_m"]
    foot_offset = rot(state["quaternion_wxyz"], ARMS_FRD[foot])
    return (-pp[2], d["p"][2], -foot_offset[2],
            dot(add(d["n"], AXIS_Z), add(sub(pp, d["p"]), foot_offset)))


def summarize_arm(arm, records, pair, ref, lib, replay):
    init, startup, _, query, wait_req, wait, commit_req, end = records
    require(init["request"] == ref and startup["loaded_library_sha256"] == lib
            and pair["argv"][2] == lib and pair["process_rc"] == 0, "archive/arm identity")
    require(wait_req["request"]["decision"] == "WAIT"
            and wait_req["request"]["query_id"] == query["query_id"]
            and commit_req["request"]["decision"] == "COMMIT"
            and commit_req["request"]["query_id"] == wait["next_query"]["query_id"],
            "decision binding")
    tc, deadline = ref["precontact_terminal_time_abs_s"], ref["mission_deadline_abs_s"]
    deck_at = lambda t: deck(ref["scene"], t, ref["target_offset_deck_m"])
    previews = []
    for q, t in ((query, 1000.), (wait["next_query"], 1000.05)):
        require(q["forecast_issued_at"] == q["forecast_available_at"] ==
                q["decision_time_abs_s"] == t and q["forecast_valid_to"] == t+1
                and q["terminal_time_domain"] == [tc, tc]
                and q["mission_deadline_abs_s"] == deadline
                and q["touchdown_window_abs_s"] is None
                and q["nominal_touchdown_time_abs_s"] is None, "forecast clock/window")
        d = deck_at(t)
        for key, value in zip(("normal_ned", "p_ned_m", "v_ned_mps"),
                              (d["n"], d["pt"], d["vt"])):
            require(math.dist(q["material"][key], value) < 1e-14, "query material alignment")
        previews.append(dict(issued_s=t, evaluates_s=tc, **q["predicted_terminal_metrics"]))

    trace = end["trace"]
    require({k: v for k, v in end.items() if k != "trace"} == pair["terminal"]
            and end == replay[1] == replay[3] and replay[5]["status"] == "STALE_QUERY"
            and end["decision_time_abs_s"] == end["mission_deadline_abs_s"] == deadline
            and end["status"] == "TIMEOUT" and not end["contacted"]
            and end["longest_sampled_quiet_s"] == 0
            and end["dwell_100ms"] == end["dwell_1s"] == "NOT_OBSERVED", "terminal result")
    nulls = ("first_contact", "four_foot_support_time_abs_s", "rebound_sampled",
             "max_loaded_foot_slip_speed_mps", "max_sampled_total_normal_force_model_n",
             "normal_impulse_model_ns_per_foot")
    require(all(end[k] is None for k in nulls), "collision quantities must be null")
    tasks = [r for r in trace if r["kind"] == "TASK"]
    require(len(trace) == 240 and len(tasks) == 20, "trace count")
    state = ref["aircraft"]
    previous = ref["previous_control"]["value"]
    identity = ref["previous_control"]["identity"]
    metrics = []
    commands = []
    anchor_err = 0.
    predicted_errors = [{k: sub(p[k], tasks[-1]["actual_metrics"][k]) for k in METRICS}
                        for p in previews]

    def command(t, kind, name, predecessor, u, old):
        audit_command(old, u)
        commands.append(dict(arm=arm, start_abs_s=t, end_abs_s=round(t+.05, 8),
                             kind=kind, identity=name, predecessor=predecessor,
                             thrust_n=u[0], roll_radps=u[1], pitch_radps=u[2], yaw_radps=u[3],
                             delta_thrust_n=u[0]-old[0], delta_roll_radps=u[1]-old[1],
                             delta_pitch_radps=u[2]-old[2], delta_yaw_radps=u[3]-old[3]))

    wait_row, = wait["trace"]
    for tick, row in enumerate([wait_row, *tasks]):
        t = round(1000.+tick*.05, 8)
        require(row["time_s"] == t, "terminal time grid")
        anchor_err = max(anchor_err, audit_state(state, deck_at(t), row["actual_metrics"]))
        metrics.append(dict(time_s=t, **row["actual_metrics"],
                            source="MODEL_TASK_LEFT", loaded_feet=None, fn_model_n=[None]*4))
        if tick < 2:
            require(not row["owner_terminal_eligible"] and row["previous_control"] == previous
                    and row["previous_identity"] == f"SYNTHETIC_APPROACH:{tick}"
                    and row["previous_adopted_s"] == t
                    and (tick == 0 or row["applied_held_previous"] == previous),
                    "approach hold")
            command(t, "APPROACH", row["previous_identity"], identity, previous, previous)
            identity = row["previous_identity"]
            state = wait["actual_state"] if tick == 0 else row["actual_after"]
        elif tick < 20:
            require(row["owner_terminal_eligible"] and row["applied"] == row["witness_u0"]
                    and row["previous_identity"] == identity
                    and row["previous_control"] == previous
                    and row["previous_adopted_s"] == commands[-1]["start_abs_s"]
                    and row["actual_after"]["omega_body_frd_radps"] == row["applied"][1:]
                    and row["attempts"][0]["n"] == 20-tick
                    and row["attempts"][0]["tc"] == tc, "terminal witness/owner")
            name = f"TERMINAL_U0:{tick}"
            command(t, "TERMINAL_U0", name, identity, row["applied"], previous)
            previous, identity, state = row["applied"], name, row["actual_after"]
        else:
            require(row["task_state"] == 2 and not row["owner_terminal_eligible"]
                    and row["reason"] == "fixed contact time exhausted without touchdown qualification"
                    and row["previous_adopted_s"] == tc-.05 and not row["attempts"]
                    and row["previous_control"] == previous and row["previous_identity"] == identity,
                    "Tc relinquishment")

    entry = state
    q = entry["quaternion_wxyz"]
    capture = [metrics[-1]]
    cumulative = [0.]*4
    envelope_residual = max_switch = max_fd = max_fixed_step = 0.
    switches = 0
    ay_integral = 0.
    ay_endpoints = []
    alignments = []
    raw_commands = []
    first_right_vn = None
    for tick in range(20):
        t = round(tc+.05*tick, 8)
        i = 20 + 11*tick
        row = trace[i]
        require(row["kind"] == "CAPTURE_ADOPTION" and row["time_s"] == t
                and row["previous_identity"] == identity and row["previous"] == previous
                and row["identity"] == f"SYNTHETIC_CAPTURE:{20+tick}", "capture handoff chain")
        u = row["applied"]
        command(t, "CAPTURE", row["identity"], identity, u, previous)
        d = deck_at(t)
        alignment, raw = feedback_check(q, row, d, sum(capture[-1]["vn_mps"])/4)
        alignments.append(alignment)
        raw_commands.append(raw)
        jumps = [dot(d["n"], rot(q, cross(sub(u[1:], previous[1:]), a))) for a in ARMS_FRD]
        if tick == 0:
            first_right_vn = add(capture[-1]["vn_mps"], jumps)
        # No kinematic state integration. Evaluate the closed-form attitude within this hold.
        ay = [-u[0]/1.5*rot(advance_attitude(q, u[1:], j*.005), AXIS_Z)[1]
              for j in range(11)]
        ay_endpoints.extend(ay)
        ay_integral += .005*(sum(ay[1:-1])+(ay[0]+ay[-1])/2)
        for j, sample in enumerate(trace[i+1:i+11], 1):
            require(sample["kind"] == "CAPTURE_SAMPLE", "sample type")
            audit_sample(sample, t+.005*j)
            error, env, changed = trapezoid_errors(capture[-1], sample,
                                                   jumps if j == 1 else [0.]*4)
            cumulative = add(cumulative, error)
            max_fixed_step = max(max_fixed_step, *map(abs, error))
            max_fd = max(max_fd, max(map(abs, error))/.005)
            envelope_residual += env
            if changed:
                switches += 1
                max_switch = max(max_switch, abs(env))
            capture.append(dict(sample, source="MODEL_CAPTURE_HOLD_END"))
        q = advance_attitude(q, u[1:], .05)
        previous, identity = u, row["identity"]
    require(end["previous_control"] == previous and end["previous_identity"] == identity
            and end["previous_adopted_s"] == commands[-1]["start_abs_s"]
            and end["actual_state"]["omega_body_frd_radps"] == previous[1:]
            and math.dist(q, end["actual_state"]["quaternion_wxyz"]) < 3e-11,
            "terminal command and reconstructed attitude")
    anchor_err = max(anchor_err, audit_state(end["actual_state"], deck_at(deadline), capture[-1]))
    require(max_fd <= 1e-4 and max(map(abs, cumulative)) <= 5e-6, "fixed-foot integral closure")

    start, tail, last = capture[0], capture[-41], capture[-1]
    g0, gt, gf = [min(r["gap_m"]) for r in (start, tail, last)]
    elapsed = last["time_s"]-start["time_s"]
    ft0 = min(range(4), key=start["gap_m"].__getitem__)
    ftf = min(range(4), key=last["gap_m"].__getitem__)
    comps = sub(gap_terms(end["actual_state"], deck_at(deadline), ftf),
                gap_terms(entry, deck_at(tc), ft0))
    require(abs(sum(comps)-(gf-g0)) < 3e-11, "endpoint gap decomposition")
    dv_y = end["actual_state"]["v_com_ned_mps"][1]-entry["v_com_ned_mps"][1]
    require(abs(dv_y-ay_integral) < 1e-6, "transverse velocity increment check")
    speed0, speedf = max(start["vt_mps"]), max(last["vt_mps"])
    first_over = next((r["time_s"] for r in capture if max(r["vt_mps"]) > .15), None)
    usable = deadline-first_over if first_over is not None else None
    def velocity_components(state, t, foot):
        d = deck_at(t)
        q = state["quaternion_wxyz"]
        arm = ARMS_FRD[foot]
        delta = sub(add(state["p_com_ned_m"], rot(q, arm)), d["pt"])
        translation = dot(d["n"], sub(state["v_com_ned_mps"], d["vt"]))
        foot_rotation = dot(d["n"], rot(q, cross(state["omega_body_frd_radps"], arm)))
        rotation = dot(d["ndot"], delta)
        return dict(translation_mps=translation, aircraft_foot_rotation_mps=foot_rotation,
                    rotating_normal_mps=rotation)

    capture_cmds = commands[20:]
    axes = ("thrust_n", "roll_radps", "pitch_radps", "yaw_radps")
    budget = dict(entry_gap_m=g0, gap_deadline_m=gf, net_closure_m=g0-gf,
                  actual_time_s=elapsed, required_from_tc_mps=g0/elapsed,
                  avg_closure_mps=(g0-gf)/elapsed,
                  tail_start_abs_s=tail["time_s"], tail_gap_m=gt,
                  tail_avg_closure_mps=(gt-gf)/(deadline-tail["time_s"]),
                  required_from_tail_mps=gt/(deadline-tail["time_s"]),
                  time_left_at_deadline_s=deadline-last["time_s"],
                  required_from_deadline_mps=None,
                  fixed_foot_closure_m=sub(start["gap_m"], last["gap_m"]),
                  endpoint_gap_change_components_m=dict(zip(
                      ("com_ned_z", "deck_origin_ned_z", "foot_ned_z", "rotated_normal"), comps)),
                  tc_foot=ft0, deadline_foot=ftf, foot_index_switches=switches,
                  fixed_foot_trapezoid_residual_m=cumulative,
                  fixed_foot_max_interval_residual_m=max_fixed_step,
                  fixed_foot_max_fd_minus_trapezoid_mps=max_fd,
                  envelope_trapezoid_residual_m=envelope_residual,
                  envelope_max_switch_residual_m=max_switch,
                  last_hold_gap_change_m=sub(start["gap_m"], tasks[-2]["actual_metrics"]["gap_m"]),
                  last_hold_vn_change_mps=sub(start["vn_mps"], tasks[-2]["actual_metrics"]["vn_mps"]),
                  average_foot_vn_at_tc_mps=sum(start["vn_mps"])/4,
                  average_foot_vn_at_deadline_mps=sum(last["vn_mps"])/4,
                  first_capture_right_vn_mps=first_right_vn,
                  first_capture_end_min_gap_m=min(capture[10]["gap_m"]),
                  first_capture_end_max_vt_mps=max(capture[10]["vt_mps"]),
                  tc_envelope_foot_vn_components=velocity_components(entry, tc, ft0),
                  deadline_envelope_foot_vn_components=velocity_components(
                      end["actual_state"], deadline, ftf),
                  vt_max_at_tc_mps=speed0, vt_max_at_deadline_mps=speedf,
                  vt_peak_sampled_mps=max(max(r["vt_mps"]) for r in capture),
                  first_sample_vt_over_0p15_abs_s=first_over,
                  time_remaining_after_first_over_s=usable,
                  deadline_vt_excess_over_0p15_mps=max(0, speedf-.15),
                  com_delta_y_mps=dv_y, projected_thrust_delta_y_mps=ay_integral,
                  thrust_y_accel_range_mps2=[min(ay_endpoints), max(ay_endpoints)],
                  alignment_min=min(alignments),
                  capture_control_ranges={k: [min(r[k] for r in capture_cmds),
                                              max(r[k] for r in capture_cmds)] for k in axes},
                  capture_max_abs_control_step={k: max(abs(r["delta_"+k])
                                                       for r in capture_cmds) for k in axes},
                  capture_box_or_slew_clip_count=sum(
                      max(abs(a-b) for a, b in zip(raw, [cmd[k] for k in
                          ("thrust_n", "roll_radps", "pitch_radps", "yaw_radps")])) > 3e-11
                      for raw, cmd in zip(raw_commands, capture_cmds)),
                  max_anchor_kinematic_error=anchor_err)
    return (dict(budget=budget, previews=previews, preview_minus_actual_tc=predicted_errors,
                 entry_metrics={k: start[k] for k in METRICS},
                 deadline_metrics={k: last[k] for k in METRICS},
                 status=end["status"], collision={k: end[k] for k in nulls},
                 dwell={k: end[k] for k in ("dwell_100ms", "dwell_1s", "longest_sampled_quiet_s")},
                 counts=dict(terminal_u0=18, capture_commands=20, capture_samples=200),
                 timing=dict(task_attempts=[dict(time_s=r["time_s"], task_wall_s=r["task_wall_s"],
                                                attempts=r["attempts"]) for r in [wait_row, *tasks]]),
                 handoff=dict(last_terminal=commands[19], first_capture=commands[20],
                              owner_at_tc=False, forecast_capture_horizon_s="current node only")),
            metrics+capture[1:], commands)


def deck_budget(scene, offset):
    rows = []
    for j in range(201):
        t = round(1001.+j*.005, 8)
        d = deck(scene, t, offset)
        target = add(d["a"], add(d["angular_accel"], d["centripetal"]))
        rows.append(dict(time_s=t, a_origin_ned_mps2=d["a"],
                         a_angular_ned_mps2=d["angular_accel"],
                         a_centripetal_ned_mps2=d["centripetal"],
                         a_target_ned_mps2=target, ndot_ned_per_s=d["ndot"],
                         a_target_normal_mps2=dot(d["n"], target),
                         omitted_offset_normal_mps2=dot(d["n"], sub(target, d["a"]))))
    scalar = {"ndot_norm_per_s": lambda r: math.hypot(*r["ndot_ned_per_s"]),
              "a_origin_norm_mps2": lambda r: math.hypot(*r["a_origin_ned_mps2"]),
              "a_angular_norm_mps2": lambda r: math.hypot(*r["a_angular_ned_mps2"]),
              "a_centripetal_norm_mps2": lambda r: math.hypot(*r["a_centripetal_ned_mps2"]),
              "omitted_offset_normal_mps2": lambda r: r["omitted_offset_normal_mps2"],
              "target_y_mps2": lambda r: r["a_target_ned_mps2"][1]}
    return dict(source="OFFLINE_ANALYTIC_REFERENCE", entry=rows[0], deadline=rows[-1],
                ranges={k: [min(map(f, rows)), max(map(f, rows))] for k, f in scalar.items()})


def read_jsonl(path):
    return [json.loads(row) for row in path.read_text().splitlines()]


def write_csv(path, rows):
    with path.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("repo", "runtime", "reviews", "output"):
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    provenance = verify(args.repo, args.runtime, args.reviews)
    folder = args.runtime/"pair"
    ref = json.loads((folder/"frozen_input.json").read_text())
    identity = json.loads((folder/"manifest.json").read_text())
    require(identity["seed"] == ref["scene"]["seed"] == 0
            and identity["scenario_sha256"] == provenance["pins"]["runtime/pair/frozen_input.json"]
            and ref["precontact_terminal_time_abs_s"] == 1001.
            and ref["mission_deadline_abs_s"] == 1002.
            and ref["epoch_origin_s"] == 1000.
            and ref["scene"]["heave"] == [.01, .5, .15]
            and ref["scene"]["roll"] == [0.02617993877991494, .45, .1]
            and ref["target_offset_deck_m"] == [0, .01, 0], "frozen scene")
    pairs = json.loads((folder/"pair.json").read_text())
    require(tuple(p["arm"] for p in pairs) == ARMS, "pair arm ordering")
    result = dict(epoch_abs_s=1000., tc_abs_s=1001., deadline_abs_s=1002.,
                  scene=ref["scene"], target_offset_deck_m=ref["target_offset_deck_m"],
                  provenance=provenance, arms={},
                  deck_reference=deck_budget(ref["scene"], ref["target_offset_deck_m"]),
                  horizontal_aligned_steady_scale_mps=.1/35)
    samples, commands = [], []
    for pair in pairs:
        arm = pair["arm"]
        lib, launcher = (provenance["archive_payload"][f"{arm}/{f}"] for f in
                        ("lib/libacados_ocp_solver_terminal_landing.so", "contact_window_cli"))
        require(lib == identity["library_sha256"][arm] and
                launcher == identity["binaries"][arm], "pair payload identity")
        summary, rows, applied = summarize_arm(
            arm, read_jsonl(folder/f"{arm}.jsonl"), pair, ref, lib,
            read_jsonl(folder/f"{arm}.terminal-replay.jsonl"))
        result["arms"][arm] = summary
        for row in rows:
            for foot in range(4):
                samples.append(dict(arm=arm, time_abs_s=row["time_s"], source=row["source"],
                                    foot_index=foot, gap_m=row["gap_m"][foot],
                                    vn_mps=row["vn_mps"][foot], vt_mps=row["vt_mps"][foot],
                                    loaded_feet=row["loaded_feet"], fn_model_n=row["fn_model_n"][foot]))
        commands.extend(applied)

    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output/"diagnosis.json").open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    write_csv(args.output/"samples.csv", samples)
    write_csv(args.output/"commands.csv", commands)
    print("Verified frozen identity and both capture traces (18 u0, 20 commands, 200 samples each).")


if __name__ == "__main__":
    main()
