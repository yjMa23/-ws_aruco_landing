"""Frozen first-capture audit. No state advancement or candidate selection."""
import hashlib
from itertools import combinations, product
import json
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np

TEST = Path(__file__).resolve().parent.parent
for name in ("contact_dynamic_support_reference_offline",
             "contact_dynamic_support_moving_reference_offline", "contact_dynamic_causal_pair_offline"):
    sys.path.insert(0, str(TEST / name))
from reference import Inputs, S, TOL, Z, serialize, sinusoid
from moving_reference import margins
from readback import check_command, geometry, need

PAIR = Path("build/contact_dynamic_causal_pair_20261201")
REFERENCE = Path("build/contact_dynamic_support_moving_reference_20261202")
OUT = Path("build/contact_dynamic_support_entry_bridge_20261202")
NOW, LATEST, DEADLINE = 1001.8, 1001.9, 1002.
ARMS = ("CENTER_RELATIVE", "CONTACT_POINT")
PAIRS = list(combinations(range(4), 2))
PINS = Path(__file__).with_name("inputs.sha256")


def load(path):
    return json.loads(path.read_bytes())


def sha(data):
    return hashlib.sha256(data).hexdigest()


def pins():
    result = {}
    for line in PINS.read_text().splitlines():
        expected, name = line.split("  ", 1)
        need(sha(Path(name).read_bytes()) == expected, f"input pin: {name}")
        result[name] = expected
    return result


def close(a, b, name):
    a, b = np.asarray(a), np.asarray(b)
    error = float(np.max(abs(a-b)))
    need(a.shape == b.shape and 0 <= error <= TOL, f"{name}: {error}")
    return error


def archive(arm, config, model, manifest):
    name = arm + ".jsonl"
    path = PAIR / name
    receipt = load(PAIR / (arm + ".receipt.json"))
    sealed = manifest["artifacts"][name]
    need(receipt["arm"] == arm and receipt["process_rc"] == 0 and
         receipt["files"][name] == sealed["sha256"] and path.stat().st_size == sealed["bytes"],
         "sealed receipt")
    tc, epoch, origin = (config[k] for k in ("tc_abs_s", "epoch", "epoch_origin_s"))
    need((tc, origin, config["mission_deadline_abs_s"]) == (1001., 1000., DEADLINE)
         and config["arm"] == arm, "archive time or arm")
    x = config["actual_state"]
    state = dict(packed=sum((x[k] for k in ("p_com_ned_m", "v_com_ned_mps", "quaternion_wxyz",
                                           "omega_body_frd_radps")), []), contacted=False)
    prior = config["previous"]
    u, identity, old = prior["u"], prior["identity"], None
    need(prior["epoch"] == epoch and prior["sequence"] == 19 and
         prior["adopted_abs_s"] == 1000.95, "initial cache")
    accepted, tick, sub = tc, 0, 10
    evidence = {}
    with path.open("rb") as stream:
        for number, raw in enumerate(stream, 1):
            row = json.loads(raw)
            kind = row["kind"]
            record = dict(line=number, sha256=sha(raw), record=row)
            if number == 1:
                need(kind == "START" and row["arm"] == arm and row["time_abs_s"] == tc and
                     row["state"] == state and row["previous_identity"] == identity and
                     row["previous"] == u, "start identity")
                evidence["start"] = record
                continue
            if kind == "ADOPT":
                now = row["time_abs_s"]
                need(sub == 10 and row["before"] == state and row["old"] == u and
                     row["old_id"] == identity and now == accepted == tc+tick*.05 and
                     row["created_abs_s"] == now and row["sequence"] == tick+20 and
                     row["epoch"] == row["source_epoch"] == epoch and
                     row["identity"] == f'{row["source"]}:{tick+20}', "ADOPT chain")
                check_command(row["u"], u)
                if state["contacted"]:
                    need(now == NOW and row["source"] == "SYNTHETIC_CAPTURE" and
                         row["forecast_available_abs_s"] == now and row["state"] == state and
                         evidence["event_step"]["record"]["next_or_trial"] == state and
                         evidence["previous_adopt"]["record"]["time_abs_s"] == 1001.75,
                         "first capture or forecast identity")
                    evidence["capture_adopt"] = record
                    evidence["forecast_identity"] = dict(source="KNOWN_MOTION_SYNTHETIC_analytic_heave_roll",
                        epoch=epoch, epoch_origin_s=origin, available_abs_s=row["forecast_available_abs_s"],
                        adopted_sequence=row["sequence"], node_abs_s=now)
                    return evidence
                plan = config["schedule"][tick]
                need(row["source"] == "SEALED_FIXED" and row["forecast_available_abs_s"] is None and
                     plan == dict(epoch=epoch, identity=row["identity"], old_id=identity,
                                  sequence=tick+20, time_abs_s=now, u=row["u"]) and
                     row["state"] == dict(packed=state["packed"][:10]+row["u"][1:], contacted=False),
                     "sealed schedule mismatch")
                evidence["previous_adopt"] = record
                state, old, u, identity = row["state"], u, row["u"], row["identity"]
                tick, sub = tick+1, 0
                continue
            local = tc+(tick-1)*.05-origin+sub*.005
            need(kind == "STEP" and not row["failure"] and sub < 10 and row["before"] == state and
                 row["identity"] == identity and row["u"] == u and row["old"] == old and
                 row["start_abs_s"] == accepted and row["dt_s"] == .005 and
                 abs(row["start_epoch_s"]-local) <= 1e-14 and
                 abs(row["end_abs_s"]-accepted-.005) <= 2e-13 and row["end_abs_s"] <= NOW,
                 "accepted STEP continuity")
            state, accepted, sub = row["next_or_trial"], row["end_abs_s"], sub+1
            event = row["event"]
            if event is not None:
                foot, left = event["foot"], event["left"]
                m = event["metrics"]
                need("event_step" not in evidence and row["event_provenance"] == "ORIGINAL_EVALUATOR_EVENT"
                     and row["start_abs_s"] <= event["time_abs_s"] <= accepted and
                     event["time_abs_s"] == origin+event["time_epoch_s"] and
                     abs(event["time_epoch_s"]-local-row["precontact_duration_s"]) <= 1e-14 and
                     0 <= foot < 4 and not left["contacted"] and left["packed"][10:] == u[1:] and
                     m["gap_m"][foot] <= 0 and m["vn_mps"][foot] < 0 and
                     min(m["path39"][5*foot+1:5*foot+5]) >= 0, "first root")
                geometry(left, m, event["time_epoch_s"], config["scene"], model)
                evidence["event_step"] = record
                # 原 evaluator 在根处仅打开接触标志；JSONL 只显式序列化左状态。
                evidence["event_right_derived_from_original_transition"] = dict(
                    packed=left["packed"], contacted=True)
            else:
                need(row["event_provenance"] is None, "unexpected event provenance")
            need(state["contacted"] == ("event_step" in evidence), "contact continuity")
    raise ValueError("missing first capture")


def rotation(q):
    w, x, y, z = q
    v = np.array([x, y, z])
    return np.array([a+2*np.cross(v, np.cross(v, a)+w*a) for a in np.eye(3)]).T


def rotation_log(r):
    v = np.array([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]])/2
    sine, cosine = np.linalg.norm(v), (np.trace(r)-1)/2
    need(cosine > -1+1e-12, "INVALID_GEOMETRY")
    return v * (np.arctan2(sine, cosine)/sine if sine > 1e-15 else 1.)


def deck(i, now):
    t = now-i.epoch
    phi, wd, ad = sinusoid(i.roll, t)
    h, hd, ha = sinusoid(i.heave, t)
    c, s = np.cos(phi), np.sin(phi)
    return (np.array([[1., 0., 0.], [0., -c, s], [0., -s, -c]]),
            h*Z, hd*Z, ha*Z, np.array([wd, 0., 0.]), np.array([ad, 0., 0.]))


def fixed_point(i, x, contacted, now, available, old):
    """Evaluate a fixed contacted state and form one local request in SI."""
    need(np.isfinite(now), "INVALID_STATE")
    H = LATEST-now
    need(H > 0, "WINDOW_EXPIRED")
    need(contacted, "NOT_CONTACTED")
    need(available is not None and np.isfinite(available) and i.epoch <= available <= now,
         "PREDICTION_NOT_ISSUED")
    need(old is not None, "MISSING_PREVIOUS")
    old, x = np.asarray(old), np.asarray(x)
    need(old.shape == (4,) and np.isfinite(old).all() and
         np.all((i.lo <= old) & (old <= i.hi)), "INVALID_PREVIOUS")
    need(x.shape == (13,) and np.isfinite(x).all() and abs(np.linalg.norm(x[6:10])-1) <= 1e-10,
         "INVALID_STATE")
    p, v, q, w = x[:3], x[3:6], x[6:10], x[10:]
    r = rotation(q)
    d, pd, vd, ad, wd, alphad = deck(i, now)
    n, thrust = d@Z, -r@Z
    alignment = n@thrust
    need(alignment > .5, "INVALID_GEOMETRY")
    nd = np.cross(wd, n)
    ndd = np.cross(alphad, n)+np.cross(wd, nd)
    arm = i.arms@r.T
    av = np.cross(w, i.arms)@r.T
    foot_p, foot_v = p-pd+arm, v-vd+av
    rho = foot_p@d
    inside = np.all(abs(rho[:, :2]) <= i.half, axis=1)
    need(inside.all(), "INVALID_GEOMETRY")
    material = rho.copy()
    material[:, 2] = 0.
    relative = foot_v@d-np.cross(d.T@wd, material)
    close(relative[:, 2], foot_v@n+foot_p@nd, "gap first derivative")
    fn = np.where(rho[:, 2] <= 0, np.maximum(
        0., -i.k*rho[:, 2]-i.damping*relative[:, 2]), 0.)
    ft = -i.mu*fn[:, None]*relative[:, :2]/np.hypot(
        np.linalg.norm(relative[:, :2], axis=1), i.epsilon)[:, None]
    force = np.column_stack((ft, fn))@d.T
    torque = np.cross(i.arms, force@r).sum(axis=0)
    disturbance = np.linalg.solve(i.inertia, torque-np.cross(w, i.inertia@w))
    a0 = i.gravity*Z+force.sum(axis=0)/i.mass
    alpha0 = disturbance-w/i.tau
    com0 = n@(a0-ad)+2*nd@(v-vd)+ndd@(p-pd)
    offset = com0+(np.cross(alpha0, i.arms)+np.cross(w, np.cross(w, i.arms)))@r.T@n
    offset += 2*av@nd+arm@ndd
    slopes = np.column_stack((np.full(4, alignment/i.mass),
                              np.cross(i.arms, r.T@n)/i.tau))
    depth = 2*i.mass*i.gravity*np.sin(i.roll[0])/i.mu/(4*i.k)
    z, zd = n@(p-pd), n@(v-vd)+nd@(p-pd)
    target = (i.target-S@i.arm_c)[2]-depth
    az = 6*(target-z)/H**2-4*zd/H
    error = rotation_log(r.T@d@S)
    alpha = 6*error/H**2+4*(r.T@wd-w)/H+r.T@alphad
    u = np.r_[(az-com0)*i.mass/alignment, w+i.tau*(alpha-disturbance)]
    attitude = rotation_log(d.T@r@S)
    rate = d.T@(r@w-wd)
    qdot = .5*np.r_[-q[1:]@w, q[0]*w+np.cross(q[1:], w)]
    need(np.isfinite(np.r_[u, offset, slopes.ravel()]).all(), "INVALID_STATE")
    return dict(rho=rho, relative=relative, force=force, normal=fn, torque=torque,
                attitude_error=attitude, rate_error=rate, a0=a0, alpha0=alpha0, qdot=qdot,
                thrust_direction=thrust, offset=offset, coefficient=slopes, request=u,
                H=H, z=z, zdot=zd, z_target=target, target_normal_acceleration=az,
                target_body_alpha=alpha, com0=com0, alignment=alignment, deck_com=d.T@(p-pd),
                deck_com_velocity=d.T@(v-vd-np.cross(wd,p-pd)))


def native(executable, data):
    response = subprocess.run([executable], input=serialize(data), text=True,
                              capture_output=True, check=False, timeout=10)
    need(response.returncode == 0, f"original point adapter: {response.stderr.strip()}")
    return json.loads(response.stdout)


def bounds(i, old):
    lo, hi = np.maximum(i.lo, old-i.slew), np.minimum(i.hi, old+i.slew)
    return lo, hi, *(np.where(abs(edge-old) > i.slew, np.nextafter(edge, old), edge)
                     for edge in (lo, hi))


def extrema(offset, slope, lo, hi):
    lower = np.where(slope >= 0, lo, hi)
    upper = np.where(slope >= 0, hi, lo)
    interval = offset[:, None]+np.stack(((slope*lower).sum(axis=1),
                                         (slope*upper).sum(axis=1)), axis=1)
    return dict(interval_mps2=interval, minimizing_command=lower, maximizing_command=upper)


def gate_margins(i, p):
    return margins(np.array(p["rho"]), np.array(p["relative"]), np.array(p["normal"]),
                   np.array(p["attitude_error"]), np.array(p["rate_error"]), i.half)


def failures(gates):
    return [key for key, value in gates.items() if np.any(np.asarray(value) < 0)]


def gap_from_native(i, x, derivative):
    d, pd, vd, ad, wd, alphad = deck(i, NOW)
    n = d@Z
    nd = np.cross(wd, n)
    ndd = np.cross(alphad, n)+np.cross(wd, nd)
    r = rotation(x[6:10])
    result = []
    for arm in i.arms:
        p = x[:3]+r@arm-pd
        v = x[3:6]+r@np.cross(x[10:], arm)-vd
        a = derivative[3:6]+r@(np.cross(derivative[10:], arm)+
                                 np.cross(x[10:], np.cross(x[10:], arm)))-ad
        result.append(n@a+2*nd@v+ndd@p)
    return np.array(result)


def diagnose(i, package, executable, output, native_enabled=True):
    cap = package["capture_adopt"]["record"]
    endpoint = package["event_step"]["record"]
    x = np.array(cap["state"]["packed"])
    old, adopted = np.array(cap["old"]), np.array(cap["u"])
    p = fixed_point(i, x, cap["state"]["contacted"], NOW, cap["forecast_available_abs_s"], old)
    lo, hi, legal_lo, legal_hi = bounds(i, old)
    request = p["request"]
    projected = np.array(native(executable, dict(old=old, request=request)))
    check_command(projected, old)
    need(np.array_equal(projected, np.clip(request, legal_lo, legal_hi)), "projection parity")
    corners = np.array(list(product(*zip(legal_lo, legal_hi))))
    commands = np.vstack((corners, adopted, projected))
    packet = dict(q=x[6:10], p=x[:3], v=x[3:6], omega=x[10:], t=NOW-i.epoch,
                  heave=i.heave, roll=i.roll)
    batch = dict(points=[dict(packet, u=u) for u in commands], old=old, target=i.target,
                 model=i.model, evidence=i.evidence, contact=i.contact)
    samples = []
    if native_enabled:
        cache = output / (cap["source"] + "-" + package["start"]["record"]["arm"] + ".native.json")
        if cache.exists():
            saved = load(cache)
            need(saved["request_sha256"] == sha(serialize(batch).encode()), "native cache input mismatch")
            samples = saved["points"]
        else:
            samples = native(executable, batch)
            with cache.open("x") as f:
                f.write(serialize(dict(request_sha256=sha(serialize(batch).encode()), points=samples), 2)+"\n")
        need(len(samples) == 18, "point count")
    offsets, coefficients = p["offset"], p["coefficient"]

    def differences(a):
        return np.array([a[j]-a[k] for k, j in PAIRS])

    gates = gate_margins(i, p)
    errors = {}
    checked_gaps = []
    for u, row in zip(commands, samples):
        derivative = np.r_[x[3:6], p["a0"]+u[0]*p["thrust_direction"]/i.mass,
                           p["qdot"], p["alpha0"]+u[1:]/i.tau]
        native_gap = gap_from_native(i, x, row["derivative"])
        checked_gaps.append(native_gap)
        expected = {key: p[key] for key in ("rho", "relative", "force", "normal",
                                            "attitude_error", "rate_error")}
        expected.update(derivative=derivative)
        for key, value in expected.items():
            errors[key] = max(errors.get(key, 0.), close(row[key], value, key))
        errors["gap_acceleration"] = max(errors.get("gap_acceleration", 0.),
                                         close(native_gap, offsets+coefficients@u, "affine parity"))
        need(row["quiet"] is (not failures(gates)), "original quiet parity")
    affine_gaps = offsets+commands@coefficients.T
    native_gaps = np.array(checked_gaps) if samples else affine_gaps
    archived_errors = {}
    for name, record in (("step", endpoint), ("adopt", cap)):
        m = record["metrics"]
        expected = dict(rho_deck_m=p["rho"], relative_velocity_deck_mps=p["relative"],
                        fn_model_n=p["normal"], force_model_ned_n=p["force"], gap_m=p["rho"][:, 2],
                        vn_mps=p["relative"][:, 2], vt_mps=np.linalg.norm(p["relative"][:, :2], axis=1))
        archived_errors[name] = {key: close(m[key], value, name+" "+key)
                                 for key, value in expected.items()}
        for j, key, limit in ((37, "attitude_error", .1), (38, "rate_error", .2)):
            close(m["terminal42"][j], 1-np.linalg.norm(p[key])**2/limit**2, "archived "+key)
        need(m["loaded_feet"] == np.count_nonzero(p["normal"]), "archive load count")
    close(endpoint["quiet_points"][-1][0], NOW, "archived quiet clock")
    need(endpoint["quiet_points"][-1][1] is (not failures(gates)), "archived endpoint quiet")
    delta_offset, delta_coeff = differences(offsets), differences(coefficients)
    delta_native = np.array([differences(a) for a in native_gaps])
    legal = {}
    ideal = {}
    for name, x0, b, values in (("feet", offsets, coefficients, native_gaps),
                                    ("foot_j_minus_i", delta_offset, delta_coeff, delta_native)):
        legal[name] = extrema(x0, b, legal_lo, legal_hi)
        ideal[name] = extrema(x0, b, lo, hi)
        close(legal[name]["interval_mps2"], np.stack((values[:16].min(axis=0),
                                                      values[:16].max(axis=0)), axis=1), "extrema")

    def response(u):
        feet = offsets+coefficients@u
        return dict(command=u, gap_acceleration_mps2=feet, differential_mps2=differences(feet),
                    com_normal_acceleration_mps2=p["com0"]+coefficients[0, 0]*u[0],
                    alpha_body_radps2=p["alpha0"]+u[1:]/i.tau,
                    legal_margin=np.minimum(u-legal_lo, legal_hi-u))

    gap = p["rho"][:, 2]
    foot = endpoint["event"]["foot"]
    opposite = np.flatnonzero(i.arms[:, 1] != i.arms[foot, 1])
    H = p["H"]
    return dict(archive=package, actual=p, quiet_margins=gates, quiet_failures=failures(gates),
                original_quiet=endpoint["quiet_points"][-1][1], original_quiet_points=endpoint["quiet_points"],
                strict_box=[legal_lo, legal_hi], mathematical_box=[lo, hi],
                instantaneous_bounds=legal, ideal_instantaneous_bounds=ideal,
                pair_indices_i_j=PAIRS, opposite_feet=opposite,
                gap_enter_quiet_mean_closing_mps=np.maximum(0., gap-.002)/H,
                gap_to_zero_mean_closing_mps=np.maximum(0., gap)/H,
                differential_equalization_mean_closing_mps=(gap[opposite]-gap[foot])/H,
                old_response=response(old), adopted_response=response(adopted),
                raw_response=response(request), projected_response=response(projected),
                projection_minus_raw=projected-request,
                projected_minus_actual_gap_acceleration_mps2=native_gaps[-1]-native_gaps[-2],
                projected_minus_actual_differential_mps2=delta_native[-1]-delta_native[-2],
                parity_max_absolute=errors, archived_parity=archived_errors,
                native_points=dict(commands=commands, rows=samples,
                                   status="VERIFIED" if samples else "WRITER_RESPONSE_LOST"))


def compare_reference(i, report, ref):
    p = report["actual"]
    n = ref["native"]
    close(ref["time_abs_s"], NOW, "reference absolute time")
    close(ref["com_deck_m"][2], p["z_target"], "reference preload height")
    for key in ("rho", "relative", "force", "normal", "attitude_error", "rate_error"):
        pkey = np.array(p[key])
        need(pkey.shape == np.asarray(n[key]).shape, "reference shape")
    lo, hi = report["strict_box"]
    u = np.array(ref["command"])
    report["reference_comparison"] = dict(
        time_abs_s=NOW, deck_com_delta_m=p["deck_com"]-ref["com_deck_m"],
        deck_com_velocity_delta_mps=p["deck_com_velocity"]-np.r_[0., ref["y_state_si"][1], 0.],
        state_delta=np.r_[np.array(report["archive"]["capture_adopt"]["record"]["state"]["packed"])-
                          np.r_[ref["com_ned_m"], ref["velocity_ned_mps"],
                                ref["quaternion_wxyz"], ref["omega_body_radps"]]],
        observation_delta={key: np.asarray(p[key])-n[key] for key in
                           ("rho", "relative", "force", "normal", "attitude_error", "rate_error")},
        quiet_margin_delta={key: np.asarray(v)-ref["quiet_margins"][key]
                            for key, v in report["quiet_margins"].items()},
        reference_command=u, first_reference_command_margin=np.minimum(u-lo, hi-u),
        reference_original_quiet=ref["original_quiet"])


def fixtures(i, executable):
    # 静态平甲板上的等深预载状态，速度、姿态和角速度同时匹配。
    import copy
    ii = copy.copy(i)
    ii.heave, ii.roll = [0., 0., 0.], [i.roll[0], 0., 0.]
    depth = 2*i.mass*i.gravity*np.sin(i.roll[0])/i.mu/(4*i.k)
    d = S
    p = d@(i.target-S@i.arm_c-depth*Z)
    x = np.r_[p, np.zeros(3), 1., np.zeros(6)]
    old = np.r_[i.mass*i.gravity-4*i.k*depth, 0., 0., 0.]
    args = (ii, x, True, NOW, NOW, old)
    result = fixed_point(*args)
    # COM 不在矩形足迹中心，静态预载需要原伺服平衡合力矩。
    torque = np.cross(i.arms, np.tile(-i.k*depth*Z, (4, 1))).sum(axis=0)
    equilibrium = np.r_[old[0], -i.tau*np.linalg.solve(i.inertia, torque)]
    close(result["request"], equilibrium, "static preload request")
    check_command(equilibrium, old)
    row, = native(executable, dict(points=[dict(p=x[:3], v=x[3:6], q=x[6:10], omega=x[10:],
        u=equilibrium, t=NOW-i.epoch, heave=ii.heave, roll=ii.roll)], old=old, model=i.model,
        target=i.target, contact=i.contact, evidence=i.evidence))
    need(row["quiet"] is True, "static fixture quiet")
    close(row["derivative"], np.zeros(13), "static equilibrium")
    cases = [(3, LATEST, "WINDOW_EXPIRED"), (2, False, "NOT_CONTACTED"),
             (4, NOW+.05, "PREDICTION_NOT_ISSUED"), (5, None, "MISSING_PREVIOUS"),
             (1, np.full(13, np.nan), "INVALID_STATE")]
    passed = ["STATIC_PRELOADED_EQUILIBRIUM"]
    for pos, value, expected in cases:
        bad = list(args)
        bad[pos] = value
        try:
            fixed_point(*bad)
        except ValueError as e:
            need(str(e) == expected, "unexpected rejection")
            passed.append(expected)
        else:
            raise ValueError("missing rejection: "+expected)
    return dict(passed=passed, native_point_count=1)


def main(executable, destination, mode="full"):
    output = Path(destination).resolve()
    need(output.is_relative_to(OUT.resolve()) and
         min(shutil.disk_usage(p).free for p in (output, "/tmp")) >= 512*2**20, "path or disk budget")
    need(mode in ("full", "preserve-writer-budget"), "unknown build mode")
    pinned = pins()
    i = Inputs()
    cfg = load(PAIR/"pair.started.json")["inputs"]
    manifest = load(PAIR/"manifest.json")
    frozen = load(Path("build/contact_window_rl_interface_20261201/portable-runtime/pair/frozen_input.json"))
    for arm in ARMS:
        need(cfg[arm]["scene"] == frozen["scene"]
             and np.array_equal(cfg[arm]["target_offset_deck_m"], i.target), "scene binding")
    reports = {arm: diagnose(i, archive(arm, cfg[arm], i.model, manifest), executable, output,
                             mode == "full" or arm == "CONTACT_POINT") for arm in ARMS}
    # 参考表只在固定请求及点态响应全部算完后读取。
    ref = load(REFERENCE/"points.json")[0]
    for row in reports.values():
        compare_reference(i, row, ref)
    checks = fixtures(i, executable)
    summary = dict(scope="ARCHIVED_SYNTHETIC_FIRST_CAPTURE_FIXED_POINT_ONLY", seed=0,
                   epoch_origin_s=i.epoch, first_capture_abs_s=NOW, deadline_abs_s=DEADLINE,
                   latest_quiet_start_abs_s=LATEST, native_point_budget_per_arm=18, fixtures=checks,
                   native_evidence_points={arm: len(row["native_points"]["rows"])
                                           for arm, row in reports.items()},
                   writer_partial_reason=("CENTER_RELATIVE native response lost after tuple division error"
                                          if mode == "preserve-writer-budget" else None),
                   physical_pairs_spent=0, physical_pair_cap=1, candidate_search="STOP",
                   full_reachability="UNKNOWN", continuous_quiet="UNKNOWN",
                   projected_adoption="UNOBSERVED", science_count="2/8",
                   decision_authority="INDEPENDENT_REVIEW_AND_CHATGPT_ACCEPTANCE_PENDING",
                   source_pins=pinned, arms={arm: {
                       "quiet_failures": row["quiet_failures"],
                       "event_time_abs_s": row["archive"]["event_step"]["record"]["event"]["time_abs_s"],
                       "parity_max_absolute": max(row["parity_max_absolute"].values(), default=None),
                       "projection_minus_raw": row["projection_minus_raw"],
                       "projected_minus_actual_differential_mps2":
                           row["projected_minus_actual_differential_mps2"],
                       "first_reference_command_margin": row["reference_comparison"]["first_reference_command_margin"],
                   } for arm, row in reports.items()})
    blobs = {"arms.json": serialize(reports, 2), "summary.json": serialize(summary, 2)}
    existing = sum(p.stat().st_size for p in OUT.rglob("*") if p.is_file())
    need(existing+sum(len(v.encode())+1 for v in blobs.values()) <= 15*2**20, "evidence budget")
    for name, data in blobs.items():
        with (output/name).open("x") as f:
            f.write(data+"\n")
    print("Archive and fixtures verified. Native evidence counts:", summary["native_evidence_points"])


if __name__ == "__main__":
    main(*sys.argv[1:])
