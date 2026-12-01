"""Supplementary read-only audit of capture commands, split ledgers and dwell."""
import math
from pathlib import Path
import sys

import numpy as np

from experiment import ARMS, digest, load, rows, write
from readback import need, summarize
from experiment import SIGNED


def qrot(q, v):
    a = np.asarray(q[1:])
    t = 2*np.cross(a, v)
    return v + q[0]*t + np.cross(a,t)


def capture_command(row, config, model):
    x = row["state"]["packed"]
    q = np.array(x[6:10])
    qi = q * [1, -1, -1, -1]
    t = row["time_abs_s"] - config["epoch_origin_s"]
    scene = config["scene"]
    a, w, phi = scene["roll"]
    half = .5*a*math.sin(w*t+phi)
    deck_rate = a*w*math.cos(w*t+phi)
    q_ref = np.array([math.cos(half), math.sin(half), 0., 0.])
    err = np.r_[qi[0]*q_ref[0]-np.dot(qi[1:], q_ref[1:]),
                qi[0]*q_ref[1:]+q_ref[0]*qi[1:]+np.cross(qi[1:], q_ref[1:])]
    if err[0] < 0:
        err = -err
    sine = np.linalg.norm(err[1:])
    rotvec = 2*math.atan2(sine, err[0])*err[1:]/sine if sine else err[1:]
    n = qrot(q_ref, np.array([0., 0., -1.]))
    align = np.dot(n, qrot(q, np.array([0., 0., -1.])))
    need(align > .5, "capture alignment")
    g = np.array(row["metrics"]["rho_deck_m"])
    need(np.max(np.abs(g[:, 0])) <= model["deck_half_length_x_m"] and
         np.max(np.abs(g[:, 1])) <= model["deck_half_width_y_m"], "capture footprint")
    heave, hz, phase = scene["heave"]
    az = -heave*hz**2*math.sin(hz*t+phase)
    _, damping, _, _, tau = scene["contact"]
    vn = math.fsum(row["metrics"]["vn_mps"])/4
    force = (model["mass_kg"]*n[2]*(az-model["gravity_mps2"])-.1-damping*vn)/align
    req = np.r_[force, qrot(qi, np.array([deck_rate, 0., 0.])) + rotvec/tau]
    old = np.array(row["old"])
    slew = np.array([3., .15, .15, .15])
    projected = np.clip(req, np.maximum([0., -1.5, -1.5, -1.5], old-slew),
                        np.minimum([30., 1.5, 1.5, 1.5], old+slew))
    projected = np.where(np.abs(projected-old) > slew, np.nextafter(projected, old), projected)
    return float(np.max(np.abs(projected-row["u"])))


def audit(data, config, comparison, model):
    steps = [r for r in data if r["kind"] == "STEP"]
    samples = [p for r in steps for p in r["quiet_points"]]
    age = [capture_command(r, config, model) for r in data
           if r["kind"] == "ADOPT" and r["source"] == "SYNTHETIC_CAPTURE"]
    need(max(age, default=0.) <= 1e-11, "capture algebra identity")
    event = comparison["actual_event"]
    max_split_error = 0.
    for r in steps:
        left = r["precontact_duration_s"]
        post = r["post_dt_s"]
        error = abs(math.fsum(post)+left-r["dt_s"])
        need(error <= 1e-12 and all(p > 0 for p in post) and 0 <= left <= r["dt_s"],
             "invalid accepted split")
        need(len(post) == len(r["quiet_points"]), "missing half-step quiet records")
        t = r["start_epoch_s"] + left
        for length, (point, _) in zip(post, r["quiet_points"]):
            t += length
            need(abs(point-(config["epoch_origin_s"]+t)) <= 2e-12, "quiet point not at half-step end")
        max_split_error = max(error, max_split_error)
    feet = []
    peak_abs_vn = [max(abs(r["metrics"]["vn_mps"][f]) for r in steps) for f in range(4)]
    peak_vt = [max(r["metrics"]["vt_mps"][f] for r in steps) for f in range(4)]
    excluded = {"100ms": None, "1s": None}
    max_violation_gap = None
    margin = None
    if event:
        left = event["metrics"]
        margin = min(left["terminal42"])
        for foot, speed in enumerate(left["vn_mps"]):
            # Effective mass and restitution proxy at the actual left state.
            p = event["left"]["packed"]
            t = event["time_epoch_s"]
            a, w, phase = config["scene"]["roll"]
            angle = a*math.sin(w*t+phase)
            n = np.array([0., math.sin(angle), -math.cos(angle)])
            qi = np.array(p[6:10])*[1, -1, -1, -1]
            arm = np.array(model["support_points_body_m"][foot])-model["r_bg_body_m"]
            ax = np.cross(arm, qrot(qi,n))
            inertia = np.array(model["inertia_com_body_kgm2"])
            mass = 1/(1/model["mass_kg"]+ax @ np.linalg.solve(inertia, ax))
            smooth = math.hypot(speed, model["smooth_positive_epsilon_mps"])
            close = (smooth-speed)/2
            e = model["restitution"]
            j, energy, sep = (1+e)*mass*close, mass*close**2/2, (smooth+speed)/2+e*close
            feet.append(dict(foot=foot, effective_mass_kg=mass, impulse_proxy_ns=j,
                             energy_proxy_j=energy, separating_speed_proxy_mps=sep))
        t0, t1 = event["time_abs_s"], comparison["end_abs_s"]
        false_points = [t for t, value in samples if value is False]
        anchors = [t0] + false_points + [t1]
        max_violation_gap = max(math.nextafter(b-a, math.inf) for a,b in zip(anchors,anchors[1:]))
        for label, target in (("100ms", .1), ("1s", 1.)):
            if t1-t0 >= target:
                excluded[label] = max_violation_gap < target
    return dict(max_capture_command_residual_si=max(age, default=None),
                capture_command_count=len(age), max_split_error_s=max_split_error,
                quiet_samples=len(samples), false_quiet_samples=sum(q is False for _,q in samples),
                max_gap_between_observed_quiet_violations_s=max_violation_gap,
                continuous_dwell_excluded_within_observed_domain=excluded,
                event_terminal42_min_margin=margin,
                event_terminal42_at_original_sample_allowance=None if margin is None else margin >= -1e-10,
                event_per_foot_impact_proxies=feet, max_abs_vn_mps_per_foot=peak_abs_vn,
                max_vt_mps_per_foot=peak_vt)


def main():
    out, report = map(Path, sys.argv[1:])
    need(report.resolve().is_relative_to(out.resolve()), "review output outside evidence directory")
    registration = load(out/"pair.started.json")
    prediction = load(SIGNED/"readback/comparison.json")
    for path, expected in registration["sources_sha256"].items():
        need(digest(Path(path)) == expected, "sealed writer source changed")
    need(digest(out/"runner") == registration["runner_sha256"], "runner changed")
    model = load(Path("src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json"))["model"]
    original = load(report/"comparison.json")
    result = {}
    for arm in ARMS:
        data = rows(out/f"{arm}.jsonl")
        config = registration["inputs"][arm]
        need(summarize(data, config, prediction[arm], model) == original[arm], "readback mismatch")
        result[arm] = audit(data, config, original[arm], model)
        # Mutate only a transient record to test that future prediction cannot authorize capture.
        event_step = next(r for r in data if r.get("event_provenance") == "ORIGINAL_EVALUATOR_EVENT")
        event_step["event_provenance"] = "PREDICTED_ROOT"
        try:
            summarize(data, config, prediction[arm], model)
        except ValueError as error:
            need(str(error) == "actual event provenance", "unexpected replay rejection")
        else:
            raise ValueError("prediction accepted as actual event")
    write(report/"capture_audit.json", result)
    print("Capture audit verified; prediction substitution rejected for both arms")


if __name__ == "__main__":
    main()
