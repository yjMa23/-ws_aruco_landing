"""Independent metrics and ledger validation. Never calls any plant or runner."""
import json
import math
from pathlib import Path
import sys

import numpy as np


def dwell_status(event, end, longest, target):
    if event is None or end - event + 1e-10 < target:
        return "NOT_OBSERVED"
    return "OBSERVED" if longest + 1e-10 >= target else "NOT_MET"


def sample_status(sample, contacted):
    loaded = tuple(i for i, force in enumerate(sample["fn_model_n"]) if force > 0)
    separated = contacted and not loaded and min(sample["gap_m"]) > 1e-7
    return loaded, separated, separated and max(sample["vn_mps"]) > 0


def need(ok, message):
    if not ok:
        raise ValueError(message)


def check_command(u, old):
    for value, prior, low, high, slew in zip(u, old, (0, -1.5, -1.5, -1.5),
                                             (30, 1.5, 1.5, 1.5), (3, .15, .15, .15)):
        need(math.isfinite(value) and low <= value <= high and abs(value-prior) <= slew,
             "box/slew")


def geometry(state, sample, local, scene, model):
    x = np.asarray(state["packed"])
    w, a, b, c = x[6:10]
    r = np.array([[1-2*(b*b+c*c), 2*(a*b-w*c), 2*(a*c+w*b)],
                  [2*(a*b+w*c), 1-2*(a*a+c*c), 2*(b*c-w*a)],
                  [2*(a*c-w*b), 2*(b*c+w*a), 1-2*(a*a+b*b)]])
    heave, hz, phase = scene["heave"]
    roll, rz, roll_phase = scene["roll"]
    angle = roll * math.sin(rz*local + roll_phase)
    co, si = math.cos(angle), math.sin(angle)
    # D maps deck-up columns into NED, with the deck x axis pointing north.
    d = np.array([[1, 0, 0], [0, -co, si], [0, -si, -co]])
    z = heave * math.sin(hz*local + phase)
    vz = heave * hz * math.cos(hz*local + phase)
    roll_rate = roll * rz * math.cos(rz*local + roll_phase)
    arms = np.asarray(model["support_points_body_m"]) - model["r_bg_body_m"]
    rho = (x[:3] + arms @ r.T - [0, 0, z]) @ d
    proj = rho.copy()
    proj[:, 2] = 0
    vs = (x[3:6] + np.cross(x[10:13], arms) @ r.T - [0, 0, vz]) @ d
    relative = vs - np.cross([roll_rate, 0, 0], proj)
    k, damping, mu, eps, _ = scene["contact"]
    inside = ((np.abs(rho[:, 0]) <= model["deck_half_length_x_m"]) &
              (np.abs(rho[:, 1]) <= model["deck_half_width_y_m"]))
    fn = np.where(state["contacted"] & inside & (rho[:, 2] <= 0),
                  np.maximum(0, -k*rho[:, 2]-damping*relative[:, 2]), 0)
    vt = np.linalg.norm(relative[:, :2], axis=1)
    force = np.column_stack((-mu*(fn/np.hypot(vt, eps))[:, None] * relative[:, :2], fn)) @ d.T
    residuals = []
    for key, expected, tol in (
        ("rho_deck_m", rho, 2e-12), ("gap_m", rho[:, 2], 2e-12),
        ("relative_velocity_deck_mps", relative, 2e-12),
        ("vn_mps", relative[:, 2], 2e-12), ("vt_mps", vt, 2e-12),
        ("fn_model_n", fn, 2e-8), ("force_model_ned_n", force, 2e-8),
    ):
        error = float(np.max(np.abs(np.asarray(sample[key])-expected)))
        need(error <= tol, f"independent {key} residual {error:g} at {local:.12f}")
        residuals.append(error)
    return max(residuals[:5]), max(residuals[5:])


def summarize(records, config, prediction, model):
    start, *middle, end = records
    tc, deadline = config["tc_abs_s"], config["mission_deadline_abs_s"]
    origin, epoch = config["epoch_origin_s"], config["epoch"]
    need(start["kind"] == "START" and end["kind"] == "END" and start["time_abs_s"] == tc and
         end["landing_success"] is None, "missing transactional endpoints")
    initial = config["actual_state"]
    state = {"packed": sum((initial[k] for k in ("p_com_ned_m", "v_com_ned_mps",
              "quaternion_wxyz", "omega_body_frd_radps")), []), "contacted": False}
    previous = config["previous"]
    identity, u, old = previous["identity"], previous["u"], None
    need(start["state"] == state and start["previous_identity"] == identity and
         start["previous"] == u, "Tc state or previous cache mismatch")
    event = failure = None
    fixed = captures = count = 0
    accepted, last, adoption_time, substep = tc, tc, None, 10
    first_support = first_rebound = first_separation = None
    loaded = ()
    transitions, quiet_since, longest = [], None, 0.
    last_quiet = tc
    positive_quiet = 0
    impulses = np.zeros(13)
    max_force = max_slip = max_vt = 0.
    max_per_foot_force = np.zeros(4)
    min_gap = np.asarray(start["metrics"]["gap_m"])
    max_gap = np.asarray(start["metrics"]["gap_m"])
    peak_separation = None
    loaded_since = support_since = None
    longest_loaded = longest_support = 0.
    geometry_error, force_error = geometry(state, start["metrics"], tc-origin, config["scene"], model)
    min_path_margin = min(start["metrics"]["path39"])
    max_exact_error = 0.
    for row in middle:
        need(failure is None, "row after failed step")
        kind = row["kind"]
        if kind == "ADOPT":
            now = tc + (fixed + captures) * .05
            seq = fixed + captures + 20
            need(substep == 10 and row["before"] == state and row["old"] == u and
                 row["old_id"] == identity and row["time_abs_s"] == accepted == now < deadline and
                 row["epoch"] == row["source_epoch"] == epoch and row["sequence"] == seq and
                 row["created_abs_s"] == now, "adoption ledger")
            prior_state = state
            state = row["state"]
            old, u, identity = u, row["u"], row["identity"]
            check_command(u, old)
            if event is None:
                scheduled = config["schedule"][fixed]
                need(row["source"] == "SEALED_FIXED" and identity == scheduled["identity"] and
                     u == scheduled["u"] and row["forecast_available_abs_s"] is None and
                     state == {"packed": prior_state["packed"][:10] + u[1:], "contacted": False},
                     "sealed adoption or ideal-rate mismatch")
                fixed += 1
            else:
                need(row["source"] == "SYNTHETIC_CAPTURE" and identity == f"SYNTHETIC_CAPTURE:{seq}" and
                     row["forecast_available_abs_s"] == now and event["time_abs_s"] <= now and
                     state == prior_state, "capture timing or state reset")
                captures += 1
            adoption_time, substep = now, 0
            errors = geometry(state, row["metrics"], now-origin, config["scene"], model)
            geometry_error, force_error = max(geometry_error, errors[0]), max(force_error, errors[1])
            continue
        need(kind in ("STEP", "STEP_FAILURE") and substep < 10 and row["before"] == state and
             row["identity"] == identity and row["u"] == u and row["old"] == old and
             row["start_abs_s"] == accepted and row["dt_s"] == .005 and
             abs(row["start_epoch_s"]-(adoption_time-origin+substep*.005)) <= 1e-14 and
             abs(row["end_abs_s"]-(accepted+.005)) <= 2e-13 and
             accepted < row["end_abs_s"] <= deadline, "step identity or clock")
        if kind == "STEP_FAILURE":
            need(row["event_provenance"] is None and row["failure"], "trial event promoted")
            failure = row
            continue
        substep += 1
        count += 1
        accepted = row["end_abs_s"]
        state = row["next_or_trial"]
        sample = row["metrics"]
        last = accepted
        observed = row["event"]
        if observed is not None:
            need(event is None and row["event_provenance"] == "ORIGINAL_EVALUATOR_EVENT" and
                 row["start_abs_s"] <= observed["time_abs_s"] <= accepted and
                 observed["time_abs_s"] == origin+observed["time_epoch_s"] and
                 0 <= observed["foot"] < 4 and not observed["left"]["contacted"] and
                 observed["left"]["packed"][10:] == u[1:], "actual event provenance")
            event = observed
            m = event["metrics"]
            f = event["foot"]
            need(m["vn_mps"][f] < 0 and m["gap_m"][f] <= 0 and
                 min(m["path39"][5*f+1:5*f+5]) >= 0, "event physical gate")
            errors = geometry(event["left"], m, event["time_epoch_s"], config["scene"], model)
            geometry_error, force_error = max(geometry_error, errors[0]), max(force_error, errors[1])
        else:
            need(row["event_provenance"] is None, "unexpected event provenance")
        need(state["contacted"] == (event is not None), "causal phase")
        if not state["contacted"]:
            need(state["packed"][10:] == u[1:] and min(sample["gap_m"]) > 0., "precontact state")
        need(not row["failure"] and len(row["integrals"]) == 13 and
             all(math.isfinite(x) for x in row["integrals"]) and
             all(x >= 0 for x in row["integrals"][:4]), "integrals")
        errors = geometry(state, sample, row["start_epoch_s"]+row["dt_s"], config["scene"], model)
        geometry_error, force_error = max(geometry_error, errors[0]), max(force_error, errors[1])
        impulses += row["integrals"]
        max_exact_error = max(max_exact_error, row["exact_error"])
        min_path_margin = min(min_path_margin, min(sample["path39"]))
        min_gap = np.minimum(min_gap, sample["gap_m"])
        max_gap = np.maximum(max_gap, sample["gap_m"])
        current, separated, rebound = sample_status(sample, state["contacted"])
        need(sample["loaded_feet"] == len(current), "loaded count")
        for foot in sorted(set(loaded) ^ set(current)):
            transitions.append({"time_abs_s": accepted, "foot": foot,
                                "kind": "LOAD" if foot in current else "UNLOAD"})
        loaded = current
        max_vt = max(max_vt, max(sample["vt_mps"]))
        max_per_foot_force = np.maximum(max_per_foot_force, sample["fn_model_n"])
        max_force = max(max_force, sum(sample["fn_model_n"]))
        if current:
            max_slip = max(max_slip, *(sample["vt_mps"][f] for f in current))
            loaded_since = accepted if loaded_since is None else loaded_since
            longest_loaded = max(longest_loaded, accepted-loaded_since)
        else:
            loaded_since = None
        if len(current) == 4:
            first_support = accepted if first_support is None else first_support
            support_since = accepted if support_since is None else support_since
            longest_support = max(longest_support, accepted-support_since)
        else:
            support_since = None
        if separated:
            first_separation = accepted if first_separation is None else first_separation
            peak_separation = max(peak_separation or 0., min(sample["gap_m"]))
        if rebound and first_rebound is None:
            first_rebound = accepted
        for t, quiet in row["quiet_points"]:
            need(event is not None and max(event["time_abs_s"], last_quiet, row["start_abs_s"]) <=
                 t <= accepted+1e-12 and quiet in (None, False, True), "quiet chronology")
            last_quiet = t
            if quiet is True:
                positive_quiet += 1
                quiet_since = t if quiet_since is None else quiet_since
                longest = max(longest, t-quiet_since)
            else:
                quiet_since = None
    reason = end["reason"]
    need(end["time_abs_s"] == accepted and end["state"] == state and end["identity"] == identity,
         "terminal state or cache")
    if failure is not None:
        need(reason == failure["failure"], "failure reason")
    elif reason == "ORIGINAL_DEADLINE":
        need(accepted == deadline and event is not None, "deadline without complete observation")
    elif reason == "FIXED_SEQUENCE_EXHAUSTED_NO_CONTACT":
        need(fixed == 16 and event is None and accepted == tc+16*.05, "missing fixed prefix")
    else:
        need(reason in ("CAPTURE_FEEDBACK_INVALID", "ADOPTION_REJECTED", "STEP_PAST_DEADLINE"),
             "unclassified termination")
    bounds = prediction["first_root_abs_s"]
    t_event = event["time_abs_s"] if event else None
    return {
        "old_outcome": config["old_outcome"], "reason": reason, "end_abs_s": last,
        "adopted_fixed": fixed, "adopted_capture": captures, "accepted_steps": count,
        "failed_step": failure, "actual_event": event, "predicted_root_abs_s": bounds,
        "predicted_foot": prediction["selected_foot"], "landing_success": None,
        "actual_in_predicted_bracket": bounds[0] <= t_event <= bounds[1] if event else None,
        "actual_matches_predicted_foot": event["foot"] == prediction["selected_foot"] if event else None,
        "root_midpoint_error_s": t_event - sum(bounds)/2 if event else None,
        "contact_coverage_s": last-t_event if event else None,
        "first_four_foot_support_abs_s": first_support, "first_separation_abs_s": first_separation,
        "first_rebound_abs_s": first_rebound, "peak_all_foot_clearance_m": peak_separation,
        "loaded_transitions": transitions, "longest_sampled_loaded_s": longest_loaded if event else None,
        "longest_sampled_four_foot_support_s": longest_support if event else None,
        "longest_sampled_quiet_s": longest if event else None,
        "positive_quiet_point_count": positive_quiet,
        "sampled_dwell_100ms": dwell_status(t_event, last, longest, .1),
        "sampled_dwell_1s": dwell_status(t_event, last, longest, 1.),
        "continuous_dwell_certificate": "NOT_ESTABLISHED",
        "max_loaded_foot_slip_mps": max_slip if transitions else None,
        "max_sampled_normal_force_model_n": max_force if event else None,
        "max_normal_force_model_n_per_foot": max_per_foot_force.tolist(),
        "integrals": impulses.tolist(), "min_gap_m_per_foot": min_gap.tolist(),
        "max_gap_m_per_foot": max_gap.tolist(), "max_sampled_vt_mps": max_vt,
        "max_exact_precontact_error": max_exact_error, "min_sampled_path39_margin": min_path_margin,
        "max_geometry_residual_si": geometry_error, "max_model_force_residual_n": force_error,
    }


def main():
    from experiment import ARMS, SIGNED, digest, frozen_inputs, load, rows, write

    out, report = map(Path, sys.argv[1:])
    need(report.resolve().is_relative_to(out.resolve()), "review output outside evidence directory")
    report.mkdir()
    prereg = load(out / "pair.started.json")
    need(prereg["inputs"] == frozen_inputs(), "registered input mismatch")
    prediction = load(SIGNED / "readback/comparison.json")
    model = load(Path("src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json"))["model"]
    comparison = {}
    for arm in ARMS:
        receipt = load(out / f"{arm}.receipt.json")
        for filename, value in receipt["files"].items():
            need(digest(out / filename) == value, "raw byte identity mismatch")
        if receipt.get("process_rc") != 0:
            comparison[arm] = {"reason": "EXECUTION_FAILURE", "receipt": receipt}
            continue
        comparison[arm] = summarize(rows(out/f"{arm}.jsonl"), prereg["inputs"][arm],
                                    prediction[arm], model)
    write(report / "comparison.json", comparison)
    print("Readback verified", {arm: result["reason"] for arm, result in comparison.items()})


if __name__ == "__main__":
    main()
