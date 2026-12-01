"""Verify and analyze the sealed pair without executing its runner."""
import argparse
from collections import Counter
from datetime import datetime, timezone
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import shutil
import tarfile
import sys
import time
import traceback

import numpy as np

from mechanics import HIGH, LOW, SLEW, closure, evaluate, project, require

SUITE = Path(__file__).resolve().parent
PAIR = Path("build/contact_dynamic_causal_pair_20261201")
OUTPUT = Path("build/contact_dynamic_postcontact_support_20261201")
MODEL = Path("src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json")
REVIEW = Path("../ws_aruco_landing-bfd6d961/build/chatgpt_codex")
ARMS = ("CENTER_RELATIVE", "CONTACT_POINT")
DAY = "2026-12-01"
CAP = 16 * 1024**2


def digest(path):
    with path.open("rb") as stream:
        return sha256(stream.read(32 * 1024**2 + 1)).hexdigest()


def load(path):
    return json.loads(path.read_text())


def files_match(entries):
    for path, expected in entries.items():
        require(digest(Path(path)) == expected, f"SHA mismatch: {path}")


def read_pins(path):
    entries = {}
    lines = path.read_text().splitlines()
    require(0 < len(lines) <= 64, "pin cap")
    for line in lines:
        expected, name = line.split("  ", 1)
        require(re.fullmatch(r"[0-9a-f]{64}", expected) and name not in entries,
                "invalid or duplicate pin")
        entries[name] = expected
    return entries


def provenance():
    pins = read_pins(SUITE/"pins.sha256")
    files_match(pins)
    manifest = load(PAIR/"manifest.json")
    for name, value in manifest["artifacts"].items():
        path = PAIR/name
        require(path.stat().st_size == value["bytes"], f"original artifact size: {name}")
        files_match({path: value["sha256"]})
    start = load(PAIR/"pair.started.json")
    # The registration bounds its own compiler/source closure. Current mutable
    # system overview and plan are stage documents, not physical source pins.
    files_match(start["sources_sha256"])
    files_match({PAIR/"runner": start["runner_sha256"]})
    receipt = load(REVIEW/"git_sync_receipts/dynamic-causal-contact-pair-20261201.json")
    acceptance = load(REVIEW/"reviews/dynamic-causal-contact-pair-independent-acceptance-20261201.json")
    require(receipt["remote_verified"] is True and
            receipt["remote_sha"] == receipt["commit_sha"] ==
            "bcb3c250d329670781b993b07392f2c51f91f961" and
            all(receipt[key] == acceptance[key] for key in ("job_id", "result_digest", "reviewed_snapshot")),
            "upstream independent receipt identity")
    # Cross-bind the registration to the upstream archived Tc, original
    # negative result, and sealed per-arm signed-crossing sequence.
    upstream = Path("build/contact_window_rl_interface_20261201/portable-runtime/pair")
    signed = Path("build/contact_dynamic_signed_crossing_20261201")
    joint = Path("build/contact_dynamic_joint_first_touch_witness_20261201/evaluation")
    frozen = load(upstream/"frozen_input.json")
    previous = load(joint/"inputs.json")["arms"]
    for arm, cfg in start["inputs"].items():
        prior = previous[arm]
        with (upstream/f"{arm}.jsonl").open() as stream:
            first = json.loads(next(stream))
            last = json.loads(list(stream)[-1])
        last_adopt = [r for r in last["trace"] if "witness_u0" in r][-1]
        signed_plan = load(signed/f"{arm}.candidate.json")
        require(first["request"] == frozen and cfg["scene"] == frozen["scene"] and
                cfg["target_offset_deck_m"] == frozen["target_offset_deck_m"] and
                cfg["actual_state"] == prior["actual_state"] == last_adopt["actual_after"] and
                cfg["old_outcome"] == prior["old_outcome"] == last["status"] == "TIMEOUT" and
                cfg["previous"]["u"] == prior["previous"] == last_adopt["applied"] and
                [row["u"] for row in cfg["schedule"]] == signed_plan["controls"],
                "raw source identity or sealed plan")
    return start["inputs"], dict(pins=pins, upstream_remote_sha=receipt["remote_sha"],
                                  checked_original_artifacts=manifest["artifacts"],
                                  registered_sources_sha256=start["sources_sha256"])


def error(actual, expected, limit, label):
    actual, expected = np.asarray(actual), np.asarray(expected)
    require(actual.shape == expected.shape, f"{label}: shape")
    residual = float(np.max(np.abs(actual-expected)))
    require(residual <= limit, f"{label}: {residual:.12g} exceeds {limit:g}")
    return residual


def measured(state, u, t, config, model, metrics=None, residuals=None):
    result = evaluate(state, u, t, config, model)
    if metrics is not None:
        for key in ("gap_m", "vn_mps", "vt_mps", "rho_deck_m", "relative_velocity_deck_mps",
                    "fn_model_n", "force_model_ned_n", "energy_j"):
            mismatch = error(result[key], metrics[key], 1e-10, key)
            residuals[key] = max(residuals.get(key, 0.), mismatch)
    return result


def ledger_delta(a, b, mass):
    return np.r_[mass*(b["v_com_ned_mps"]-a["v_com_ned_mps"]),
                 b["angular_momentum_ned_kgm2ps"]-a["angular_momentum_ned_kgm2ps"]]


def impact(point, foot, model):
    from mechanics import rotation, rx
    r = rotation(point["quaternion_wxyz"])
    n = -rx(point["deck_roll_rad"])[:, 2]
    arms = np.array(model["support_points_body_m"])-model["r_bg_body_m"]
    inertia = np.array(model["inertia_com_body_kgm2"])
    arm_n = np.cross(arms[foot], r.T @ n)
    mass = 1/(1/model["mass_kg"]+arm_n @ np.linalg.solve(inertia, arm_n))
    vn = point["vn_mps"][foot]
    speed = math.hypot(vn, model["smooth_positive_epsilon_mps"])
    close = (speed-vn)/2
    return dict(foot=foot, effective_mass_kg=mass,
                vn_mps=vn, vt_mps=point["vt_mps"][foot],
                impulse_proxy_ns=(1+model["restitution"])*mass*close,
                energy_proxy_j=.5*mass*close**2,
                separating_speed_proxy_mps=(speed+vn)/2+model["restitution"]*close)


def analyze(rows, config, model):
    origin = config["epoch_origin_s"]
    t = config["tc_abs_s"]
    deadline = config["mission_deadline_abs_s"]
    scene = config["scene"]
    tick, dt = scene["planning_step_s"], scene["plant_step_s"]
    require(scene["seed"] == 0 and (origin, t, deadline, tick, dt) ==
            (1000., 1001., 1002., .05, .005), "frozen clock or seed")
    start = config["actual_state"]
    expected_state = dict(contacted=False, packed=[*start["p_com_ned_m"], *start["v_com_ned_mps"],
                                                 *start["quaternion_wxyz"], *start["omega_body_frd_radps"]])
    old = u = config["previous"]["u"]
    identity = config["previous"]["identity"]
    mass = model["mass_kg"]
    res, budgets, endpoints, adoptions, quiet_points = {}, [], [], [], []
    require(rows[0]["kind"] == "START" and rows[0]["state"] == expected_state and
            rows[0]["arm"] == config["arm"] and rows[0]["time_abs_s"] == t and
            rows[0]["previous"] == u and rows[0]["previous_identity"] == identity, "start identity")
    measured(expected_state, u, t-origin, config, model, rows[0]["metrics"], res)
    count, steps = 0, 0
    event, event_u = None, None
    for line, row in enumerate(rows[1:-1], 2):
        if row["kind"] == "ADOPT":
            require(steps == 10*count and t == row["time_abs_s"] == config["tc_abs_s"]+count*tick
                    and row["created_abs_s"] == t and row["epoch"] == row["source_epoch"] == config["epoch"]
                    and row["old"] == u and row["old_id"] == identity and row["sequence"] == 20+count
                    and row["before"] == expected_state, "adoption identity or clock")
            old, u, identity = u, row["u"], row["identity"]
            source = "SEALED_FIXED" if count < 16 else "SYNTHETIC_CAPTURE"
            require(row["source"] == source and identity == f"{source}:{20+count}", "source identity")
            require(np.isfinite(u).all() and np.all(np.array(u) >= LOW) and np.all(np.array(u) <= HIGH)
                    and np.all(np.abs(np.subtract(u, old)) <= SLEW), "adopted box or slew")
            if count < 16:
                require(event is None and row["forecast_available_abs_s"] is None
                        and u == config["schedule"][count]["u"], "fixed sequence changed")
                expected_state = dict(contacted=False, packed=expected_state["packed"][:10]+u[1:])
            else:
                require(event is not None and event["time_abs_s"] < t and
                        row["forecast_available_abs_s"] == t, "capture before causal evidence")
            require(expected_state == row["state"], "adoption changed actual state")
            point = measured(expected_state, u, t-origin, config, model, row["metrics"], res)
            if count >= 16:
                requested = point["requested_u"]
                clipped = project(np.asarray(old), requested)
                mismatch = error(clipped, u, 1e-11, "feedback")
                res["feedback"] = max(mismatch, res.get("feedback", 0.))
                adoptions.append(dict(point, source_line=line, time_abs_s=t, u=u, old=old, identity=identity,
                                      relative_servo_delta_vs_hold_radps2=(np.subtract(u[1:], old[1:]))/scene["contact"][-1],
                                      relative_com_acc_delta_vs_hold_mps2=(u[0]-old[0])*point["thrust_alignment"]/mass,
                                      foot_acc_without_contact_mps2=(point["foot_acc_terms_mps2"].sum(axis=1) -
                                          point["foot_acc_terms_mps2"][:, 3]-point["foot_acc_terms_mps2"][:, 6]),
                                      request_minus_adopted=requested-u,
                                      unclipped_minus_actual_servo_acc_radps2=(requested[1:]-u[1:])/scene["contact"][-1],
                                      unclipped_minus_actual_com_acc_mps2=(requested[0]-u[0])*point["thrust_alignment"]/mass))
            count += 1
            continue
        require(row["kind"] == "STEP" and not row["failure"] and row["before"] == expected_state
                and row["identity"] == identity and row["u"] == u and row["old"] == old
                and row["start_abs_s"] == t and abs(row["start_epoch_s"]+origin-t) < 2e-12
                and row["dt_s"] == dt and t < row["end_abs_s"] <= deadline
                and abs(row["end_abs_s"]-t-dt) < 2e-12, "step chain")
        was_contacted = expected_state["contacted"]
        expected_state = row["next_or_trial"]
        before_t = row["start_epoch_s"]
        end_t = before_t+dt
        t = row["end_abs_s"]
        steps += 1
        end = measured(expected_state, u, end_t, config, model, row["metrics"], res)
        pre = row["precontact_duration_s"]
        require(0 <= pre <= dt and abs(math.fsum(row["post_dt_s"])+pre-dt) < 1e-12
                and len(row["quiet_points"]) == len(row["post_dt_s"]), "accepted split")
        full_ledger = np.array(row["integrals"])
        begin = measured(row["before"], u, before_t, config, model)
        mismatch = error(ledger_delta(begin, end, mass), full_ledger[4:10], 2e-8, "source momentum ledger")
        res["momentum_ledger"] = max(mismatch, res.get("momentum_ledger", 0.))
        if row["event"] is not None:
            e = row["event"]
            require(event is None and not was_contacted and expected_state["contacted"] and
                    e["left"]["contacted"] is False and row["event_provenance"] == "ORIGINAL_EVALUATOR_EVENT"
                    and e["time_abs_s"] == origin+e["time_epoch_s"] and
                    abs(e["time_epoch_s"]-before_t-pre) < 1e-12 and 0 < pre < dt and count == 16,
                    "actual event provenance")
            left = measured(e["left"], u, e["time_epoch_s"], config, model, e["metrics"], res)
            foot = e["foot"]
            require(foot == np.argmin(left["gap_m"]) and abs(left["gap_m"][foot]) < 1e-10
                    and left["vn_mps"][foot] < 0 and min(e["metrics"]["terminal42"]) >= -1e-10,
                    "invalid actual crossing")
            event = dict(left, time_abs_s=e["time_abs_s"], source_line=line,
                         original_terminal42_margin=min(e["metrics"]["terminal42"]),
                         u=u, old=old, impact_proxy=impact(left, foot, model))
            event_u = u
            begin = measured(dict(e["left"], contacted=True), u, e["time_epoch_s"], config, model)
            # Original precontact records have zero normal impulse. Translation
            # and angular pre-integrals are exactly the pre-segment momentum change.
            pre_momentum = ledger_delta(measured(row["before"], u, before_t, config, model), left, mass)
            full_ledger[4:10] -= pre_momentum
        else:
            require(row["event_provenance"] is None and was_contacted == expected_state["contacted"],
                    "unwitnessed contact transition")
        if not expected_state["contacted"]:
            continue
        length = dt-pre
        time_q = before_t+pre
        for half, (stamp, value) in zip(row["post_dt_s"], row["quiet_points"]):
            time_q += half
            require(half > 0 and abs(time_q+origin-stamp) <= 2e-12 and type(value) is bool,
                    "quiet point identity")
            quiet_points.append((stamp, value))
        require(row["quiet_points"][-1][1] == all(end["quiet_gates"].values()), "quiet endpoint mismatch")
        endpoints.append(dict(end, time_abs_s=t, source_line=line, u=u, old=old, identity=identity))
        budgets.append(dict(time=t, original=full_ledger, sample_begin=begin, sample_end=end,
                            duration=length, split_event=pre > 0))
    end_row = rows[-1]
    require(end_row["kind"] == "END" and end_row["reason"] == "ORIGINAL_DEADLINE" and
            end_row["state"] == expected_state and end_row["time_abs_s"] == deadline == t
            and end_row["identity"] == identity and steps == 200 and count == 20
            and end_row["landing_success"] is None and event is not None, "end identity")
    return summarize(event, event_u, adoptions, endpoints, budgets, quiet_points, res, config, model)


def trapezoids(parts, field):
    return sum(part["duration"]*.5*(part["sample_begin"][field]+part["sample_end"][field])
               for part in parts)


def summarize(event, event_u, adoptions, endpoints, budgets, quiet_points, res, config, model):
    cf = closure(event, event_u, adoptions, config, model)
    latest = cf["latest_quiet_abs_s"]
    unloading = next(p for p in endpoints if not any(p["fn_model_n"]))
    airborne = next(p for p in endpoints if min(p["gap_m"]) > 0 and
                    not any(p["fn_model_n"]) and max(p["vn_mps"]) > 0)
    at_latest = next(p for p in endpoints if p["time_abs_s"] == latest)
    require(bool(quiet_points), "no quiet observations")
    false_times = [event["time_abs_s"], *(t for t, q in quiet_points if not q),
                   config["mission_deadline_abs_s"]]
    largest_false_gap = max(math.nextafter(b-a, math.inf) for a, b in zip(false_times, false_times[1:]))
    marks = [adoptions[0]["time_abs_s"], unloading["time_abs_s"], airborne["time_abs_s"],
             latest, config["mission_deadline_abs_s"]]
    phases = {}
    for start, end in zip([event["time_abs_s"]]+marks[:-1], marks):
        parts = [p for p in budgets if start < p["time"] <= end]
        if not parts:
            continue
        a, b = parts[0]["sample_begin"], parts[-1]["sample_end"]
        ledger = sum(p["original"] for p in parts)
        approx = trapezoids(parts, "ledger_rate")
        foot = trapezoids(parts, "foot_acc_terms_mps2")
        com = trapezoids(parts, "com_acc_terms_mps2")
        omega = trapezoids(parts, "omega_acc_terms_radps2")
        phases[str(end)] = dict(start_abs_s=start, end_abs_s=end,
            original_normal_impulse_ns=ledger[:4],
            exact_contact_normal_delta_vn_from_original_ledger_mps=sum(ledger[:4])/model["mass_kg"],
            measured_com_delta_vn_minus_exact_contact_term_mps=(
                b["com_vn_mps"]-a["com_vn_mps"]-sum(ledger[:4])/model["mass_kg"]),
            original_force_and_angular_impulse=ledger[4:10],
            original_post_work_deck_dissipation_j=None if parts[0]["split_event"] else ledger[10:],
            split_row_mixed_pre_post_work_deck_dissipation_j=ledger[10:] if parts[0]["split_event"] else None,
            sample_trapezoid_ledger=approx, original_minus_trapezoid_impulse=ledger[:10]-approx[:10],
            com_delta_vn_mps=b["com_vn_mps"]-a["com_vn_mps"], com_delta_vn_terms_mps=com,
            foot_delta_vn_mps=b["vn_mps"]-a["vn_mps"], foot_delta_vn_terms_mps=foot,
            body_delta_omega_radps=b["omega_frd_radps"]-a["omega_frd_radps"],
            body_delta_omega_terms_radps=omega,
            com_trapezoid_residual_mps=b["com_vn_mps"]-a["com_vn_mps"]-sum(com),
            foot_trapezoid_residual_mps=b["vn_mps"]-a["vn_mps"]-foot.sum(axis=1),
            omega_trapezoid_residual_radps=b["omega_frd_radps"]-a["omega_frd_radps"]-omega.sum(axis=0))
    cf.update(actual_min_gap_m_per_foot=np.min([p["gap_m"] for p in endpoints], axis=0),
              actual_latest_quiet_passes=at_latest["quiet_gates"],
              actual_latest_foot_gap_excess_m=np.maximum(0., abs(at_latest["gap_m"])-.002),
              actual_latest_force_deficit_n=max(0., .02-sum(at_latest["fn_model_n"])),
              actual_latest_relative_roll_change_rad=at_latest["relative_rotation_vector_rad"][0]-
              event["relative_rotation_vector_rad"][0],
              actual_latest_gap_span_margin_m=.004-np.ptp(at_latest["gap_m"]))
    foot_events = []
    for foot in range(4):
        transitions = []
        loaded = False
        for p in endpoints:
            now = bool(p["fn_model_n"][foot] > 0.)
            if now != loaded:
                transitions.append([p["time_abs_s"], "LOAD" if now else "UNLOAD"])
            loaded = now
        foot_events.append(transitions)
    return dict(event=event, closure=cf, adoptions=adoptions, samples=endpoints,
                phase_integrals=phases, first_unload_sample=unloading, first_rebound_sample=airborne, geometry_and_command_residuals_si=res,
                original_impulses_per_foot_ns=sum(p["original"][:4] for p in budgets),
                first_sample_unloaded_abs_s=unloading["time_abs_s"],
                first_sample_rebound_abs_s=airborne["time_abs_s"],
                foot_sample_load_transitions=foot_events,
                quiet_false_count=sum(not q for _, q in quiet_points),
                quiet_sample_count=len(quiet_points), largest_false_quiet_gap_s=largest_false_gap,
                first_false_quiet_abs_s=next(t for t, q in quiet_points if not q),
                quiet_100ms="CONTINUOUS_EXCLUDED" if largest_false_gap < .1 else "UNKNOWN",
                contact_observation_s=config["mission_deadline_abs_s"]-event["time_abs_s"],
                quiet_1s="NOT_OBSERVED", latest_sample=at_latest,
                quiet_gate_endpoint_pass_counts=dict(Counter(k for p in endpoints
                                                        for k, ok in p["quiet_gates"].items() if ok)),
                peak_sampled_total_normal_n=max(sum(p["fn_model_n"]) for p in endpoints))


def encode(obj):
    if isinstance(obj, (np.ndarray, np.generic)):
        return obj.tolist()
    raise TypeError(type(obj).__name__)


def save(path, data):
    path.write_text(json.dumps(data, default=encode, allow_nan=False, sort_keys=True,
                               separators=(",", ":"))+"\n")


def read_rows(arm):
    return [json.loads(line) for line in (PAIR/f"{arm}.jsonl").read_text().splitlines()]


def main():
    from figures import draw
    from negatives import checks
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--compare", type=Path)
    parser.add_argument("--development-failure", type=Path)
    args = parser.parse_args()
    start = time.monotonic()
    out = args.out.resolve()
    require(out == OUTPUT.resolve() or out.is_relative_to(Path("/tmp")), "output outside allowed scope")
    require(args.compare is None or out.is_relative_to(Path("/tmp")), "review output must use /tmp")
    require(args.compare or datetime.now(timezone.utc).date().isoformat() == DAY, "author UTC day")
    require(shutil.disk_usage(out.parent).free >= 512*1024**2, "free space budget")
    out.mkdir()
    try:
        inputs, identity = provenance()
        model = load(MODEL)["model"]
        reports, raw = {}, {}
        for arm in ARMS:
            raw[arm] = read_rows(arm)
            reports[arm] = analyze(raw[arm], inputs[arm], model)
        signed_readback = load(Path("build/contact_dynamic_signed_crossing_20261201/readback/comparison.json"))
        accepted = load(PAIR/"review/comparison.json")
        for arm, report in reports.items():
            event, prediction = report["event"], signed_readback[arm]
            a, b = prediction["first_root_abs_s"]
            require(a <= event["time_abs_s"] <= b and event["impact_proxy"]["foot"] == prediction["selected_foot"]
                    and event["time_abs_s"] == accepted[arm]["actual_event"]["time_abs_s"]
                    and accepted[arm]["old_outcome"] == "TIMEOUT", "frozen comparison identity")
            report["reference_bracket_abs_s"] = [a, b]
            report["old_outcome"] = accepted[arm]["old_outcome"]
        tests = checks(raw, inputs, model, reports)
        (out/"tests.log").write_text("\n".join(tests)+"\n")
        draw(reports, out)
        for arm, result in reports.items():
            save(out/f"{arm}.samples.json", result.pop("samples"))
        units = dict(com_acc_columns=["gravity", "thrust", "deck_translation", "contact", "deck_rotation"],
                     foot_acc_extra_columns=["servo", "contact_moment", "gyro", "rotating_lever_arm"],
                     omega_acc_rows=["servo", "contact_moment", "gyro"],
                     original_ledger=["four normal impulses N s", "net translation N s",
                                      "net angular N m s", "control/deck/dissipation J"],
                     timestamps="absolute seconds unless stated",
                     source_line="one-based line of original matching arm JSONL")
        save(out/"diagnosis.json", dict(arms=reports, units=units, sample_period_s=.005,
                                       qualification="2/8", new_trial_count=0))
        save(out/"provenance.json", identity)
        source_paths = sorted(p for p in SUITE.iterdir() if p.suffix in {".py", ".sha256"})
        docs = [Path("docs/reference/CONTACT_DYNAMIC_POSTCONTACT_SUPPORT.md"),
                Path("docs/guides/CONTACT_DYNAMIC_POSTCONTACT_SUPPORT_BUILD.md"),
                Path("docs/reference/SYSTEM_OVERVIEW.md"), Path("docs/plans/NEXT_DEVELOPMENT_PLAN.md")]
        with tarfile.open(out/"source_snapshot.tar", "w") as archive:
            for path in source_paths+docs:
                rel = path.resolve().relative_to(Path.cwd())
                info = tarfile.TarInfo(str(rel))
                info.size = path.stat().st_size
                with path.open("rb") as stream:
                    archive.addfile(info, stream)
        failed_check = args.development_failure
        if args.compare and (args.compare/"development_failure.log").is_file():
            failed_check = args.compare/"development_failure.log"
        if failed_check:
            require(failed_check.stat().st_size <= 64*1024, "development log budget")
            shutil.copyfile(failed_check, out/"development_failure.log")
        science_files = sorted(p.name for p in out.iterdir())
        if args.compare:
            for name in science_files:
                require(digest(out/name) == digest(args.compare/name), f"readback mismatch: {name}")
        files_match(identity["pins"])
        require(time.monotonic()-start < (900 if args.compare else 2700), "runtime budget")
        require(args.compare or datetime.now(timezone.utc).date().isoformat() == DAY, "author UTC day")
        require(shutil.disk_usage(out).free >= 512*1024**2, "free space budget")
        save(out/"execution.json", dict(elapsed_s=time.monotonic()-start, utc=datetime.now(timezone.utc).isoformat(),
            reviewed_byte_identical=science_files if args.compare else [], python=sys.version.split()[0],
            numpy=np.__version__, matplotlib=sys.modules["matplotlib"].__version__,
            analysis_only=True, writer_limit_s=2700, review_limit_s=900, evidence_limit_bytes=CAP))
        index = "".join(f"{digest(p)}  {p.name}\n" for p in sorted(out.iterdir()))
        require(sum(p.stat().st_size for p in out.iterdir())+len(index) <= CAP, "evidence size budget")
        (out/"SHA256SUMS").write_text(index)
        print(f"Verified {len(identity['pins'])} pins, {len(tests)} offline checks; outputs: {out}")
    except Exception:
        (out/"failure.log").write_text(traceback.format_exc())
        raise


if __name__ == "__main__":
    main()
