#!/usr/bin/env python3
"""Single-invocation search and independently callable continuous numerical verification."""
import argparse
import ctypes as ct
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import signal
import time
import traceback

import numpy as np
import scipy

HERE = Path(__file__).resolve().parent
RUNTIME = Path("build/contact_window_rl_interface_20261201/portable-runtime")
PAIR = RUNTIME / "pair"
CONFIG = Path("src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json")
REVIEWS = Path("../ws_aruco_landing-bfd6d961/build/chatgpt_codex/reviews")
ARMS = ("CENTER_RELATIVE", "CONTACT_POINT")
TC, DEADLINE = 1001., 1002.
FORECAST = dict(source="KNOWN_MOTION_SYNTHETIC", sample_abs_s=TC, available_abs_s=TC,
                issued_abs_s=TC, valid_from_abs_s=TC, valid_to_abs_s=DEADLINE,
                uncertainty="UNCALIBRATED_KNOWN_ANALYTIC")
SCALE = np.array([30., 1.5, 1.5, 1.5])
LOW = np.array([0., -1.5, -1.5, -1.5])
SLEW = np.array([3., .15, .15, .15])
GAP = np.arange(0, 20, 5)
FOOTPRINT = np.setdiff1d(np.arange(20), GAP)
BUDGET = 1e-10
ROOT_WIDTH = 1e-6


def load(path):
    return json.loads(path.read_text())


def save(path, data):
    with path.open("x") as stream:
        json.dump(data, stream, allow_nan=False, indent=2)
        stream.write("\n")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(ok, message):
    if not ok:
        raise ValueError(message)


def input_records():
    pins = {}
    for line in (HERE / "pins.sha256").read_text().splitlines():
        expected, name = line.split(maxsplit=1)
        require(sha(Path(name)) == expected, f"pin mismatch: {name}")
        pins[name] = expected
    require(len(pins) == 18, "pin count")
    spec = importlib.util.spec_from_file_location(
        "prior_diagnosis", HERE.parent / "contact_dynamic_reachability_offline/analyze.py")
    prior = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(prior)
    provenance = prior.verify(Path("."), RUNTIME, REVIEWS)
    ref = load(PAIR / "frozen_input.json")
    manifest = load(PAIR / "manifest.json")
    require(ref["aircraft_frame"] == "COM_NED_BODY_FRD" and
            ref["epoch_origin_s"] == 1000. and ref["precontact_terminal_time_abs_s"] == TC and
            ref["mission_deadline_abs_s"] == DEADLINE and
            ref["scene"]["seed"] == manifest["seed"] == 0 and
            ref["scene"]["heave"] == [.01, .5, .15] and
            ref["scene"]["roll"] == [.02617993877991494, .45, .1] and
            ref["target_offset_deck_m"] == [0, .01, 0], "scene/frame/time identity")
    outcomes = {}
    pairs = load(PAIR / "pair.json")
    require(tuple(pair["arm"] for pair in pairs) == ARMS, "arm identities")
    for pair in pairs:
        arm = pair["arm"]
        records = prior.read_jsonl(PAIR / (arm + ".jsonl"))
        lib = provenance["archive_payload"][f"{arm}/lib/libacados_ocp_solver_terminal_landing.so"]
        require(lib == manifest["library_sha256"][arm], "archived library identity")
        # Audit immutable records only. The prior audit reads the old trace without executing it.
        require(records[0]["request"] == ref and records[1]["loaded_library_sha256"] == lib,
                "trace scene and loaded library")
        end = records[-1]
        require(end["status"] == "TIMEOUT" and not end["contacted"] and
                end["decision_time_abs_s"] == DEADLINE and
                end["dwell_100ms"] == end["dwell_1s"] == "NOT_OBSERVED" and
                {k: v for k, v in end.items() if k != "trace"} == pair["terminal"],
                "old negative outcome")
        tasks = [row for row in end["trace"] if row["kind"] == "TASK"]
        require(len(tasks) == 20, "TASK count")
        adopted, tc = tasks[-2:]
        x, u = adopted["actual_after"], adopted["applied"]
        require(adopted["time_s"] == TC - .05 and adopted["owner_terminal_eligible"] and
                u == adopted["witness_u0"] and x["omega_body_frd_radps"] == u[1:] and
                tc["time_s"] == TC and not tc["owner_terminal_eligible"] and
                tc["previous_identity"] == "TERMINAL_U0:19" and tc["previous_control"] == u and
                tc["previous_adopted_s"] == adopted["time_s"], "actual Tc adoption chain")
        capture = end["trace"][20]
        require(capture["kind"] == "CAPTURE_ADOPTION" and capture["time_s"] == TC and
                capture["previous_identity"] == tc["previous_identity"] and
                capture["previous"] == u, "handover predecessor")
        values = x["p_com_ned_m"] + x["v_com_ned_mps"] + x["quaternion_wxyz"]
        error = prior.audit_state(x, prior.deck(ref["scene"], TC, ref["target_offset_deck_m"]),
                                  tc["actual_metrics"])
        outcomes[arm] = dict(state=values, actual_state=x, previous=u,
                             previous_identity=tc["previous_identity"],
                             previous_adopted_abs_s=tc["previous_adopted_s"],
                             archived_tc_metrics=tc["actual_metrics"], archive_metric_error=error,
                             old_outcome=end["status"], old_dwell=[end["dwell_100ms"], end["dwell_1s"]])
    return ref, outcomes, dict(pins=pins, prior_archive=provenance, forecast=FORECAST)


class Model:
    def __init__(self, library, ref):
        self.lib = ct.CDLL(str(library.resolve()))
        self.lib.witness_configure.argtypes = [ct.c_char_p, ct.c_char_p]
        require(self.lib.witness_configure(os.fsencode(CONFIG), os.fsencode(PAIR / "frozen_input.json")),
                "C++ config rejected")
        arr = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
        self.lib.witness_point.argtypes = [arr, arr, arr, ct.c_double, ct.c_double, arr, arr]
        self.lib.witness_interval.argtypes = [arr, arr, arr, ct.c_double, ct.c_double, arr]
        self.lib.witness_grid.argtypes = [arr, arr, arr, arr]
        self.model = load(CONFIG)["model"]
        self.mass = self.model["mass_kg"]
        self.gravity = self.model["gravity_mps2"]
        self.inertia = np.linalg.inv(self.model["inertia_com_body_kgm2"])
        self.inertia_norm = np.linalg.norm(self.inertia, 2)
        self.arms = np.vstack([self.model["support_points_body_m"], self.model["r_bc_body_m"]])
        self.arms -= self.model["r_bg_body_m"]
        self.offset = np.linalg.norm(ref["target_offset_deck_m"])
        self.heave = ref["scene"]["heave"]
        self.roll = ref["scene"]["roll"]
        self.vd = abs(self.heave[0] * self.heave[1])
        self.ad = self.vd * abs(self.heave[1])
        self.od = abs(self.roll[0] * self.roll[1])
        self.alphad = self.od * abs(self.roll[1])

    def point(self, x, u, previous, t, h):
        y, row = np.empty(10), np.empty(110)
        require(self.lib.witness_point(x, u, previous, 1.0 + t, h, y, row),
                f"frozen exact_zoh/evaluate rejected point at {TC+t+h:.9f}")
        require(np.isfinite(row).all() and np.isfinite(y).all(), "nonfinite point output")
        return y, row

    def interval(self, x, y, u, t, h):
        row = np.empty(20)
        require(self.lib.witness_interval(x, y, u, 1.0 + t, h, row),
                f"frozen interval_lower_bounds rejected interval at {TC+t:.9f}")
        return row

    def grid(self, x, previous, u):
        rows = np.empty((176, 110))
        require(self.lib.witness_grid(x, previous, u, rows) and np.isfinite(rows).all(),
                "frozen exact grid rejected")
        return rows

    def derivative_bounds(self, x, u, t, h):
        """Bound rho, rho_dot and rho_ddot over one hold for all feet and center."""
        from scipy.spatial.transform import Rotation
        phi = self.roll[0] * np.sin(self.roll[1] * (1 + t) + self.roll[2])
        n = np.array([0., np.sin(phi), -np.cos(phi)])
        p_deck = [0., 0., self.heave[0] * np.sin(self.heave[1] * (1 + t) + self.heave[2])]
        rotation = Rotation.from_quat(x[[7, 8, 9, 6]])
        r0 = x[:3] + rotation.apply(self.arms) - p_deck
        a, ob = self.gravity + u[0] / self.mass, np.linalg.norm(u[1:])
        length = np.linalg.norm(self.arms, axis=1)
        vr = np.linalg.norm(x[3:6]) + a * h + self.vd + ob * length
        r = np.linalg.norm(r0, axis=1) + h * vr
        rho_dot = vr + self.od * r
        rho_ddot = ((self.alphad + self.od**2) * r + 2 * self.od * vr +
                    a + ob**2 * length + self.ad)
        b = np.cross(self.arms, rotation.inv().apply(n))
        denominator = 1 / self.mass + np.einsum("ni,ij,nj->n", b, self.inertia, b)
        denominator_delta = 2 * length**2 * self.inertia_norm * (ob + self.od) * h
        mass_upper = 1 / np.maximum(1 / self.mass, denominator - denominator_delta)
        return r, rho_dot, rho_ddot, mass_upper


def foot_velocity(row):
    return row[81:93].reshape(4, 3)


def selected_foot(model, x, previous):
    return int(np.argmin(model.point(x, previous, previous, 0., 0.)[1][GAP]))


def command_margins(u, previous):
    delta = np.diff(np.vstack((previous, u)), axis=0)
    return np.stack(((u - LOW) / SCALE, (SCALE - u) / SCALE,
                     1 - delta / SLEW, 1 + delta / SLEW), axis=1)


def search_margins(rows, selected):
    # Geometry and attitude agree at both sides of a command switch.
    # Box/slew remain constant within a hold. The verifier retains full rows.
    starts = rows[::11]
    terminal = rows[-2]
    geo_indices = np.r_[0:20, 36:39]
    pre_root = rows[:-1][np.arange(175) % 11 != 10]
    return np.concatenate((pre_root[:, geo_indices].ravel(), starts[:, 20:36].ravel(),
                           terminal[59:81], terminal[93:105], [-rows[-1, GAP[selected]]]))


def search(model, entry, output, arm):
    from scipy.optimize import minimize

    require(scipy.__version__ == "1.8.0", "frozen SLSQP version")
    require(shutil.disk_usage(output).free >= 512 * 2**20, "free space budget")
    x, previous = map(np.asarray, (entry["state"], entry["previous"]))
    selected = selected_foot(model, x, previous)
    initial = np.tile(np.clip(previous, LOW, SCALE) / SCALE, 16)
    hover = np.array([model.mass * model.gravity, 0., 0., 0.])
    effort_scale = np.array([hover[0], 1.5, 1.5, 1.5])
    t0 = time.monotonic()
    latest = (None, None)
    best_recorded = initial.copy()
    evaluations = 0

    def evaluate(z):
        nonlocal latest, evaluations
        if latest[0] is not None and np.array_equal(z, latest[0]):
            return latest[1]
        u = z.reshape(16, 4) * SCALE
        rows = model.grid(x, previous, u)
        velocity = foot_velocity(rows[-1])
        delta = np.diff(np.vstack((previous, u)), axis=0)
        cost = (np.sum((delta / SLEW)**2) + np.sum(((u - hover) / effort_scale)**2) +
                np.sum((velocity[:, :2] / .15)**2) + ((velocity[selected, 2] + .01) / .05)**2)
        margins = search_margins(rows, selected)
        latest = (z.copy(), (float(cost), margins))
        evaluations += 1
        return latest[1]

    def record(stream, z, kind):
        cost, margins = evaluate(z)
        stream.write(json.dumps(dict(kind=kind, evaluations=evaluations, objective=cost,
                                     min_margin=float(margins.min()),
                                     worst_row=int(margins.argmin()),
                                     controls=(z.reshape(16, 4) * SCALE).tolist())) + "\n")
        stream.flush()

    def deadline(_signum, _frame):
        raise TimeoutError("180 s wall budget; no restart")

    stem = output / arm
    with stem.with_suffix(".iterations.jsonl").open("x") as stream:
        def callback(z):
            nonlocal best_recorded
            best_recorded = z.copy()
            record(stream, z, "major_iteration")

        old_handler = signal.signal(signal.SIGALRM, deadline)
        # The user budget covers the entire invocation including startup evaluation.
        signal.setitimer(signal.ITIMER_REAL, max(.001, 180 - (time.monotonic() - t0)))
        try:
            record(stream, initial, "initial")
            save(stem.with_suffix(".attempt.json"), dict(arm=arm, forecast=FORECAST, entry=entry,
                                                       selected_foot=selected, maxiter=100, wall_s=180,
                                                       initial=(initial.reshape(16, 4) * SCALE).tolist()))
            result = minimize(lambda z: evaluate(z)[0], initial, method="SLSQP",
                              bounds=list(zip(np.tile(LOW / SCALE, 16), np.ones(64))),
                              constraints=[dict(type="ineq", fun=lambda z: evaluate(z)[1])],
                              callback=callback, options=dict(maxiter=100, ftol=1e-10))
            z = result.x
            status = dict(success=bool(result.success), status=int(result.status),
                          message=str(result.message), iterations=int(result.nit),
                          function_evaluations=int(result.nfev))
        except Exception as error:
            z = best_recorded
            status = dict(success=False, message=str(error), traceback=traceback.format_exc())
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0.)
            signal.signal(signal.SIGALRM, old_handler)
        invocation_elapsed = time.monotonic() - t0
        record(stream, z, "returned" if "status" in status else "last_recorded_iterate")
    u = z.reshape(16, 4) * SCALE
    rows = model.grid(x, previous, u)
    cost, margins = evaluate(z)
    save(stem.with_suffix(".candidate.json"), dict(arm=arm, forecast=FORECAST, entry=entry,
         selected_foot=selected, optimizer=status, elapsed_s=invocation_elapsed,
         model_evaluations=evaluations, controls=u.tolist(), objective=cost,
         search_margins=margins.tolist(), row_at_bracket_left=rows[-2].tolist(),
         row_at_nominal_end_root_continuation=rows[-1].tolist()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("test", "search", "verify"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--report-dir", type=Path,
                        help="new directory for independent verification outputs")
    args = parser.parse_args()
    require(args.report_dir is None or args.action == "verify",
            "--report-dir is exclusive to verification")
    output = args.output
    ref, entries, provenance = input_records()
    require(shutil.disk_usage(output).free >= 512 * 2**20, "free space budget")
    library = output / "libwitness.so"
    model = Model(library, ref)
    if args.action == "test":
        from regression import run
        run(model, entries)
        return
    if args.action == "search":
        require(not any((output / f"{arm}.attempt.json").exists() for arm in ARMS),
                "search attempt already consumed; verify only")
        save(output / "inputs.json", dict(arms=entries, provenance=provenance,
                                         library_sha256=sha(library), scipy=scipy.__version__,
                                         numpy=np.__version__))
        for arm in ARMS:
            print(f"start frozen SLSQP {arm}", flush=True)
            try:
                search(model, entries[arm], output, arm)
            except Exception as error:
                save(output / f"{arm}.search_failure.json",
                     dict(message=str(error), traceback=traceback.format_exc()))
            print(f"end frozen SLSQP {arm}", flush=True)
        return

    from verify import verify_candidate
    original = load(output / "inputs.json")
    require(original["arms"] == entries and original["provenance"] == provenance,
            "search and verifier inputs differ")
    reports = args.report_dir or output
    if args.report_dir is not None:
        reports.mkdir()
    summary = {}
    for arm in ARMS:
        path = output / f"{arm}.candidate.json"
        if path.exists():
            candidate = load(path)
            require(candidate["arm"] == arm and candidate["entry"] == entries[arm] and
                    candidate["forecast"] == FORECAST, "candidate binding")
            result = verify_candidate(model, entries[arm], candidate)
            result["candidate_sha256"] = sha(path)
            result["verifier_library_sha256"] = sha(library)
            result["outcome"] = (result["continuous_status"] if candidate["optimizer"]["success"]
                                 else "UNKNOWN")
            result["optimizer_accepted"] = candidate["optimizer"]["success"]
        else:
            failure = output / f"{arm}.search_failure.json"
            result = dict(outcome="UNKNOWN", continuous_status="UNKNOWN", samples=[],
                          rejection_reasons=[load(failure)["message"] if failure.exists()
                                             else "no sealed candidate available"])
        save(reports / f"{arm}.verification.json", result)
        summary[arm] = dict(outcome=result["outcome"], old_outcome=entries[arm]["old_outcome"],
                            continuous_status=result["continuous_status"],
                            optimizer=result.get("optimizer"), event=result.get("event"),
                            nominal_end=result.get("nominal_end"), continuous_prefix=dict(
                                checked_intervals=result.get("checked_intervals"),
                                last_proven_abs_s=result.get("last_proven_abs_s")),
                            rejection_reasons=result["rejection_reasons"])
    save(reports / "comparison.json", summary)


if __name__ == "__main__":
    import sys
    sys.modules["witness"] = sys.modules[__name__]
    main()
