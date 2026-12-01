"""Run one bounded SLSQP and independently read back the saved candidate."""
import argparse
import json
import shutil
import signal
import time

import numpy as np
import scipy
from scipy.optimize import minimize

from prefix import (CENTER, DESIGN, OUT, constraints, derivative_bounds, load_model)
from entry import (FORECAST, GAP, LOW, SCALE, SLEW, crossing, foot_velocity, load,
                   require, save, search_margins, selected_foot, sha, support_margins,
                   verify as verify_entry)


# Search objective, scaling, and sampled gates from frozen entry.py
# SHA-256 e10baab8f331c3d2c96f720c86973983c59763ce5b16383d8560da3cf9268d17.
def solve(model, entry, old, out):
    require(scipy.__version__ == "1.8.0", "frozen SLSQP version")
    x, previous = map(np.asarray, (entry["state"], entry["previous"]))
    initial = np.asarray(old["controls"])
    crossing.check_commands(initial, previous)
    foot = selected_foot(model, x, previous)
    require(foot == old["selected_foot"], "selected-foot identity")
    hover = np.array([model.mass * model.gravity, 0., 0., 0.])
    effort_scale = np.array([hover[0], 1.5, 1.5, 1.5])
    latest = (None, None)
    evaluations = 0
    last = (initial / SCALE).ravel()

    bounds = derivative_bounds(model, x)

    def evaluate(z):
        nonlocal latest, evaluations
        if latest[0] is not None and np.array_equal(z, latest[0]):
            return latest[1]
        u = z.reshape(16, 4) * SCALE
        rows = model.grid(x, previous, u)
        velocity = foot_velocity(rows[-1])
        delta = np.diff(np.vstack((previous, u)), axis=0)
        cost = (np.sum((delta / SLEW)**2) + np.sum(((u - hover) / effort_scale)**2) +
                np.sum((velocity[:, :2] / .15)**2) + ((velocity[foot, 2] + .01) / .05)**2)
        left = rows[-2]
        gap = .2 * left[GAP]
        # Reserve 60 um for closing over the last 5 ms and keep a signed right endpoint.
        support = support_margins(gap, foot_velocity(left), drift=.00025, gap_drift=.00006)
        margins = np.r_[search_margins(rows, foot), left[39:59],
                        support, (.2 * rows[-1, GAP[foot]] - crossing.TARGET) / -.002]
        clearance, closing = constraints(rows, bounds)
        margins = np.r_[margins, (clearance - DESIGN).ravel() / .2,
                        (closing - DESIGN).ravel() / .01]
        latest = (z.copy(), (float(cost), margins))
        evaluations += 1
        return latest[1]

    save(out / "B.attempt.json", dict(initial=initial.tolist(), entry=entry, forecast=FORECAST,
                                    maxiter=100, wall_s=180, baseline_sha256=sha(CENTER),
                                    old_sampled_solves_spent=1, new_method_solves_spent=1,
                                    main_pairs_spent=0, derivative_bounds=bounds.tolist()))
    started = time.monotonic()

    def deadline(_signum, _frame):
        raise TimeoutError("SLSQP 180 s wall budget consumed")

    with (out / "B.iterations.jsonl").open("x") as stream:
        def record(z, kind):
            nonlocal last
            cost, margins = evaluate(z)
            last = z.copy()
            stream.write(json.dumps(dict(kind=kind, evaluations=evaluations, cost=cost,
                                         min_margin=float(margins.min()), worst_row=int(margins.argmin()),
                                         controls=(z.reshape(16, 4) * SCALE).tolist()),
                                    allow_nan=False) + "\n")
            stream.flush()

        signal.signal(signal.SIGALRM, deadline)
        signal.setitimer(signal.ITIMER_REAL, 180)
        try:
            record(last, "initial")
            result = minimize(lambda z: evaluate(z)[0], last, method="SLSQP",
                              bounds=list(zip(np.tile(LOW / SCALE, 16), np.ones(64))),
                              constraints=[dict(type="ineq", fun=lambda z: evaluate(z)[1])],
                              callback=lambda z: record(z, "major_iteration"),
                              options=dict(maxiter=100, ftol=1e-10))
        except (TimeoutError, ValueError) as error:
            status = dict(success=False, message=str(error))
            z = last
        else:
            status = dict(success=bool(result.success), status=int(result.status),
                          message=str(result.message), iterations=int(result.nit))
            z = result.x
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0.)
        record(z, "returned")
    save(out / "B.candidate.json", dict(controls=(z.reshape(16, 4) * SCALE).tolist(),
                                       optimizer=status, selected_foot=foot,
                                       elapsed_s=time.monotonic()-started, entry=entry))


def verify(model, entry, path):
    candidate = load(path)
    report = dict(status="UNKNOWN", robust_certificate="UNKNOWN", failures=[],
                  candidate_sha256=sha(path), optimizer=candidate["optimizer"])
    try:
        require(candidate["entry"] == entry, "candidate Tc binding")
        x, previous = map(np.asarray, (entry["state"], entry["previous"]))
        u = np.asarray(candidate["controls"])
        crossing.check_commands(u, previous)
        bounds = derivative_bounds(model, x)
        rows = model.grid(x, previous, u)
        clearance, closing = constraints(rows, bounds)
        foot = selected_foot(model, x, previous)
        require(foot == candidate["selected_foot"], "selected-foot identity")
        left = rows[-2]
        left_gap = .2 * left[GAP]
        support = support_margins(left_gap, foot_velocity(left), drift=.00025, gap_drift=.00006)
        right_gap = float(.2 * rows[-1, GAP[foot]])
        report.update(derivative_bounds=bounds.tolist(),
                      min_prefix_lower_m=float(clearance.min()),
                      min_prefix_index=np.unravel_index(clearance.argmin(), clearance.shape),
                      terminal_closing_lower_mps=closing.tolist(),
                      terminal_left_support_margins=support.tolist(),
                      terminal_selected_right_gap_m=right_gap)
        report["min_prefix_index"] = list(map(int, report["min_prefix_index"]))
        failures = report["failures"]
        for ok, reason in (
            (candidate["optimizer"]["success"], "bounded optimizer did not converge"),
            ((clearance >= DESIGN).all(), "Bernstein clearance design margin"),
            ((closing >= DESIGN).all(), "terminal monotonic design margin"),
            ((support >= 0.).all() and (left_gap > 0.).all(), "terminal left support design margin"),
            (right_gap <= crossing.TARGET, "terminal right signed design margin"),
        ):
            if not ok:
                failures.append(reason)
        verify_entry(model, entry, candidate, report)
    except ValueError as error:
        report["failures"].append(str(error))
    if not report["failures"]:
        report["status"] = "CONTINUOUS_NUMERICAL_WITNESS"
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("solve", "verify"))
    args = parser.parse_args()
    require(shutil.disk_usage(OUT).free >= 512 * 2**20, "free space budget")
    model, entry = load_model()
    if args.action == "solve":
        from test_prefix import check
        check()
        solve(model, entry, load(CENTER), OUT)
    else:
        report = verify(model, entry, OUT / "B.candidate.json")
        save(OUT / "B.verification.json", report)
        if report["status"] == "UNKNOWN":
            save(OUT / "STOP.json", dict(status="UNKNOWN", failures=report["failures"],
                                        old_sampled_solves_spent=1, new_method_solves_spent=1,
                                        main_pairs_spent=0, main_pair_cap=1))
        print(report["status"], report["failures"])


if __name__ == "__main__":
    main()
