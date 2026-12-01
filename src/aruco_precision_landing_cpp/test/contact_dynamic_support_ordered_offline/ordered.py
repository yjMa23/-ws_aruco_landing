"""One ordered max-min solve and separate saved-candidate admission."""
import argparse
import json
from pathlib import Path
import resource
import shutil
import signal
import subprocess
import sys
import time

import numpy as np
import scipy
from scipy.optimize import minimize

sys.path.insert(0, str(Path(__file__).resolve().parent.parent /
                       "contact_dynamic_support_prefix_offline"))
import prefix
import entry
from candidate import verify as verify_prefix

OUT = Path("build/contact_dynamic_support_ordered_20261202")
INTERIOR = .01
BUDGETS = dict(sampled_solves_spent=1, prefix_solves_spent=1, ordered_solve_cap=1,
               main_pairs_spent=0, main_pair_cap=1)


def load_model():
    return (entry.Model(OUT / "libwitness.so", entry.load(entry.FROZEN)),
            entry.load(entry.WITNESS)["arms"]["CENTER_RELATIVE"])


def normalized(clearance, closing, support, right_gap, foot):
    signed = right_gap.copy()
    signed[foot] *= -1
    # The two 1e-6 divisors carry units m and m/s, respectively.
    return np.r_[(np.ravel(clearance) - 1e-6) / 1e-6,
                 (np.ravel(closing) - 1e-6) / 1e-6,
                 np.asarray(support) / 1e-3, (signed - 1e-6) / 1e-6]


def solve(model, start):
    entry.require(scipy.__version__ == "1.8.0", "frozen SLSQP version")
    baseline = entry.load(entry.CENTER)
    x, previous = map(np.asarray, (start["state"], start["previous"]))
    initial = np.asarray(baseline["controls"])
    entry.crossing.check_commands(initial, previous)
    foot = entry.selected_foot(model, x, previous)
    entry.require(foot == baseline["selected_foot"] == 0, "selected-foot identity")
    bounds = prefix.derivative_bounds(model, x)
    hover = np.array([model.mass * model.gravity, 0., 0., 0.])
    effort_scale = [hover[0], 1.5, 1.5, 1.5]
    last = np.r_[(initial / entry.SCALE).ravel(), 0.]
    evaluations = 0

    def controls(z):
        return z[:-1].reshape(16, 4) * entry.SCALE

    def evaluate(z):
        nonlocal evaluations
        evaluations += 1
        rows = model.grid(x, previous, controls(z))
        left, right = rows[-2:]
        support = entry.support_margins(.2 * left[entry.GAP], entry.foot_velocity(left),
                                        drift=.00025, gap_drift=.00006)
        gaps = .2 * right[entry.GAP]
        clearance, closing = prefix.constraints(rows, bounds)
        old = np.r_[entry.search_margins(rows, foot), left[39:59], support,
                    (gaps[foot] - entry.crossing.TARGET) / -.002,
                    (clearance.ravel() - prefix.DESIGN) / .2,
                    (closing.ravel() - prefix.DESIGN) / .01]
        return old, normalized(clearance, closing, support, gaps, foot), right

    def inequalities(z):
        old, interior, _ = evaluate(z)
        return np.r_[old, interior - z[-1]]

    entry.save(OUT / "B.attempt.json", dict(**BUDGETS, ordered_solves_spent=1,
               entry=start, forecast=entry.FORECAST, initial=initial.tolist(), initial_rho=0.,
               selected_foot=foot, baseline_sha256=entry.sha(entry.CENTER),
               registration_sha256=entry.sha(OUT / "registration.sha256"),
               maxiter=100, wall_s=180, derivative_bounds=bounds.tolist()))
    started = time.monotonic()

    def deadline(*_):
        raise TimeoutError("SLSQP reached 180 s")

    with (OUT / "B.iterations.jsonl").open("x") as stream:
        def record(z, kind):
            nonlocal last
            last = z.copy()
            old, interior, right = evaluate(z)
            u = controls(z)
            velocity = entry.foot_velocity(right)
            delta = np.diff(np.vstack((previous, u)), axis=0)
            effort = (np.sum((delta / entry.SLEW)**2) +
                      np.sum(((u - hover) / effort_scale)**2) +
                      np.sum((velocity[:, :2] / .15)**2) +
                      ((velocity[foot, 2] + .01) / .05)**2)
            print(json.dumps(dict(kind=kind, evaluations=evaluations, rho=float(z[-1]),
                                  controls=u.tolist(), effort=float(effort),
                                  old_min=float(old.min()), interior_min=float(interior.min()),
                                  interior_worst_index=int(interior.argmin())), allow_nan=False),
                  file=stream, flush=True)

        signal.signal(signal.SIGALRM, deadline)
        signal.setitimer(signal.ITIMER_REAL, 180)
        try:
            record(last, "initial")
            result = minimize(lambda z: -z[-1], last, method="SLSQP",
                              bounds=[*zip(np.tile(entry.LOW / entry.SCALE, 16), np.ones(64)), (0, 1)],
                              constraints=[dict(type="ineq", fun=inequalities)],
                              callback=lambda z: record(z, "major_iteration"),
                              options=dict(maxiter=100, ftol=1e-10))
        except (TimeoutError, ValueError) as error:
            status = dict(success=False, message=str(error))
            z = last
        else:
            status = dict(success=bool(result.success), message=str(result.message),
                          status=int(result.status), iterations=int(result.nit))
            z = result.x
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0.)
        record(z, "returned")
    entry.save(OUT / "B.candidate.json", dict(entry=start, optimizer=status, selected_foot=foot,
               controls=controls(z).tolist(), rho=float(z[-1]), elapsed_s=time.monotonic()-started))


def readback(model, start, path):
    candidate = entry.load(path)
    report = verify_prefix(model, start, path)
    failures = report["failures"]
    x, previous = map(np.asarray, (start["state"], start["previous"]))
    u = np.asarray(candidate["controls"])
    foot = entry.selected_foot(model, x, previous)
    m3, m4 = prefix.derivative_bounds(model, x)
    clearance = []
    closing = []
    max_discrepancy = 0.
    h = .005
    for i, command in enumerate(u):
        old = previous if i == 0 else u[i-1]
        points = []
        for j in range(11):
            y, row = model.point(x, command, old, i*.05, j*h)
            max_discrepancy = max(max_discrepancy, entry.crossing.independent_point(
                model, x, command, i*.05, j*h, y, row))
            points.append(row)
        x = y
        for j, (left, right) in enumerate(zip(points, points[1:])):
            ga, gb = .2 * left[entry.GAP], .2 * right[entry.GAP]
            va, vb = entry.foot_velocity(left), entry.foot_velocity(right)
            for k in range(4):
                if i == 15 and j == 9:
                    closing.extend([-va[k, 2] - m3[k]*h*h/8, -vb[k, 2] - m3[k]*h*h/8])
                else:
                    error = m4[k]*h**4/384 + entry.BUDGET
                    clearance.extend(b - error for b in
                                     (ga[k], ga[k]+h*va[k, 2]/3, gb[k]-h*vb[k, 2]/3, gb[k]))
    support = entry.support_margins(ga, va, drift=.00025, gap_drift=.00006)
    old = np.r_[entry.search_margins(model.grid(np.asarray(start["state"]), previous, u), foot),
                left[39:59]]
    minima = dict(clearance=(min(clearance)-1e-6)*1e6, closing=(min(closing)-1e-6)*1e6,
                  support=float(support.min()*1e3), selected=float((-gb[foot]-1e-6)*1e6),
                  competitors=float((np.delete(gb, foot).min()-1e-6)*1e6))
    actual = min(minima.values())
    rho = candidate["rho"]
    event = report.get("event", {})
    for ok, reason in (
        (foot == candidate["selected_foot"] == 0, "selected-foot identity"),
        (np.isfinite(old).all() and old.min() >= 0, "original sampled or left gate"),
        ((ga > 0).all(), "strictly positive terminal left gaps"),
        (event.get("crossing_feet") == [foot], "independent earliest crossing identity"),
        (INTERIOR <= rho <= 1, "rho outside admission bounds"),
        (actual >= rho, "actual normalized interior below saved rho"),
        (all(np.isfinite(list(minima.values()))) and actual >= INTERIOR,
         "actual minimum normalized interior below 0.01"),
    ):
        if not ok:
            failures.append(reason)
    report.update(status="UNKNOWN" if failures else "CONTINUOUS_NUMERICAL_WITNESS",
                  rho=rho, actual_interior_min=actual, normalized_minima=minima,
                  terminal_left_gaps_m=ga.tolist(), terminal_right_gaps_m=gb.tolist(),
                  max_independent_point_difference=max_discrepancy, old_sampled_min=float(old.min()))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("solve", "verify"))
    args = parser.parse_args()
    limit = 16 * 2**20
    entry.require(shutil.disk_usage(OUT).free >= 512 * 2**20, "free space budget")
    used = sum(p.stat().st_size for p in OUT.iterdir() if p.is_file())
    entry.require(used < limit, "evidence size budget")
    resource.setrlimit(resource.RLIMIT_FSIZE, (limit-used, limit-used))
    subprocess.run(["sha256sum", "--status", "-c", str(OUT / "registration.sha256")], check=True)
    model, start = load_model()
    if args.action == "solve":
        solve(model, start)
        return
    report = readback(model, start, OUT / "B.candidate.json")
    entry.save(OUT / "B.verification.json", report)
    if report["status"] == "UNKNOWN":
        entry.save(OUT / "STOP.json", dict(**BUDGETS, ordered_solves_spent=1,
                   status="UNKNOWN", failures=report["failures"], candidate_search_closed=True))
    print(report["status"], report["failures"])


if __name__ == "__main__":
    main()
