"""One sealed offline solve and independent continuous readback."""
import argparse
import json
from pathlib import Path
import shutil
import signal
import sys
import time

import numpy as np
import scipy
from scipy.optimize import minimize

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / name) for name in (
    "contact_dynamic_signed_crossing_offline", "contact_dynamic_joint_witness_offline")]
import crossing
from witness import (BUDGET, FORECAST, GAP, LOW, SCALE, SLEW, Model, foot_velocity,
                     load, require, save, search_margins, selected_foot, sha)

OUT = Path("build/contact_dynamic_support_entry_20261201")
WITNESS = Path("build/contact_dynamic_joint_first_touch_witness_20261201/evaluation/inputs.json")
CENTER = Path("build/contact_dynamic_signed_crossing_20261201/CENTER_RELATIVE.candidate.json")
FROZEN = Path("build/contact_window_rl_interface_20261201/portable-runtime/pair/frozen_input.json")


def support_margins(gap, velocity, drift=0., gap_drift=0.):
    return np.r_[gap / .002, 1 - (gap + gap_drift) / .002,
                 1 - (abs(velocity[:, 2]) + drift) / .01,
                 1 - (np.linalg.norm(velocity[:, :2], axis=1) + drift) / .02]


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
        latest = (z.copy(), (float(cost), margins))
        evaluations += 1
        return latest[1]

    save(out / "B.attempt.json", dict(initial=initial.tolist(), entry=entry, forecast=FORECAST,
                                    maxiter=100, wall_s=180, baseline_sha256=sha(CENTER)))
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


def verify(model, entry, candidate, report):
    require(candidate["entry"] == entry, "candidate Tc binding")
    crossing.verify(model, entry, candidate, report)
    event = report["event"]
    gap = np.asarray(event["gap_left_m"])
    velocity = np.asarray(event["foot_velocity_left_deck_mps"])
    width = event["bracket_width_s"]
    t = event["abs_bracket_s"][0] - 1001.
    _, speed, acceleration, _ = model.derivative_bounds(
        np.asarray(event["state_left"]), np.asarray(event["held"]), t, width)
    drift = (acceleration[:4] + model.alphad * (abs(gap) + speed[:4]*width)
             + model.od*speed[:4]) * width
    margins = support_margins(gap, velocity, drift, speed[:4]*width)
    # The first-root proof gives the zero lower bound through the root.
    report["support_entry_margins"] = margins.tolist()
    require(np.isfinite(margins).all() and (margins >= 0.).all(), "new four-foot support entry gate")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("solve", "verify"))
    parser.add_argument("output", type=Path, choices=[OUT])
    parser.add_argument("--report", default="B.verification.json",
                        choices=("B.verification.json", "B.independent-verification.json"))
    args = parser.parse_args()
    require(shutil.disk_usage(OUT).free >= 512 * 2**20, "free space budget")
    model = Model(OUT / "libwitness.so", load(FROZEN))
    entry = load(WITNESS)["arms"]["CENTER_RELATIVE"]
    if args.action == "solve":
        solve(model, entry, load(CENTER), OUT)
        return
    path = OUT / "B.candidate.json"
    candidate = load(path)
    report = dict(status="UNKNOWN", robust_certificate="UNKNOWN", failures=[],
                  candidate_sha256=sha(path), optimizer=candidate["optimizer"])
    try:
        require(candidate["optimizer"]["success"], "bounded optimizer did not converge")
        verify(model, entry, candidate, report)
    except ValueError as error:
        report["failures"].append(str(error))
    else:
        report["status"] = "CONTINUOUS_NUMERICAL_WITNESS"
    save(OUT / args.report, report)
    print(report["status"], report["failures"])


if __name__ == "__main__":
    main()
