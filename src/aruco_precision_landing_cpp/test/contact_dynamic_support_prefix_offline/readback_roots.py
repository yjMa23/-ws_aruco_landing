"""Report per-foot roots and diagnostic support after an admission stop."""
import json

import numpy as np

from prefix import OUT, load_model
from entry import crossing, load, GAP, support_margins


def main():
    model, entry = load_model()
    candidate = load(OUT / "B.candidate.json")
    report = load(OUT / "B.verification.json")
    event = report["event"]
    u = np.asarray(candidate["controls"])
    x = crossing.prefix_state(model, entry, u)
    start = 15 * crossing.HOLD

    def point(h):
        return model.point(x, u[-1], u[-2], start, h)

    feet = {}
    for i in range(4):
        def gap(h):
            return .2 * point(h)[1][GAP[i]]

        endpoints = [gap(h) for h in (.045, .05)]
        bracket = None
        if endpoints[0] > crossing.BUDGET and endpoints[1] < -crossing.BUDGET:
            bracket = [1001 + start + h for h in crossing.isolate(gap, .045, .05)]
        feet[i] = dict(gaps_m=endpoints, bracket_s=bracket)

    gap = np.asarray(event["gap_left_m"])
    velocity = np.asarray(event["foot_velocity_left_deck_mps"])
    width = event["bracket_width_s"]
    t = event["abs_bracket_s"][0] - 1001.
    _, speed, acceleration, _ = model.derivative_bounds(
        np.asarray(event["state_left"]), np.asarray(event["held"]), t, width)
    drift = (acceleration[:4] + model.alphad*(abs(gap) + speed[:4]*width)
             + model.od*speed[:4])*width
    margins = support_margins(gap, velocity, drift, speed[:4]*width)
    print(json.dumps(dict(selected_foot=candidate["selected_foot"],
                          earliest_crossing_feet=event["crossing_feet"],
                          near_or_possible_feet=event["near_or_possible_feet"], feet=feet,
                          diagnostic_support_margins=margins.tolist()), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
