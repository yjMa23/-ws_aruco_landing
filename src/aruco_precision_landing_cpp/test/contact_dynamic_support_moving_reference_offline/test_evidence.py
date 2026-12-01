"""Verify archived evidence without additional ODE or plant steps."""
import json
from pathlib import Path
import sys

import numpy as np


def check(root):
    points = json.loads((root / "points.json").read_text())
    summary = json.loads((root / "summary.json").read_text())
    assert len(points) == 41 and summary["rk4_steps"] == [400, 800]
    assert summary["physical_pairs_spent"] == 0 and summary["candidate_search_closed"]
    assert summary["continuous_qualification"] == "UNKNOWN_SAMPLED_ONLY"
    assert summary["reachability"] == "UNKNOWN" and summary["zoh_adoption"] == "UNKNOWN"
    assert points[0]["slew_50ms"] == "UNKNOWN" and points[0]["slew_50ms_margin"] is None
    assert points[0]["y_state_si"][1] == 0
    fixed = summary["static_fixture"]
    assert fixed["quiet_original"] and fixed["residual_norm_n"] <= 1e-10
    assert summary["fixed_reference"]["residual_range_n"][0] > .30
    failures = {}
    maximum = 0.
    previous = None
    for k, point in enumerate(points):
        assert point["time_abs_s"] == (1001800 + 5*k)/1000
        y, speed, _ = point["y_state_si"]
        delta = abs(np.array([y, speed])-point["rk4_coarse_y_speed_si"])
        np.testing.assert_array_equal(delta, point["rk4_abs_difference_si"])
        maximum = np.maximum(maximum, delta)
        native = point["native"]
        q = np.array(point["quaternion_wxyz"])
        phi_rate = point["omega_body_radps"][0]
        qdot = .5*phi_rate*np.array([-q[1], q[0], 0., 0.])
        expected = np.r_[point["velocity_ned_mps"], point["acceleration_ned_mps2"],
                         qdot, point["alpha_body_radps2"]]
        if "point_dynamics" not in point["failures"]:
            np.testing.assert_allclose(expected, native["derivative"], rtol=0, atol=1e-10)
        assert native["quiet"] == point["original_quiet"]
        assert (min(native["normal"]) <= 0) == ("positive_load_each_foot" in point["failures"])
        if k % 10 == 0:
            if previous is not None:
                delta_command = abs(np.array(point["command"]) - previous)
                margin = np.array([3., .15, .15, .15]) - delta_command
                np.testing.assert_allclose(margin, point["slew_50ms_margin"], rtol=0, atol=1e-15)
                assert bool(np.all(margin >= 0)) == point["slew_50ms"]
            previous = point["command"]
        if point["failures"]:
            failures[str(point["time_abs_s"])] = point["failures"]
    assert failures == summary["failures"]
    np.testing.assert_array_equal(maximum, summary["convergence_max_y_speed_si"])
    assert bool(np.all(maximum <= 1e-8)) == summary["convergence_pass"]
    assert (not failures and summary["convergence_pass"]) == summary["pointwise_pass"]
    print("PASS: archived 41-point derivatives, convergence, gate evidence and scope")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
