"""Deterministic analytic and archived regression checks. No candidate search."""
import numpy as np

from ordered import load_model, normalized, prefix, entry, verify_prefix as prefix_verify


def check():
    # g(t) is linear on [0, 5 ms]; only the first foot crosses.
    left = np.array([3., 4., 5., 6.]) * 1e-6
    right = np.array([-2., 2., 3., 4.]) * 1e-6
    closing = (left - right) / .005
    margins = normalized(np.array([1.02e-6]), closing, np.array([.00003]), right, 0)
    np.testing.assert_allclose(margins.min(), .02, atol=1e-14)
    assert 0 < .005 * left[0] / (left[0] - right[0]) < .005
    bad = right.copy()
    bad[1] = -3e-6
    assert normalized(left, closing, np.ones(16), bad, 0).min() < 0
    closing[1] = 0
    assert normalized(left, closing, np.ones(16), right, 0).min() < 0
    np.testing.assert_allclose(normalized(left, [1.01e-6], [.00001], right, 0).min(), .01)

    model, start = load_model()
    state, previous = map(np.asarray, (start["state"], start["previous"]))
    foot = entry.selected_foot(model, state, previous)
    assert foot == 0
    bounds = prefix.derivative_bounds(model, state)
    for path in (prefix.OLD_B, prefix.OUT / "B.candidate.json"):
        u = np.asarray(entry.load(path)["controls"])
        rows = model.grid(state, previous, u)
        clearance, closing = prefix.constraints(rows, bounds)
        gaps = .2 * rows[-1, entry.GAP]
        support = entry.support_margins(.2 * rows[-2, entry.GAP],
                                        entry.foot_velocity(rows[-2]), .00025, .00006)
        assert normalized(clearance, closing, support, gaps, foot).min() < 0
        if path == prefix.OLD_B:
            hold_state = state
            for k in range(14):
                hold_state, _ = model.point(hold_state, u[k], previous if k == 0 else u[k-1],
                                            k*.05, .05)
            for offset, sign in ((.0187, 1), (.0188, -1)):
                _, row = model.point(hold_state, u[14], u[13], .7, offset)
                assert sign * .2 * row[entry.GAP[foot]] > entry.BUDGET
        else:
            assert clearance.min() < 1e-6 and support.min() < 0 and gaps[1] < -1e-6
            roots = entry.load(prefix.OUT / "root-readback.json")
            assert roots["earliest_crossing_feet"] == [1]
            report = prefix_verify(model, start, path)
            assert report["event"]["crossing_feet"] == [1]
            assert "selected foot lacks crossing in earliest bracket" in report["failures"]
    print("Analytic ordering, units, and both archived counterexamples passed")


if __name__ == "__main__":
    check()
