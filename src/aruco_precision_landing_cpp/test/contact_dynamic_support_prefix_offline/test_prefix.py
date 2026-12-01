"""Deterministic tests. No optimizer or contact evaluator is run."""

import numpy as np

from prefix import (CENTER, OLD_B, GRID, PREFIX_COUNT, coefficients, constraints,
                    derivative_bounds, load_model)
from entry import CENTER as SEED, crossing, load


def check():
    h = GRID
    # A quadratic has positive samples but negative midpoint. The Hermite
    # interpolant reproduces it, including the signs of both endpoint slopes.
    b = coefficients(.15, -.5 / h, .15, .5 / h)
    np.testing.assert_allclose(b, [.15, .15 - .5 / 3, .15 - .5 / 3, .15])
    np.testing.assert_allclose(np.dot(b, [1, 3, 3, 1]) / 8, .025)
    b = coefficients(.1, -.5 / h, .1, .5 / h)
    assert np.dot(b, [1, 3, 3, 1]) / 8 < 0.
    # x²(x-h)² has zero Hermite interpolant and attains the analytic bound.
    np.testing.assert_allclose((h / 2)**4, 24 * h**4 / 384, rtol=1e-15, atol=0)

    model, entry = load_model()
    x, old = map(np.asarray, (entry["state"], entry["previous"]))
    bounds = derivative_bounds(model, x)
    assert np.all((57.95 < bounds[0]) & (bounds[0] < 58.48)), bounds
    assert np.all((150.53 < bounds[1]) & (bounds[1] < 151.89)), bounds
    assert SEED == CENTER
    margins = []
    discrepancy = 0.
    for path in (CENTER, OLD_B):
        u = np.array(load(path)["controls"])
        rows = model.grid(x, old, u)
        lower, speed = constraints(rows, bounds)
        assert lower.shape == (PREFIX_COUNT, 4, 4) and speed.shape == (2, 4)
        np.testing.assert_allclose(speed, -rows[-2:, 83:93:3] - bounds[0]*h*h/8)
        current = x
        scalar = []
        switches = []
        for tick, hold in enumerate(u):
            previous = u[tick - 1] if tick else old
            points = []
            for j in range(11):
                dt = j * h
                y, row = model.point(current, hold, previous, tick * .05, dt)
                np.testing.assert_array_equal(row, rows[11*tick+j])
                discrepancy = max(discrepancy, crossing.independent_point(
                    model, current, hold, tick * .05, dt, y, row))
                points.append(row)
            current = y
            if tick:
                switches.append(np.max(abs(rows[11*tick-1, 83:93:3] - points[0][83:93:3])))
            for j, (left, right) in enumerate(zip(points, points[1:])):
                if tick == 15 and j == 9:
                    break
                scalar.append([[left[k] * .2, left[k] * .2 + h * left[83+3*i]/3,
                                right[k] * .2 - h * right[83+3*i]/3, right[k] * .2]
                               for i, k in enumerate(range(0, 20, 5))])
        assert max(switches) > 1e-5
        np.testing.assert_allclose(lower, np.asarray(scalar) -
                                   (1e-10 + bounds[1, :, None] * h**4 / 384),
                                   rtol=0, atol=1e-16)
        margins.append(float(lower.min()))
        if path == OLD_B:
            assert np.unravel_index(lower.argmin(), lower.shape) == (143, 0, 2)
    np.testing.assert_allclose(margins, [5.0119678e-5, -3.8686339e-8], rtol=0, atol=1e-11)
    print("M3/M4:", bounds.tolist())
    print("archived minima (m):", margins)
    print("max independent point difference:", discrepancy)


if __name__ == "__main__":
    check()
