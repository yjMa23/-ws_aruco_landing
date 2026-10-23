"""Fixed mathematical cases, independent of development/calibration/test data."""
import argparse
import json
from pathlib import Path


def cases():
    result = []

    def add(value):
        value["id"] = len(result)
        result.append(value)

    problems = [
        (2, [1., 1., -1., -1.], [0., 0.], [.5, .5, -.5, -.5]),
        (1, [-1.], [-.5], [-1.]),
        (2, [1., 1., -1., 0., 0., -1.], [.5, .75, .25], [.5, .5, -1., 0., 0., -1.]),
        (2, [1., 1., 1., 1. + 2**-30], [.25, .25], [1e6, -1e6, -1e6, 1e6]),
        (2, [0., 1., 0., -1.], [1., -1.], [0., 1., 0., -1.]),
        (7, [], [], []),
        (7, [float(i == j) for i in range(7) for j in range(7)], [.5] * 7,
         [float(i == j) for i in range(7) for j in range(7)]),
    ]
    for n, a, b, transform in problems:
        for degree in [0, 1, 3, 7]:
            controls = []
            for k in range(degree + 1):
                controls.append([[(k - j - 2) / 32., (k - j - 2) / 32. + (2**-20 if k % 2 else 0.)]
                                 for j in range(n)])
            add(dict(op="support", problem=dict(columns=n, a=a, b=b), transform=transform,
                     controls=controls, additive=[[-k / 64., -k / 64. + 2**-24] for k in range(degree + 1)]))
    # Analytic anti-correlation has true support .004*(1-h), rather than .004*(1+h).
    add(dict(op="support", problem=dict(columns=2, a=[1., 1., -1., -1.], b=[0., 0.]),
             transform=[.5, .5, -.5, -.5], controls=[[[.004, .004], [0., 0.]], [[.004, .004], [.004, .004]]],
             additive=[[0., 0.], [0., 0.]]))
    for degree in range(8):
        coefficients = [[(-1)**k * (k + 1) / 16., (-1)**k * (k + 1) / 16. + 2**-18]
                        for k in range(degree + 1)]
        for left, right in [(0., 1.), (-2., 3.), (.25, 1.), (1., 2.), (2., 2.)]:
            add(dict(op="power", coefficients=coefficients, left=left, right=right))
        controls = [[(-1)**k * (k + 1) / 8., (-1)**k * (k + 1) / 8. + 2**-20]
                    for k in range(degree + 1)]
        for interval in [(0., 1.), (.25, .75), (0., 0.), (1., 1.), (.5, .5),
                         (2**-40, .25), (.75, 1. - 2**-40), (.25, .25 + 2**-40)]:
            add(dict(op="range", controls=controls, normalized=interval))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    values = cases()
    with args.output.open("x") as output:
        for value in values:
            output.write(json.dumps(value, separators=(",", ":"), allow_nan=False) + "\n")
    print("FIXED_MATH_INPUTS", len(values))
