"""Continuous sufficient clearance constraints on frozen free-flight holds."""
from math import comb
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent /
                       "contact_dynamic_support_entry_offline"))
from entry import BUDGET, CENTER, FROZEN, GAP, WITNESS, Model, load

OUT = Path("build/contact_dynamic_support_prefix_20261202")
OLD_B = Path("build/contact_dynamic_support_entry_20261201/B.candidate.json")
GRID = .005
PREFIX_COUNT = 159
DESIGN = 1e-6


def load_model():
    return Model(OUT / "libwitness.so", load(FROZEN)), load(WITNESS)["arms"]["CENTER_RELATIVE"]


def derivative_bounds(model, x):
    horizon = .8
    thrust = 30. / model.mass
    omega = np.sqrt(3.) * 1.5
    acceleration = model.gravity + thrust
    length = np.linalg.norm(model.arms[:4], axis=1)
    speed = np.linalg.norm(x[3:6])
    d = abs(model.heave[0]) * abs(model.heave[1])**np.arange(5)
    _, r1, r2, r3, r4 = abs(model.roll[0]) * abs(model.roll[1])**np.arange(5)
    normal = (1., r1, r2 + r1**2, r3 + 3*r1*r2 + r1**3,
              r4 + 4*r1*r3 + 3*r2**2 + 6*r1**2*r2 + r1**4)
    relative = (np.linalg.norm(x[:3]) + horizon*speed + .5*acceleration*horizon**2 + length + d[0],
                speed + acceleration*horizon + omega*length + d[1],
                acceleration + omega**2*length + d[2],
                thrust*omega + omega**3*length + d[3],
                thrust*omega**2 + omega**4*length + d[4])
    bounds = np.array([sum(comb(k, j)*normal[j]*relative[k-j] for j in range(k+1))
                       for k in (3, 4)])
    return bounds * (1. + 1e-12)


def coefficients(left, left_speed, right, right_speed):
    return np.stack((left, left + GRID/3*left_speed,
                     right - GRID/3*right_speed, right), axis=-1)


def constraints(rows, bounds):
    holds = rows.reshape(16, 11, 110)
    gap = .2 * holds[:, :, GAP]
    speed = holds[:, :, 83:93:3]
    # Keeping both sides of each switch prevents reusing slopes from its next hold.
    bernstein = coefficients(gap[:, :-1], speed[:, :-1], gap[:, 1:], speed[:, 1:])
    clearance = bernstein.reshape(160, 4, 4)[:PREFIX_COUNT] - (
        bounds[1, :, None]*GRID**4/384 + BUDGET)
    closing = -speed[-1, -2:] - bounds[0]*GRID**2/8
    return clearance, closing
