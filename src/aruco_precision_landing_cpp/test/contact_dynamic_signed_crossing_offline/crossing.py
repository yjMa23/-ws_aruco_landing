"""Bounded exact-ZOH correction and numerical first-root verification."""
from pathlib import Path
import sys

import numpy as np
from scipy.linalg import expm
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent.parent /
                       "contact_dynamic_joint_witness_offline"))
from witness import (BUDGET, DEADLINE, FOOTPRINT, GAP, ROOT_WIDTH, TC,
                     command_margins, foot_velocity, require, selected_foot)
from verify import terminal_enclosure

TARGET = -1e-6
HOLD = .05
GRID = .005
Z = np.array([0., 0., 1.])


def exponential_blocks(w, h):
    wx, wy, wz = w
    block = np.zeros((9, 9))
    block[:3, :3] = [[0., -wz, wy], [wz, 0., -wx], [-wy, wx, 0.]]
    block[:6, 3:] += np.eye(6)
    return block[:3, :3], expm(h * block)[:3]


def thrust_sensitivity(rotation, w, n, mass, h):
    skew, blocks = exponential_blocks(w, h)
    power = np.eye(3, dtype=np.longdouble)
    term = np.longdouble(h) ** 2 / 2
    integral = np.zeros((3, 3), dtype=np.longdouble)
    for k in range(20):
        integral += term * power
        power = power @ (h * skew.astype(np.longdouble))
        term /= k + 3
    return float(-n @ rotation @ integral @ Z / mass), float(-n @ rotation @ blocks[:, 6:] @ Z / mass)


def rotation(x):
    return Rotation.from_quat(x[[7, 8, 9, 6]]).as_matrix()


def harmonic(parameters, t):
    amplitude, frequency, phase = parameters
    argument = frequency * (1 + t) + phase
    return amplitude * np.sin(argument), amplitude * frequency * np.cos(argument)


def deck(model, t):
    phi, rate = harmonic(model.roll, t)
    height, speed = harmonic(model.heave, t)
    rd = Rotation.from_rotvec([phi, 0., 0.]).as_matrix() @ np.diag([1., -1., -1.])
    return rd, height * Z, speed * Z, np.array([rate, 0., 0.])


def check_commands(u, previous):
    require(u.shape == (16, 4) and previous.shape == (4,) and
            np.isfinite(u).all() and np.isfinite(previous).all(), "invalid command dimensions or value")
    margins = command_margins(u, previous)
    index = np.unravel_index(margins.argmin(), margins.shape)
    require(margins[index] >= 0., f"command box/slew violation at {index}: {margins[index]:.12g}")
    return margins


def prefix_state(model, entry, u):
    x, previous = np.asarray(entry["state"]), np.asarray(entry["previous"])
    for tick, hold in enumerate(u[:-1]):
        x, _ = model.point(x, hold, previous, tick * HOLD, HOLD)
        previous = hold
    return x


def correction(model, entry, old, record):
    u, previous = np.asarray(old["controls"]), np.asarray(entry["previous"])
    check_commands(u, previous)
    x = prefix_state(model, entry, u)
    foot = selected_foot(model, np.asarray(entry["state"]), previous)
    require(foot == old["selected_foot"], "sealed selected-foot identity")
    start = 15 * HOLD
    rd, _, _, _ = deck(model, start + HOLD)
    k, independent = thrust_sensitivity(rotation(x), u[-1, 1:], rd[:, 2], model.mass, HOLD)
    _, row = model.point(x, u[-1], u[-2], start, HOLD)
    gap = .2 * row[GAP[foot]]
    record.update(old_thrust_N=float(u[-1, 0]), old_endpoint_gap_m=float(gap),
                  target_m=TARGET, sensitivity_m_per_N=k, independent_sensitivity_m_per_N=independent)
    require(np.isfinite([k, independent, gap]).all() and abs(k) > 1e-8, "invalid affine sensitivity or gap")
    require(abs(k - independent) <= 1e-14, "matrix exponential sensitivity mismatch")
    updated = u.copy()
    updated[-1, 0] += (TARGET - gap) / k
    record.update(controls=updated.tolist(), delta_thrust_N=float(updated[-1, 0] - u[-1, 0]),
                  selected_foot=foot)
    check_commands(updated, previous)
    _, endpoint = model.point(x, updated[-1], updated[-2], start, HOLD)
    actual = float(.2 * endpoint[GAP[foot]])
    predicted = float(gap + k * record["delta_thrust_N"])
    record.update(recomputed_endpoint_gap_m=actual, predicted_endpoint_gap_m=predicted,
                  endpoint_prediction_error_m=actual - predicted)
    require(abs(actual - TARGET) <= BUDGET and actual < -BUDGET,
            "corrected endpoint gap residual or sign")


def signed(gap):
    return int(gap > BUDGET) - int(gap < -BUDGET)


def isolate(min_gap, a, b):
    """Keep reliable signs for the earliest root of strictly decreasing candidates."""
    require(signed(min_gap(a)) == 1 and signed(min_gap(b)) == -1, "reliable root signs missing")
    while b - a > ROOT_WIDTH:
        middle = (a + b) / 2
        require(a < middle < b, "floating-point root bisection stagnation")
        sign = signed(min_gap(middle))
        if sign > 0:
            a = middle
        elif sign < 0:
            b = middle
        else:
            # Fixed offsets, with progress even when one neighbor is still in the deadband.
            left, right = (a + middle) / 2, (middle + b) / 2
            new_a = left if signed(min_gap(left)) == 1 else a
            new_b = right if signed(min_gap(right)) == -1 else b
            require(new_a > a or new_b < b, "sign deadband prevents reliable ≤1 us bracket")
            a, b = new_a, new_b
    return a, b


def check_terminal(margins, proxies, possible):
    bad = np.flatnonzero(np.asarray(margins) <= BUDGET)
    require(not len(bad), f"terminal42 row {20 + bad[0] if len(bad) else ''} enclosure failed")
    for foot in possible:
        bad = np.flatnonzero(np.asarray(proxies[foot]) <= BUDGET)
        require(not len(bad), f"foot {foot} impact proxy {bad.tolist()} enclosure failed")


def independent_point(model, x, u, start, h, y, row):
    """Cross-check ZOH and all foot gaps, velocities and impact proxies."""
    _, blocks = exponential_blocks(u[1:], h)
    r0 = rotation(x)
    r = r0 @ blocks[:, :3]
    p = x[:3] + h * x[3:6] + .5 * model.gravity * h**2 * Z - u[0] / model.mass * r0 @ blocks[:, 6:] @ Z
    v = x[3:6] + model.gravity * h * Z - u[0] / model.mass * r0 @ blocks[:, 3:6] @ Z
    rd, pd, vd, od = deck(model, start + h)
    rho = (p + model.arms[:4] @ r.T - pd) @ rd
    relative = (v + np.cross(u[1:], model.arms[:4]) @ r.T - vd) @ rd
    relative -= np.cross(od, np.column_stack((rho[:, :2], np.zeros(4))))
    arm_cross = np.cross(model.arms[:4], r.T @ rd[:, 2])
    mass = 1 / (1 / model.mass + np.einsum("ni,ij,nj->n", arm_cross, model.inertia, arm_cross))
    vn = relative[:, 2]
    eps, e = model.model["smooth_positive_epsilon_mps"], model.model["restitution"]
    closing = (np.hypot(vn, eps) - vn) / 2
    proxy = np.column_stack(((1 + e) * mass * closing, .5 * mass * closing**2,
                             (np.hypot(vn, eps) + vn) / 2 + e * closing))
    error = np.max(np.abs(np.r_[p - y[:3], v - y[3:6], (r - rotation(y)).ravel(),
                                rho[:, 2] - .2 * row[GAP], (relative - foot_velocity(row)).ravel(),
                                (1 - proxy / [.1, .005, .02] - row[93:105].reshape(4, 3)).ravel()]))
    require(error < BUDGET, f"independent matrix exponential point mismatch {error:.12g} at {TC+start+h:.12f}")
    return float(error)


class Geometry:
    def __init__(self, model):
        self.model = model
        self.intervals = 0
        self.footprint = np.inf
        self.angle_margin = np.inf
        self.clearance = np.inf
        self.proven_until = 0.

    def scan(self, point, u, start, a, b, depth=0):
        self.intervals += 1
        require(self.intervals <= 10000, "continuous interval budget exhausted")
        x, row = point(a)
        y, right = point(b)
        width = b - a
        bounds = self.model.interval(x, y, u, start + a, width)
        _, _, acceleration, _ = self.model.derivative_bounds(x, u, start + a, width)
        gap_left, gap_right = .2 * row[GAP], .2 * right[GAP]
        derivative = foot_velocity(row)[:, 2]
        upper = derivative + acceleration[:4] * width
        lower = derivative - acceleration[:4] * width
        down = upper < -BUDGET
        gap_lower = np.maximum.reduce([bounds[GAP] - BUDGET,
                                       np.where(down, gap_right - BUDGET, -np.inf),
                                       np.where(lower > BUDGET, gap_left - BUDGET, -np.inf)])
        footprint = float(bounds[FOOTPRINT].min())
        angle_limit = 2 * np.pi / 3
        angle = angle_limit * np.sqrt(max(0., 1 - row[36]))
        angle += (np.linalg.norm(u[1:]) + self.model.od) * width
        angle_margin = 1 - (angle / angle_limit)**2
        domain = footprint > BUDGET and angle_margin > BUDGET
        require(not (gap_left < -BUDGET).any(), f"penetration before proven prefix at {TC+start+a:.12f}")
        possible = gap_lower <= 0.
        if domain and not possible.any():
            self.accept(start + b, gap_lower.min(), footprint, angle_margin)
            return None
        if (domain and possible.any() and down[possible].all() and
                (gap_left[possible] > BUDGET).all() and (gap_right[possible] < -BUDGET).any()):
            lo, hi = isolate(lambda h: float((.2 * point(h)[1][GAP])[possible].min()), a, b)
            gap_lo, gap_hi = [.2 * point(h)[1][GAP] for h in (lo, hi)]
            crossing = possible & (gap_hi < -BUDGET)
            contenders = possible & (gap_hi <= BUDGET)
            self.accept(start + lo, min(gap_lower[~possible].min(initial=np.inf),
                                        gap_lo[possible].min() - BUDGET), footprint, angle_margin)
            return dict(lo=lo, hi=hi, crossing_feet=np.flatnonzero(crossing).tolist(),
                        possible_feet=np.flatnonzero(contenders).tolist(),
                        gap_left_m=gap_lo.tolist(), gap_right_m=gap_hi.tolist(),
                        derivative_upper_mps=upper.tolist())
        middle = (a + b) / 2
        require(depth < 32 and a < middle < b,
                f"geometry unresolved at [{TC+start+a:.12f}, {TC+start+b:.12f}], "
                f"gap_lower_m={gap_lower.tolist()}, footprint={footprint}, attitude_margin={angle_margin}")
        early = self.scan(point, u, start, a, middle, depth + 1)
        return early if early else self.scan(point, u, start, middle, b, depth + 1)

    def accept(self, t, gap, footprint, angle_margin):
        self.proven_until = t
        self.clearance = min(self.clearance, gap)
        self.footprint = min(self.footprint, footprint)
        self.angle_margin = min(self.angle_margin, angle_margin)


def verify(model, entry, candidate, report):
    u = np.asarray(candidate["controls"], dtype=float)
    x = np.asarray(entry["state"], dtype=float)
    previous = np.asarray(entry["previous"], dtype=float)
    report["box_slew_margins"] = check_commands(u, previous).tolist()
    require(x.shape == (10,) and np.isfinite(x).all() and
            abs(np.linalg.norm(x[6:]) - 1.) <= BUDGET, "invalid initial state or quaternion domain")
    selected = selected_foot(model, x, previous)
    require(selected == candidate["selected_foot"], "selected-foot identity")
    geometry = Geometry(model)
    samples = report["samples"] = []
    max_error = 0.
    path_min = np.full(39, np.inf)
    try:
        for tick, hold in enumerate(u):
            start = tick * HOLD
            cache = {}

            def point(h):
                if h not in cache:
                    cache[h] = model.point(x, hold, previous, start, h)
                return cache[h]

            for j in range(11):
                h = j * GRID
                y, row = point(h)
                max_error = max(max_error, independent_point(model, x, hold, start, h, y, row))
                if tick == 15 and j == 10:
                    report["nominal_end_virtual_gaps_m"] = (.2 * row[GAP]).tolist()
                    require(row[GAP[selected]] * .2 < -BUDGET, "nominal endpoint lacks reliable negative selected gap")
                else:
                    path_min = np.minimum(path_min, row[:39])
                    require((row[:39] >= 0.).all(), f"path39 row {row[:39].argmin()} at {TC+start+h:.12f}")
                    samples.append(dict(t_abs_s=TC+start+h, tick=tick,
                                        gap_m=(.2 * row[GAP]).tolist(),
                                        velocity_deck_mps=foot_velocity(row).tolist(),
                                        path39=row[:39].tolist()))
                if tick == 15 and j == 9:
                    report["nominal_left_terminal42"] = row[39:81].tolist()
                    report["nominal_left_foot_proxy_margins"] = row[93:105].reshape(4, 3).tolist()
                    require((row[39:105][np.r_[0:42, 54:66]] >= 0.).all(),
                            "nominal left terminal42 or foot impact gate failed")
                hit = geometry.scan(point, hold, start, (j-1)*GRID, h) if j else None
                if hit is None:
                    continue
                lo, hi = hit["lo"], hit["hi"]
                xl, left = point(lo)
                for h_event in (lo, hi):
                    max_error = max(max_error, independent_point(
                        model, x, hold, start, h_event, *point(h_event)))
                width = hi - lo
                near_width = width + ROOT_WIDTH
                if lo + near_width <= HOLD:
                    _, speed, _, _ = model.derivative_bounds(xl, hold, start+lo, near_width)
                    near = np.flatnonzero(np.asarray(hit["gap_left_m"]) <=
                                         speed[:4] * near_width + BUDGET).tolist()
                else:
                    near = list(range(4))
                potential = sorted(set(near) | set(hit["possible_feet"]))
                absolute = [TC+start+lo, TC+start+hi]
                enclosure = terminal_enclosure(model, xl, left, hold, start+lo, width, potential)
                report["event"] = dict(**hit, abs_bracket_s=absolute, bracket_width_s=width,
                                       state_left=xl.tolist(), held=hold.tolist(), previous=previous.tolist(),
                                       near_or_possible_feet=potential,
                                       support_order="UNIQUE" if len(potential) == 1 else "NEAR_OR_UNRESOLVED",
                                       path39_left=left[:39].tolist(), terminal42_left=left[39:81].tolist(),
                                       foot_velocity_left_deck_mps=foot_velocity(left).tolist(),
                                       foot_proxy_margins_left=left[93:105].reshape(4, 3).tolist(),
                                       center_raw_left=left[105:110].tolist(), enclosure=enclosure,
                                       remaining_at_latest_root_s=DEADLINE-absolute[1])
                require(absolute[0] >= 1001.795 and absolute[1] <= 1001.800,
                        f"earliest root outside nominal interval: {absolute}")
                require(selected in hit["crossing_feet"], "selected foot lacks crossing in earliest bracket")
                require(width <= ROOT_WIDTH and absolute[1] - absolute[0] <= ROOT_WIDTH and
                        absolute[1] <= 1001.9, "root width or original observation/deadline gate")
                require((left[:81] >= 0.).all(), "event left path39 or terminal42 gate")
                require((left[93:105].reshape(4, 3)[potential] >= 0.).all(), "event left foot impact gate")
                check_terminal(enclosure["terminal42_rows_20_to_41"],
                               enclosure["foot_proxy_margins_lower"], potential)
                return
            x, previous = point(HOLD)[0], hold
        raise ValueError("no reliable first root in nominal horizon")
    finally:
        report["geometry"] = dict(
            intervals=geometry.intervals, proven_until_abs_s=TC+geometry.proven_until,
            min_footprint_m=float(geometry.footprint) if np.isfinite(geometry.footprint) else None,
            min_attitude_margin=float(geometry.angle_margin) if np.isfinite(geometry.angle_margin) else None,
            min_prefix_gap_m=float(geometry.clearance) if np.isfinite(geometry.clearance) else None)
        report["path39_sample_min"] = path_min.tolist() if samples else None
        report["max_independent_point_discrepancy"] = max_error
