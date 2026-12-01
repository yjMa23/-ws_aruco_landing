"""Continuous verifier for a sealed, physical-unit sequence. No optimizer calls."""
import numpy as np

from witness import (BUDGET, FOOTPRINT, GAP, ROOT_WIDTH, TC, DEADLINE,
                     command_margins, foot_velocity, require, selected_foot)


class Unresolved(ValueError):
    """A named gate lacked sufficient evidence."""


class Geometry:
    def __init__(self, model):
        self.model = model
        self.count = 0
        self.min_footprint = np.inf
        self.min_path_angle_margin = np.inf
        self.min_proven_gap = np.inf
        self.last_proven_abs_s = None

    def scan(self, x, u, prev, start, h, left, right, depth=0):
        """Prove strict clearance or isolate the earliest crossing in time order."""
        self.count += 1
        if self.count > 10000:
            raise Unresolved("continuous subdivision node budget exhausted")
        x0, row = left
        x1, row1 = right
        base = start + h[0]
        width = h[1] - h[0]
        bounds = self.model.interval(x0, x1, u, base, width)
        _, _, acceleration, _ = self.model.derivative_bounds(x0, u, base, width)
        gap0, gap1 = .2 * row[GAP], .2 * row1[GAP]
        vn = foot_velocity(row)[:, 2]
        monotone_down = vn + acceleration[:4] * width < -BUDGET
        monotone_up = vn - acceleration[:4] * width > BUDGET
        gap_lower = np.maximum(bounds[GAP],
                               np.where(monotone_down, gap1 - BUDGET, -np.inf))
        gap_lower = np.maximum(gap_lower,
                               np.where(monotone_up, gap0 - BUDGET, -np.inf))
        positive = gap_lower > 0.
        footprint = bounds[FOOTPRINT].min()
        ob = np.linalg.norm(u[1:])
        angle_max = ((2 * np.pi / 3) * np.sqrt(max(0., 1 - row[36])) +
                     (ob + self.model.od) * width)
        angle_margin = 1 - (angle_max / (2 * np.pi / 3))**2
        if footprint > 0. and angle_margin > BUDGET and positive.all():
            self.min_footprint = min(self.min_footprint, footprint)
            self.min_path_angle_margin = min(self.min_path_angle_margin, angle_margin)
            self.min_proven_gap = min(self.min_proven_gap, gap_lower.min())
            self.last_proven_abs_s = TC + start + h[1]
            return None
        if (gap0 < -BUDGET).any():
            raise Unresolved(f"negative gap at unproven left endpoint {TC+base:.12f}, "
                             f"feet {np.flatnonzero(gap0 < -BUDGET).tolist()}")
        crossings = monotone_down & (gap0 > BUDGET) & (gap1 < -BUDGET)
        possible = ~positive
        if (width <= ROOT_WIDTH and crossings.any() and footprint > 0. and
                angle_margin > BUDGET and (positive | (monotone_down & (gap0 > BUDGET))).all()):
            self.min_footprint = min(self.min_footprint, footprint)
            self.min_path_angle_margin = min(self.min_path_angle_margin, angle_margin)
            self.last_proven_abs_s = TC + base
            bracket = dict(lo=base, hi=start + h[1],
                           possible_feet=np.flatnonzero(possible).tolist(),
                           crossing_feet=np.flatnonzero(crossings).tolist(),
                           gap_left_m=gap0.tolist(), gap_right_m=gap1.tolist(),
                           derivative_upper_mps=(vn + acceleration[:4] * width).tolist())
            return bracket, left, right
        if depth >= 20:
            raise Unresolved(f"geometry enclosure unresolved at [{TC+base:.12f}, "
                             f"{TC+start+h[1]:.12f}], gap_lower_m={gap_lower.tolist()}, "
                             f"feet={np.flatnonzero(possible).tolist()}, footprint={footprint}")
        middle_time = (h[0] + h[1]) / 2
        middle = self.model.point(x, u, prev, start, middle_time)
        # Keep the verified sign change together when the exact midpoint is
        # numerically indistinguishable from zero.
        if (np.abs(.2 * middle[1][GAP]) <= BUDGET).any():
            middle_time = h[0] + .375 * width
            middle = self.model.point(x, u, prev, start, middle_time)
        early = self.scan(x, u, prev, start, (h[0], middle_time), left, middle, depth + 1)
        return early or self.scan(x, u, prev, start, (middle_time, h[1]), middle, right, depth + 1)


def terminal_enclosure(model, x, row, u, t, width, possible_feet):
    """Conservative rows on the root bracket using left state and analytic rates."""
    _, rho_dot, rho_ddot, mass = model.derivative_bounds(x, u, t, width)
    gaps = .2 * row[GAP]
    gaps5 = np.r_[gaps, gaps.mean()]
    # Projected material velocity in D differs from rho_dot by omega_D x (g e_z).
    rel_rate = rho_ddot + model.alphad * (np.abs(gaps5) + rho_dot * width) + model.od * rho_dot
    velocity_delta = rel_rate * width
    relative = foot_velocity(row)
    vn = relative[:, 2]
    vt = np.linalg.norm(relative[:, :2], axis=1)
    upper_gap = gaps + rho_dot[:4] * width
    vn_low, vn_high = vn - velocity_delta[:4], vn + velocity_delta[:4]
    vt_high = vt + velocity_delta[:4]

    center_horizontal = .15 * np.sqrt(max(0., 1 - row[75])) + rho_dot[4] * width
    ob = np.linalg.norm(u[1:])
    angle = .10 * np.sqrt(max(0., 1 - row[76])) + (ob + model.od) * width
    rate = .20 * np.sqrt(max(0., 1 - row[77])) + ((ob + model.od) * ob + model.alphad) * width

    vn0 = np.r_[vn, row[105]]
    low, high = vn0 - velocity_delta, vn0 + velocity_delta
    epsilon, e = model.model["smooth_positive_epsilon_mps"], model.model["restitution"]
    closing = .5 * (np.hypot(low, epsilon) - low)
    # The smooth positive part and closing part have opposite monotonicity.
    separating = .5 * (np.hypot(high, epsilon) + high) + e * closing
    proxy = np.column_stack(((1 + e) * mass * closing, .5 * mass * closing**2, separating))
    proxy_margins = 1 - proxy / [.10, .005, .02]
    bounds = np.r_[(.01 - upper_gap) / .01,
                   np.column_stack(((vn_low + .05) / .05, (.02 - vn_high) / .05)).ravel(),
                   1 - (vt_high / .15)**2,
                   1 - (center_horizontal / .15)**2, 1 - (angle / .10)**2,
                   1 - (rate / .20)**2, proxy_margins[4]]
    return dict(terminal42_rows_20_to_41=bounds.tolist(), foot_proxy_upper=proxy[:4].tolist(),
                foot_proxy_margins_lower=proxy_margins[:4].tolist(),
                center_proxy_upper=proxy[4].tolist(),
                required_lower=[*bounds.tolist(), *proxy_margins[possible_feet].ravel().tolist()],
                position_error_horizontal_upper_m=center_horizontal,
                attitude_error_upper_rad=angle, angular_rate_error_upper_radps=rate)


def verify_candidate(model, entry, candidate, enforce_nominal=True):
    report = dict(continuous_status="UNKNOWN", samples=[], optimizer=candidate.get("optimizer"),
                  rejection_reasons=[])
    geometry = Geometry(model)
    reasons = report["rejection_reasons"]
    try:
        x, previous = map(lambda name: np.asarray(entry[name], dtype=float), ("state", "previous"))
        u = np.asarray(candidate["controls"], dtype=float)
        require(x.shape == (10,) and previous.shape == (4,) and u.shape == (16, 4) and
                np.isfinite(u).all(), "invalid candidate state/command dimensions or nonfinite command")
        controls = command_margins(u, previous)
        report["box_slew_margins"] = controls.tolist()
        require((controls >= 0).all(), f"invalid command box/slew at {np.unravel_index(controls.argmin(), controls.shape)}")
        selected = selected_foot(model, x, previous)
        report["selected_foot"] = selected
        require(selected == candidate["selected_foot"], "wrong deterministic selected foot")

        hit = None
        for tick, hold in enumerate(u):
            start = tick * .05
            old = previous if tick == 0 else u[tick - 1]
            left = model.point(x, hold, old, start, 0.)
            for j in range(11):
                h = j * .005
                right = left if j == 0 else model.point(x, hold, old, start, h)
                row = right[1]
                if tick == 15 and j == 9:
                    report["last_grid_pre_root_terminal42"] = row[39:81].tolist()
                    report["last_grid_pre_root_foot_proxy_margins"] = row[93:105].reshape(4, 3).tolist()
                    if (row[39:81] < 0.).any() or (row[93:105] < 0.).any():
                        reasons.append("0.795 s sampled terminal42/foot impact gate violation")
                if tick == 15 and j == 10:
                    gap = .2 * row[GAP[selected]]
                    report["nominal_end"] = dict(t_abs_s=TC + start + h,
                                                 gap_each_m=(.2 * row[GAP]).tolist(),
                                                 selected_gap_m=gap, sign_budget_m=BUDGET)
                    if gap > 0.:
                        reasons.append("selected foot gap positive at nominal bracket right")
                    if gap >= -BUDGET:
                        reasons.append("nominal bracket right lacks a resolved negative selected-foot gap")
                if j:
                    hit = geometry.scan(x, hold, old, start, ((j-1)*.005, h), left, right)
                    if hit:
                        bracket, (state_left, row_left), (_, row_right) = hit
                        lo, hi = bracket["lo"], bracket["hi"]
                        possible = bracket["possible_feet"]
                        _, speed, _, _ = model.derivative_bounds(
                            state_left, hold, lo, min(start + .05 - lo, 2 * ROOT_WIDTH))
                        near = np.flatnonzero(np.asarray(bracket["gap_left_m"]) <=
                                             speed[:4] * (hi - lo + ROOT_WIDTH) + BUDGET)
                        terminal = terminal_enclosure(model, state_left, row_left, hold, lo, hi-lo, possible)
                        report["event"] = dict(
                            **bracket, abs_bracket_s=[TC+lo, TC+hi], bracket_width_s=hi-lo,
                            support_order="NEAR_SIMULTANEOUS_OR_UNRESOLVED" if len(near) > 1 else "UNIQUE",
                            near_simultaneous_not_excluded_within_1us=near.tolist(),
                            state_left=state_left.tolist(), held=hold.tolist(), previous=old.tolist(),
                            path39_left=row_left[:39].tolist(), terminal42_left=row_left[39:81].tolist(),
                            terminal42_right_continuation=row_right[39:81].tolist(),
                            foot_velocity_left_deck_mps=foot_velocity(row_left).tolist(),
                            foot_proxy_margins_left=row_left[93:105].reshape(4, 3).tolist(),
                            center_raw_left=row_left[105:110].tolist(),
                            remaining_at_latest_root_s=DEADLINE-(TC+hi),
                            earliest_observation_100ms_possible=TC+hi <= 1001.9,
                            enclosure=terminal)
                        if enforce_nominal and (lo < .795 - 1e-15 or selected not in possible
                                                or selected not in bracket["crossing_feet"]):
                            reasons.append("earliest crossing outside nominal bracket or selected foot not established")
                        if TC+hi > 1001.9:
                            reasons.append("insufficient 100 ms observation time")
                        if (np.asarray(terminal["required_lower"]) <= BUDGET).any():
                            reasons.append("terminal42/first-foot impact root-bracket lower margin not positive")
                        if (row_left[:39] < 0).any() or (row_left[39:81] < 0).any():
                            reasons.append("path39/terminal42 at precontact bracket left violated")
                        break
                report["samples"].append(dict(t_abs_s=TC+start+h, tick=tick,
                                   gap_m=(.2 * row[GAP]).tolist(),
                                   velocity_deck_mps=foot_velocity(row).tolist(),
                                   path39=row[:39].tolist()))
                require((row[:39] >= 0.).all(), f"sampled path39 row {row[:39].argmin()} at {TC+start+h:.9f}")
                left = right
            if hit:
                break
            x = left[0]
        if hit is None:
            reasons.append("no sign-resolved contact in the 0.8 s horizon")
        if not reasons:
            report["continuous_status"] = "CONTINUOUS_NUMERICAL_WITNESS"
    except ValueError as error:
        reasons.append(str(error))
    for name in ("min_footprint", "min_path_angle_margin", "min_proven_gap"):
        value = getattr(geometry, name)
        report[name] = float(value) if np.isfinite(value) else None
    report["checked_intervals"] = geometry.count
    report["last_proven_abs_s"] = geometry.last_proven_abs_s
    return report
