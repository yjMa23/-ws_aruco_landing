"""Single pre-specified already-contacted reference and bounded point audit."""
import hashlib
import json
from pathlib import Path
import shutil
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent /
                       "contact_dynamic_support_reference_offline"))
from reference import (GAP, MIN_LOAD, S, TOL, Z, Inputs, Point,
                       compare_native, serialize, sinusoid)

OUT = Path("build/contact_dynamic_support_moving_reference_20261202")
PINS = Path(__file__).with_name("inputs.sha256")
OLD = Path("build/contact_dynamic_support_reference_wrench_20261202")
START = 1.8


def rhs(i, depth, z, load, t, state):
    y, speed = state
    phi, rate, alpha = sinusoid(i.roll, t)
    _, _, heave_acc = sinusoid(i.heave, t)
    slip = speed + rate * depth
    friction = -i.mu * load * slip / np.hypot(slip, i.epsilon)
    return np.array([speed, -(i.gravity - heave_acc) * np.sin(phi)
                     + alpha * z + rate**2 * y + friction / i.mass])


def integrate(i, depth, z, load, subdivisions):
    h = .005 / subdivisions
    state = np.array([i.com_deck[1], 0.])
    nodes = [state]
    for k in range(40 * subdivisions):
        t = START + k * h
        a = rhs(i, depth, z, load, t, state)
        b = rhs(i, depth, z, load, t+h/2, state+h*a/2)
        c = rhs(i, depth, z, load, t+h/2, state+h*b/2)
        d = rhs(i, depth, z, load, t+h, state+h*c)
        state = state + h*(a+2*b+2*c+d)/6
        if (k+1) % subdivisions == 0:
            nodes.append(state)
    return np.array(nodes)


def margins(rho, relative, normal, attitude, rate, half):
    return dict(normal_load_n=sum(normal)-MIN_LOAD, attitude_rad=.10-np.linalg.norm(attitude),
                rate_radps=.20-np.linalg.norm(rate), gap_m=GAP-abs(rho[:, 2]),
                normal_speed_mps=.01-abs(relative[:, 2]),
                tangent_speed_mps=.02-np.linalg.norm(relative[:, :2], axis=1),
                footprint_m=half-abs(rho[:, :2]))


class MovingPoint:
    native_request = Point.native_request

    def __init__(self, i, index, depth, z, load, state):
        self.t = START + index * .005
        self.time = (1001800 + 5 * index) / 1000
        self.heave, self.roll = i.heave, i.roll
        y, speed = state
        _, yacc = rhs(i, depth, z, load, self.t, state)
        phi, rate, alpha = sinusoid(i.roll, self.t)
        h, hd, ha = sinusoid(i.heave, self.t)
        c, s = np.cos(phi), np.sin(phi)
        rd = S @ np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
        rb = rd @ S
        n = rd @ Z
        self.d = np.array([i.com_deck[0], y, z])
        self.y_state = np.r_[state, yacc]
        self.omega = np.array([rate, 0., 0.])
        self.alpha = np.array([alpha, 0., 0.])
        self.q = np.array([np.cos(phi/2), np.sin(phi/2), 0., 0.])
        self.qdot = .5 * rate * np.array([-np.sin(phi/2), np.cos(phi/2), 0., 0.])
        dv = np.array([0., speed, 0.])
        self.p = h*Z + rd @ self.d
        self.v = hd*Z + rd @ (dv + np.cross(self.omega, self.d))
        self.a = ha*Z + rd @ (np.array([0., yacc, 0.])
                              + 2*np.cross(self.omega, dv)
                              + np.cross(self.alpha, self.d)
                              + np.cross(self.omega, np.cross(self.omega, self.d)))
        # 独立逐分量求导 NED 速度，核对旋转与 Coriolis 符号。
        vy, vz = speed-rate*z, rate*y
        ay, az = yacc-alpha*z, alpha*y+rate*speed
        derivative = np.array([0., -c*ay+s*az+rate*(s*vy+c*vz),
                               ha-s*ay-c*az+rate*(-c*vy+s*vz)])
        self.acceleration_error = np.max(abs(self.a-derivative))

        self.rho = self.d + i.arms @ S
        self.rho[:, 2] = -depth
        # 相对速度取相同 xy 处甲板平面材料点，负 gap 贡献正横向速度。
        self.relative = np.tile(dv + np.cross(self.omega, -depth*Z), (4, 1))
        inside = (abs(self.rho[:, :2]) <= i.half).all(axis=1)
        gap, vn = self.rho[:, 2], self.relative[:, 2]
        self.fn = np.where(inside & (gap <= 0), np.maximum(0., -i.k*gap-i.damping*vn), 0.)
        vt = self.relative[:, :2]
        ft = (-i.mu*self.fn / np.hypot(np.linalg.norm(vt, axis=1), i.epsilon))[:, None]*vt
        self.forces = np.column_stack([ft, self.fn]) @ rd.T
        self.torque = np.cross(i.arms, self.forces @ rb).sum(axis=0)
        required = i.mass*(self.a-i.gravity*Z) - self.forces.sum(axis=0)
        thrust = n @ (i.mass*(self.a-i.gravity*Z)) - load
        self.residual = required - thrust*n
        self.force_residual_deck = rd.T @ self.residual
        gyro = np.cross(self.omega, i.inertia @ self.omega)
        rate_command = self.omega + i.tau * (
            self.alpha - np.linalg.solve(i.inertia, self.torque-gyro))
        self.command = np.r_[thrust, rate_command]
        self.euler_residual = (i.inertia @ self.alpha - self.torque + gyro
                               - i.inertia @ (rate_command-self.omega)/i.tau)
        self.box_margin = np.minimum(self.command-i.lo, i.hi-self.command)
        self.half = i.half
        self.quiet_margins = margins(self.rho, self.relative, self.fn, np.zeros(3),
                                     np.zeros(3), i.half)

    def record(self, native, errors):
        original = margins(np.array(native["rho"]), np.array(native["relative"]),
                           native["normal"], native["attitude_error"], native["rate_error"],
                           self.half)
        failures = [key for key, value in original.items() if np.any(np.asarray(value) < 0)]
        if not native["quiet"]:
            failures.append("original_quiet")
        if min(native["normal"]) <= 0:
            failures.append("positive_load_each_foot")
        if np.any(self.box_margin < 0):
            failures.append("box")
        if max(np.linalg.norm(self.residual), np.linalg.norm(self.euler_residual),
               self.acceleration_error) > TOL:
            failures.append("point_dynamics")
        return dict(time_abs_s=self.time, t_epoch_s=self.t, com_deck_m=self.d,
                    y_state_si=self.y_state, com_ned_m=self.p, velocity_ned_mps=self.v,
                    acceleration_ned_mps2=self.a, quaternion_wxyz=self.q,
                    omega_body_radps=self.omega, alpha_body_radps2=self.alpha,
                    force_ned_n=self.forces, torque_body_nm=self.torque, command=self.command,
                    original_quiet=native["quiet"], quiet_margins=original,
                    total_normal_n=sum(native["normal"]), box_margin=self.box_margin,
                    tangent_residual_n=np.linalg.norm(self.force_residual_deck[:2]),
                    normal_residual_n=self.force_residual_deck[2],
                    euler_residual_nm=self.euler_residual,
                    analytic_acceleration_error_si=self.acceleration_error,
                    parity_max_abs=errors, native=native, failures=failures)


def report(i, executable):
    load = 2*i.mass*i.gravity*np.sin(i.roll[0])/i.mu if i.mu > 0 else 0.
    if not np.isfinite(load) or load <= 0 or i.k <= 0 or i.epsilon <= 0 or i.tau <= 0:
        raise ValueError("positive preload and contact parameters required")
    depth = load/(4*i.k)
    z = (i.target-S @ i.arm_c)[2] - depth
    coarse = integrate(i, depth, z, load, 10)
    fine = integrate(i, depth, z, load, 20)
    grid = [MovingPoint(i, k, depth, z, load, state) for k, state in enumerate(fine)]
    static = Point(i, 1001.8, "level")
    rows = compare_native(i, grid+[static], executable)
    points, fixture = rows[:-1], rows[-1]
    if (not fixture["quiet_original"] or not fixture["box"] or
            fixture["residual_norm_n"] > TOL or
            abs(sum(fixture["native"]["normal"])-MIN_LOAD) > TOL):
        raise ValueError("horizontal static fixture failed")
    previous = None
    for k, row in enumerate(points):
        row["rk4_coarse_y_speed_si"] = coarse[k]
        row["rk4_abs_difference_si"] = abs(fine[k]-coarse[k])
        if k % 10:
            row["slew_50ms"] = "NOT_ON_GRID"
            continue
        margin = None if previous is None else i.slew-abs(row["command"]-previous)
        row["slew_50ms_margin"] = margin
        row["slew_50ms"] = "UNKNOWN" if margin is None else bool(np.all(margin >= 0))
        if row["slew_50ms"] is False:
            row["failures"].append("slew_50ms")
        previous = row["command"]
    old = json.loads((OLD/"summary.json").read_text())
    old_points = json.loads((OLD/"points.json").read_text())
    if [p["time_abs_s"] for p in points] != [p["time_abs_s"] for p in old_points]:
        raise ValueError("fixed comparison grid mismatch")
    convergence = np.max(abs(fine-coarse), axis=0)
    failures = {str(p["time_abs_s"]): p["failures"] for p in points if p["failures"]}
    commands = np.array([p["command"] for p in points])
    summary = dict(seed=0, point_count=len(points), rk4_steps=[400, 800],
                   convergence_max_y_speed_si=convergence, convergence_tolerance_si=1e-8,
                   convergence_pass=bool(np.all(convergence <= 1e-8)),
                   pointwise_pass=not failures and bool(np.all(convergence <= 1e-8)),
                   failures=failures, preload_n=load, depth_m=depth,
                   max_relative_displacement_m=max(abs(fine[:, 0]-fine[0, 0])),
                   max_native_error_si=max(max(p["parity_max_abs"].values()) for p in rows),
                   max_tangent_residual_n=max(p["tangent_residual_n"] for p in points),
                   max_abs_normal_residual_n=max(abs(p["normal_residual_n"]) for p in points),
                   max_abs_euler_residual_nm=max(max(abs(p["euler_residual_nm"])) for p in points),
                   max_analytic_acceleration_error_si=max(p["analytic_acceleration_error_si"]
                                                          for p in points),
                   min_quiet_margin={key: min(np.min(p["quiet_margins"][key]) for p in points)
                                     for key in points[0]["quiet_margins"]},
                   max_abs_gap_m=max(np.max(abs(np.array(p["native"]["rho"])[:, 2])) for p in points),
                   max_tangent_speed_mps=max(np.max(np.linalg.norm(
                       np.array(p["native"]["relative"])[:, :2], axis=1)) for p in points),
                   normal_range_n=[min(p["total_normal_n"] for p in points),
                                   max(p["total_normal_n"] for p in points)],
                   command_min=commands.min(axis=0), command_max=commands.max(axis=0),
                   quiet_pass_count=sum(p["original_quiet"] for p in points),
                   box_pass_count=sum(np.all(p["box_margin"] >= 0) for p in points),
                   slew_50ms=[p["slew_50ms"] for p in points[::10]],
                   fixed_reference={key: old[key] for key in
                                    ("residual_range_n", "original_quiet_count", "box_count",
                                     "slew_50ms", "preload_n")},
                   static_fixture=fixture, continuous_qualification="UNKNOWN_SAMPLED_ONLY",
                   reachability="UNKNOWN", zoh_adoption="UNKNOWN", candidate_search_closed=True,
                   physical_pairs_spent=0, physical_pair_cap=1,
                   decision_authority="INDEPENDENT_REVIEW_PENDING")
    return points, summary


def main(executable, output):
    output = Path(output).resolve()
    if (not output.is_relative_to(OUT.resolve()) or
            min(shutil.disk_usage(p).free for p in (output, "/tmp")) < 512*2**20):
        raise ValueError("output path or free-space budget")
    for line in PINS.read_text().splitlines():
        digest, path = line.split("  ", 1)
        if hashlib.sha256(Path(path).read_bytes()).hexdigest() != digest:
            raise ValueError(f"frozen input mismatch: {path}")
    points, summary = report(Inputs(), executable)
    blobs = {"points.json": serialize(points, 2), "summary.json": serialize(summary, 2)}
    existing = sum(p.stat().st_size for p in OUT.rglob("*") if p.is_file())
    if existing + sum(len(s.encode())+1 for s in blobs.values()) > 16*2**20:
        raise ValueError("evidence budget")
    for name, contents in blobs.items():
        with (output/name).open("x") as stream:
            stream.write(contents + "\n")


if __name__ == "__main__":
    main(*sys.argv[1:])
