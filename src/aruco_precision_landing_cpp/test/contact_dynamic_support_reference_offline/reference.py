"""Fixed-pose offline inverse dynamics, one frozen diagnostic window."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np

S = np.diag([1., -1., -1.])
Z = np.array([0., 0., 1.])
TOL = 1e-10
GAP = .002
MIN_LOAD = .02
OUT = Path("build/contact_dynamic_support_reference_wrench_20261202")
CONFIG = Path("src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json")
FROZEN = Path("build/contact_window_rl_interface_20261201/portable-runtime/pair/frozen_input.json")


def verify_inputs():
    for line in (OUT / "inputs.sha256").read_text().splitlines():
        digest, path = line.split("  ", 1)
        if hashlib.sha256(Path(path).read_bytes()).hexdigest() != digest:
            raise ValueError(f"frozen input mismatch: {path}")


def rectangular_spacing(feet):
    x, y = (np.unique(feet[:, i]) for i in (0, 1))
    if (len(x) != 2 or len(y) != 2 or len(np.unique(feet[:, 2])) != 1
            or set(map(tuple, feet[:, :2])) != {(a, b) for a in x for b in y}):
        raise ValueError("necessary bound requires four distinct xy rectangle corners at equal z")
    return np.array([x[1]-x[0], y[1]-y[0]])


class Inputs:
    def __init__(self):
        verify_inputs()
        cfg = json.loads(CONFIG.read_text())
        frozen = json.loads(FROZEN.read_text())
        m, scene = cfg["model"], frozen["scene"]
        if (scene["id"], scene["seed"], scene["plant_step_s"], scene["planning_step_s"],
                frozen["epoch_origin_s"], frozen["mission_deadline_abs_s"]) != (
                "analytic_heave_roll", 0, .005, .05, 1000., 1002.):
            raise ValueError("unexpected frozen scene")
        self.model = m
        self.evidence = cfg["evidence"]
        self.epoch = frozen["epoch_origin_s"]
        self.heave, self.roll = scene["heave"], scene["roll"]
        self.contact = scene["contact"]
        self.k, self.damping, self.mu, self.epsilon, self.tau = self.contact
        self.target = np.array(frozen["target_offset_deck_m"])
        self.mass, self.gravity = m["mass_kg"], m["gravity_mps2"]
        self.inertia = np.array(m["inertia_com_body_kgm2"])
        self.arms = np.array(m["support_points_body_m"]) - m["r_bg_body_m"]
        self.arm_c = np.array(m["r_bc_body_m"]) - m["r_bg_body_m"]
        self.half = np.array([m["deck_half_length_x_m"], m["deck_half_width_y_m"]])
        self.spacing = rectangular_spacing(self.arms)
        self.tilt_bound = 2 * GAP / min(self.spacing)
        if self.tilt_bound >= 1 or self.target[2] != 0 or not np.all(self.arms[:, 2] == self.arm_c[2]):
            raise ValueError("unsupported reference geometry")
        self.depth = MIN_LOAD / (4 * self.k)
        self.com_deck = self.target - S @ self.arm_c - self.depth * Z
        c = cfg["constraints"]
        self.lo, self.hi, self.slew = (np.array(c[key]) for key in (
            "control_lower", "control_upper", "control_slew_scale"))


def sinusoid(triple, t):
    amplitude, frequency, phase = triple
    angle = frequency * t + phase
    position = amplitude * np.sin(angle)
    return position, amplitude * frequency * np.cos(angle), -frequency**2 * position


class Point:
    def __init__(self, i, absolute, case="seed0"):
        self.time = absolute
        self.case = case
        self.t = absolute - i.epoch
        self.heave = i.heave if case == "seed0" else [0., 0., 0.]
        self.roll = {"seed0": i.roll, "level": [0., 0., 0.],
                     "tilted": [.02, 0., np.pi/2]}[case]
        phi, rate, accel = sinusoid(self.roll, self.t)
        h, hd, hdd = sinusoid(self.heave, self.t)
        c, s = np.cos(phi), np.sin(phi)
        rd = S @ np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
        self.rb = rd @ S
        n = rd @ Z
        b = -self.rb @ Z
        wd = np.array([rate, 0., 0.])
        wn, an = rd @ wd, rd @ np.array([accel, 0., 0.])
        self.omega, self.alpha = self.rb.T @ wn, self.rb.T @ an
        self.q = np.array([np.cos(phi/2), np.sin(phi/2), 0., 0.])
        arm = rd @ i.com_deck
        self.p = h * Z + arm
        self.v = hd * Z + np.cross(wn, arm)
        self.a = hdd * Z + np.cross(an, arm) + np.cross(wn, np.cross(wn, arm))
        self.rho = i.com_deck + i.arms @ S
        # 共面模型的解析 gap 保留精确构造值，避免消减误差改写预载。
        self.rho[:, 2] = -i.depth
        self.relative = np.cross(wd, self.rho[:, 2, None] * Z)
        inside = (abs(self.rho[:, :2]) <= i.half).all(axis=1)
        gap, vn = self.rho[:, 2], self.relative[:, 2]
        self.fn = np.where(inside & (gap <= 0), np.maximum(0, -i.k*gap-i.damping*vn), 0.)
        vt = self.relative[:, :2]
        vt_norm = np.linalg.norm(vt, axis=1)
        ft = (-i.mu * self.fn / np.hypot(vt_norm, i.epsilon))[:, None] * vt
        self.forces = np.column_stack([ft, self.fn]) @ rd.T
        self.torque = np.cross(i.arms, self.forces @ self.rb).sum(axis=0)
        self.required_total = i.mass * (self.a - i.gravity * Z)
        self.required_thrust = self.required_total - self.forces.sum(axis=0)
        thrust = b @ self.required_thrust
        self.residual = self.required_thrust - thrust * b
        self.residual_norm = np.linalg.norm(self.residual)
        gyroscopic = np.cross(self.omega, i.inertia @ self.omega)
        # 仅对已知正定 3×3 惯量作线性代数求逆，无优化或动力学推进。
        rate_command = self.omega + i.tau * (
            self.alpha - np.linalg.solve(i.inertia, self.torque - gyroscopic))
        self.command = np.r_[thrust, rate_command]
        self.qdot = .5 * rate * np.array([-np.sin(phi/2), np.cos(phi/2), 0., 0.])
        self.box_margin = np.minimum(self.command-i.lo, i.hi-self.command)
        self.quiet_margins = {
            "normal_load_n": self.fn.sum()-MIN_LOAD, "attitude_rad": .10, "rate_radps": .20,
            "gap_m": GAP-abs(gap), "normal_speed_mps": .01-abs(vn),
            "tangent_speed_mps": .02-vt_norm, "footprint_m": i.half-abs(self.rho[:, :2]),
        }
        self.normal = n @ self.required_total
        self.normal_incompatible = self.normal < 0
        self.tangent = np.linalg.norm(self.required_total - self.normal * n)
        self.vmax = GAP * np.linalg.norm(np.cross(wd, Z))
        self.beta = i.mu * self.vmax / np.hypot(self.vmax, i.epsilon)
        self.tilt_ratio = i.tilt_bound / np.sqrt(1-i.tilt_bound**2)
        self.bound_margin = max(self.beta, self.tilt_ratio) * self.normal - self.tangent

    def native_request(self):
        return dict(q=self.q, p=self.p, v=self.v, omega=self.omega, u=self.command,
                    t=self.t, heave=self.heave, roll=self.roll)

    def record(self, native, errors):
        return dict(case=self.case, time_abs_s=self.time, t_epoch_s=self.t,
                    com_ned_m=self.p, velocity_ned_mps=self.v, acceleration_ned_mps2=self.a,
                    quaternion_wxyz=self.q, omega_body_radps=self.omega,
                    alpha_body_radps2=self.alpha, feet_deck_m=self.rho,
                    foot_relative_deck_mps=self.relative, force_ned_n=self.forces,
                    normal_force_n=self.fn, torque_body_nm=self.torque,
                    required_thrust_ned_n=self.required_thrust, command=self.command,
                    residual_ned_n=self.residual, residual_norm_n=self.residual_norm,
                    pointwise_dynamics=("INCOMPATIBLE" if self.residual_norm > TOL else
                                        "ZERO_WITHIN_TOLERANCE"),
                    quiet_analytic=all(np.all(np.asarray(v) >= 0) for v in self.quiet_margins.values()),
                    quiet_margins=self.quiet_margins, quiet_original=native["quiet"],
                    quiet_original_load_margin_n=sum(native["normal"])-MIN_LOAD,
                    box=bool(np.all(self.box_margin >= 0)), box_margin=self.box_margin,
                    normal_required_n=self.normal, normal_incompatible=self.normal_incompatible,
                    tangent_required_n=self.tangent, tilt_ratio_bound=self.tilt_ratio,
                    vt_bound_mps=self.vmax, friction_ratio_bound=self.beta,
                    necessary_margin_n=self.bound_margin, native=native, parity_max_abs=errors)


def encode(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value))


def serialize(value, indent=None):
    return json.dumps(value, default=encode, allow_nan=False, indent=indent, sort_keys=True)


def compare_native(i, points, executable):
    request = dict(points=[p.native_request() for p in points], target=i.target,
                   model=i.model, evidence=i.evidence, contact=i.contact)
    checked = subprocess.run([str(Path(executable).resolve())], input=serialize(request),
                             text=True, capture_output=True, check=True, timeout=10)
    native = json.loads(checked.stdout)
    if len(native) != len(points):
        raise ValueError("incomplete original evaluator response")
    result = []
    for point, row in zip(points, native):
        # 横向力缺口必须以负号出现在原 evaluator 的加速度差中。
        derivative = np.r_[point.v, point.a-point.residual/i.mass, point.qdot, point.alpha]
        expected = dict(rho=point.rho, relative=point.relative, force=point.forces,
                        normal=point.fn, derivative=derivative,
                        attitude_error=np.zeros(3), rate_error=np.zeros(3))
        errors = {key: np.max(abs(np.asarray(row[key]) - value)) for key, value in expected.items()}
        expected_quiet = all(np.all(np.asarray(value) >= 0)
                             for key, value in point.quiet_margins.items() if key != "normal_load_n")
        expected_quiet = expected_quiet and sum(row["normal"]) >= MIN_LOAD
        if not all(0 <= error <= TOL for error in errors.values()) or row["quiet"] is not expected_quiet:
            raise ValueError(f"original evaluator parity failed at {point.time}: {errors}")
        result.append(point.record(row, errors))
    return result


def make_report(i, executable):
    grid = [Point(i, (1001800 + k*5)/1000) for k in range(41)]
    controls = [Point(i, 1001.8, case) for case in ("level", "tilted")]
    data = compare_native(i, grid + controls, executable)
    points, fixtures = data[:41], data[41:]
    extrema = lambda key: [min(row[key] for row in points), max(row[key] for row in points)]
    previous = None
    for p in points[::10]:
        margin = None if previous is None else i.slew - abs(p["command"] - previous)
        p["slew_50ms_margin"] = margin
        p["slew_50ms"] = "UNKNOWN" if margin is None else bool(np.all(margin >= 0))
        previous = p["command"]
    for k, p in enumerate(points):
        if k % 10:
            p["slew_50ms"] = "NOT_ON_50MS_GRID"
    summary = dict(scope="KNOWN_MOTION_SYNTHETIC_FIXED_POSE_POINT_DIAGNOSIS",
                   decision_authority="INDEPENDENT_REVIEW_PENDING", seed=0,
                   reachability="UNKNOWN", physical_pairs_spent=0, physical_pair_cap=1,
                   contact_observed=False, candidate_search_closed=True,
                   point_count=len(points), parity_tolerance_si=TOL, residual_tolerance_n=TOL,
                   preload_n=MIN_LOAD, depth_m=i.depth, spacing_m=i.spacing,
                   com_deck_m=i.com_deck, tilt_bound=i.tilt_bound,
                   residual_range_n=extrema("residual_norm_n"),
                   necessary_margin_range_n=extrema("necessary_margin_n"),
                   normal_required_range_n=extrema("normal_required_n"),
                   original_quiet_count=sum(p["quiet_original"] for p in points),
                   analytic_quiet_count=sum(p["quiet_analytic"] for p in points),
                   original_quiet_load_margin_range_n=extrema("quiet_original_load_margin_n"),
                   max_native_error_si=max(max(p["parity_max_abs"].values()) for p in data),
                   box_count=sum(p["box"] for p in points),
                   slew_50ms=[p["slew_50ms"] for p in points[::10]],
                   fixtures=fixtures)
    return points, summary


def main(executable, output):
    output = Path(output).resolve()
    if not output.is_relative_to(OUT.resolve()) or shutil.disk_usage(output).free < 512*2**20:
        raise ValueError("output path or free-space budget")
    points, summary = make_report(Inputs(), executable)
    blobs = {"points.json": serialize(points, 2), "summary.json": serialize(summary, 2)}
    existing = sum(p.stat().st_size for p in OUT.rglob("*") if p.is_file())
    if existing + sum(len(s.encode())+1 for s in blobs.values()) > 16*2**20:
        raise ValueError("evidence budget")
    for name, contents in blobs.items():
        with (output / name).open("x") as stream:
            stream.write(contents + "\n")


if __name__ == "__main__":
    main(*sys.argv[1:])
