"""Algebra on frozen records. No state propagation or plant calls."""
import math

import numpy as np

EZ = np.array([0., 0., 1.])
EX = np.array([1., 0., 0.])
LOW = np.array([0., -1.5, -1.5, -1.5])
HIGH = np.array([30., 1.5, 1.5, 1.5])
SLEW = np.array([3., .15, .15, .15])
H = .002


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def rotation(q):
    require(np.isfinite(q).all() and abs(np.linalg.norm(q) - 1) < 1e-10,
            "invalid recorded quaternion")
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(y*x+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(z*x-w*y), 2*(z*y+w*x), 1-2*(x*x+y*y)]])


def rx(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])


def rotvec(r):
    v = np.array([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]]) / 2
    sine = np.linalg.norm(v)
    cosine = (np.trace(r)-1)/2
    require(cosine > -.5, "outside frozen SO(3) domain")
    return v * (math.atan2(sine, cosine)/sine if sine else 1.)


def sinusoid(parameters, t):
    a, w, phase = parameters
    z = a * math.sin(w*t+phase)
    return z, a*w*math.cos(w*t+phase), -w*w*z


def project(old, request):
    projected = np.clip(request, np.maximum(LOW, old-SLEW), np.minimum(HIGH, old+SLEW))
    return np.where(abs(projected-old) > SLEW, np.nextafter(projected, old), projected)


def gates(loaded, fn, g, vn, vt, inside, att, rate):
    return dict(contacted=loaded, total_force=bool(sum(fn) >= .02),
                gap=bool(max(abs(g)) <= H), normal_speed=bool(max(abs(vn)) <= .01),
                tangent_speed=bool(max(vt) <= .02), footprint=bool(all(inside)),
                attitude=bool(np.linalg.norm(att) <= .10),
                angular_rate=bool(np.linalg.norm(rate) <= .20))


def evaluate(state, u, t, config, model):
    x = np.asarray(state["packed"])
    require(x.shape == (13,) and np.isfinite(x).all(), "invalid recorded state")
    p, v, q, omega = x[:3], x[3:6], x[6:10], x[10:]
    r = rotation(q)
    scene = config["scene"]
    roll, droll, ddroll = sinusoid(scene["roll"], t)
    heave, dheave, ddheave = sinusoid(scene["heave"], t)
    aligned = rx(roll)
    d = aligned @ np.diag([1., -1., -1.])
    n = d[:, 2]
    nd = droll * np.cross(EX, n)
    ndd = ddroll * np.cross(EX, n) + droll * np.cross(EX, nd)
    dp, dv = p-heave*EZ, v-dheave*EZ
    arms = np.array(model["support_points_body_m"])-model["r_bg_body_m"]
    offsets = arms @ r.T
    rho = (dp+offsets) @ d
    plane = rho.copy()
    plane[:, 2] = 0.
    material = dheave*EZ + np.cross(droll*EX, plane @ d.T)
    offset_v = np.cross(omega, arms) @ r.T
    relative = v+offset_v-material
    b = relative @ d
    gap, vn = rho[:, 2], b[:, 2]
    vt = np.linalg.norm(b[:, :2], axis=1)
    half = [model["deck_half_length_x_m"], model["deck_half_width_y_m"]]
    inside = (abs(rho[:, :2]) <= half).all(axis=1)
    k, damping, mu, eps, tau = scene["contact"]
    active = state["contacted"] & inside & (gap <= 0.)
    fn = np.where(active, np.maximum(0., -k*gap-damping*vn), 0.)
    ft = -mu*(fn/np.hypot(vt, eps))[:, None]*b[:, :2]
    forces = np.column_stack([ft, fn]) @ d.T
    moments = np.cross(arms, forces @ r)
    normal_moments = np.cross(arms, fn[:, None]*(n @ r))
    inertia = np.array(model["inertia_com_body_kgm2"])
    iw = inertia @ omega
    gyro = -np.cross(omega, iw)
    servo = inertia @ ((np.asarray(u[1:])-omega)/tau) if state["contacted"] else -gyro
    contact_acc = np.linalg.solve(inertia, moments.sum(axis=0))
    gyro_acc = np.linalg.solve(inertia, gyro)
    servo_acc = np.linalg.solve(inertia, servo)
    gravity = model["gravity_mps2"]
    mass = model["mass_kg"]
    align = -(n @ r[:, 2])
    require(align > .5, "alignment outside frozen domain")
    thrust = -u[0]*r[:, 2]
    net = mass*gravity*EZ+thrust+forces.sum(axis=0)
    com_terms = np.array([gravity*n[2], u[0]*align/mass, -ddheave*n[2], sum(fn)/mass,
                          2*(nd @ dv)+ndd @ dp])
    other_foot = ((np.cross(omega, np.cross(omega, arms)) @ r.T) @ n +
                  2*offset_v @ nd+offsets @ ndd)
    foot_terms = np.column_stack([
        np.broadcast_to(com_terms, (4, 5)),
        *(np.cross(a, arms) @ r.T @ n for a in (servo_acc, contact_acc, gyro_acc)),
        other_foot])
    relative_r = aligned.T @ r
    att = rotvec(relative_r)
    rate = d.T @ (r @ omega-droll*EX)
    requested = np.r_[(mass*n[2]*(ddheave-gravity)-.1-damping*np.mean(vn))/align,
                      r.T @ (droll*EX)+rotvec(relative_r.T)/tau]
    spring = .5*k*np.sum(np.where(active, gap**2, 0.))
    ledger = np.r_[fn, net, r @ (servo+moments.sum(axis=0)),
                   thrust @ v+servo @ omega, np.sum(forces*material),
                   -np.sum(forces*relative)-k*np.sum(np.where(active, gap*vn, 0.))]
    return dict(p_com_ned_m=p, v_com_ned_mps=v, quaternion_wxyz=q,
                omega_frd_radps=omega, omega_error_deck_radps=rate,
                deck_roll_rad=roll, deck_roll_rate_radps=droll,
                deck_heave_ned_m=heave, deck_heave_velocity_ned_mps=dheave,
                deck_heave_acceleration_ned_mps2=ddheave, relative_rotation_vector_rad=att,
                com_deck_m=d.T @ dp, com_vn_mps=n @ dv+nd @ dp,
                rho_deck_m=rho, relative_velocity_deck_mps=b, gap_m=gap, vn_mps=vn,
                vt_mps=vt, fn_model_n=fn, force_model_ned_n=forces,
                moments_frd_nm=moments, normal_moments_frd_nm=normal_moments,
                net_contact_moment_frd_nm=moments.sum(axis=0),
                raw_kelvin_voigt_n=-k*gap-damping*vn,
                vn_at_zero_unilateral_force_mps=-k*gap/damping,
                servo_moment_frd_nm=servo, gyro_moment_frd_nm=gyro,
                omega_acc_terms_radps2=np.array([servo_acc, contact_acc, gyro_acc]),
                com_acc_terms_mps2=com_terms, foot_acc_terms_mps2=foot_terms,
                requested_u=requested, thrust_alignment=align,
                angular_momentum_ned_kgm2ps=r @ iw, ledger_rate=ledger,
                energy_j=.5*mass*(v @ v)+.5*(omega @ iw)-mass*gravity*p[2]+spring,
                quiet_gates=gates(state["contacted"], fn, gap, vn, vt, inside, att, rate))


def lag(omega, u, duration, tau):
    area = -tau*math.expm1(-duration/tau)
    return u+(omega-u)*math.exp(-duration/tau), u*duration+(omega-u)*area


def closure(event, command, points, config, model):
    t_q = config["mission_deadline_abs_s"]-.1
    t_0 = event["time_abs_s"]
    q = event["relative_rotation_vector_rad"]
    tau = config["scene"]["contact"][-1]
    width = np.ptp(np.array(model["support_points_body_m"])[:, 1])
    allowed_roll = math.asin(2*H/width)
    need_roll = max(0., -q[0]-allowed_roll)
    omega = event["omega_frd_radps"][0]
    old = command[1]
    first = points[0]["time_abs_s"]
    omega, angle = lag(omega, old, first-t_0, tau)
    ideal = old*(first-t_0)
    table = []
    for point in points:
        t = point["time_abs_s"]
        end = min(t_q, t+config["scene"]["planning_step_s"])
        if end <= t:
            break
        old = min(1.5, old+.15)
        omega, travel = lag(omega, old, end-t, tau)
        angle += travel
        ideal += old*(end-t)
        table.append(dict(start_abs_s=t, end_abs_s=end, command_radps=old,
                          actual_rate_upper_radps=omega, integrated_body_roll_rad=angle))
    deck_q = sinusoid(config["scene"]["roll"], t_q-config["epoch_origin_s"])[0]
    deck_travel = deck_q-event["deck_roll_rad"]
    displacement = np.maximum(0., event["gap_m"]-H)
    gap_span = np.ptp(event["gap_m"])
    # Conditional constant assisting FRD-x moment applied at first feedback.
    # The scalar lag kernel integrates to h - tau*(1-exp(-h/tau)).
    h = t_q-first
    inertia_x = model["inertia_com_body_kgm2"][0][0]
    required_torque = max(0., need_roll-(angle-deck_travel))*inertia_x/(h+tau*math.expm1(-h/tau))
    return dict(full_contact_reachability="UNKNOWN", slice="pure_roll_zero_contact_and_gyro_moments",
                latest_quiet_abs_s=t_q, budget_s=t_q-t_0,
                necessary_gap_span_m=2*H, start_gap_span_m=gap_span,
                required_span_reduction_m=max(0., gap_span-2*H),
                foot_closure_to_positive_quiet_edge_m=displacement,
                required_average_closing_speed_mps=displacement/(t_q-t_0),
                minimum_quasistatic_total_penetration_m=.02/config["scene"]["contact"][0],
                conditional_roll_limit_rad=allowed_roll, conditional_roll_change_required_rad=need_roll,
                deck_roll_travel_rad=deck_travel, conditional_command_integral_rad=ideal,
                conditional_relative_roll_upper_rad=angle-deck_travel,
                conditional_relative_roll_margin_rad=angle-deck_travel-need_roll,
                conditional_constant_assisting_torque_from_feedback_nm=required_torque,
                conditional_angular_schedule=table)
