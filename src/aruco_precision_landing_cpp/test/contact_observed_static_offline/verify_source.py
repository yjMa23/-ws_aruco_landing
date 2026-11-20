"""Independent live deterministic-source receipt, restricted to the STATIC test domain."""
import argparse
import collections
import copy
from fractions import Fraction as F
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import socket
import sys
import time

import mpmath as mp
import numpy as np
import source_archive
import physical_forecast_reference as physical_math
from physical_forecast_codec import unpack_physical_record

from certified_velocity_reference import intersect_errors

HERE = Path(__file__).resolve().parents[1]
_path = sys.path.copy()
try:
    for directory in ("contact_persistent_forest_offline", "contact_global_position_publication_offline",
                      "contact_prediction_journal_offline"):
        sys.path.insert(0, str(HERE / directory))
    import verify_stream as stream_math
    import verify_position as position_math
    import independent_journal as journal
finally:
    sys.path[:] = _path
mp.mp.dps = mp.iv.dps = 80


class ProofRejected(ValueError):
    pass


def need(condition, reason):
    if not condition:
        raise ProofRejected(reason)


def number(value):
    need(type(value) in (int, float) and math.isfinite(value), "NONFINITE_OR_NONNUMERIC")
    return F(value)


def up(value):
    value = F(value)
    result = float(value)
    return math.nextafter(result, math.inf) if F(result) < value else result


def down(value):
    value = F(value)
    result = float(value)
    return math.nextafter(result, -math.inf) if F(result) > value else result


def root_up(value):
    result = math.sqrt(up(value))
    while F(result) ** 2 < value:
        result = math.nextafter(result, math.inf)
    return result


def polynomial(mean, derivative, period):
    """Exact rational extrema of the existing quadratic reference on a whole cell."""
    p, v, a = map(number, mean)
    left, right = map(F, period)
    need(0 <= derivative <= 2 and left <= right, "INVALID_POLYNOMIAL_DOMAIN")
    if derivative == 2:
        return a, a
    values = [v + a * x if derivative else p + v * x + a * x * x / 2 for x in (left, right)]
    if derivative == 0 and a and left <= -v / a <= right:
        values.append(p - v * v / (2 * a))
    return min(values), max(values)


def coverage_motion(cells, means, origin, orientation_bounds=None):
    """Validate four-ball domination and derive whole-interval motion bounds."""
    need(len(cells) == 200 and len(means) == 6, "COMPLETE_200_CELL_COVERAGE_REQUIRED")
    need(orientation_bounds is None or len(orientation_bounds) == 200, "COMPLETE_VERIFIED_ORIENTATION_BOUNDS")
    origin = number(origin)
    need(F(1000) <= origin < 1030, "NO_POSITIVE_TASK_COVERAGE")
    rates = [max(map(abs, polynomial(means[j], 1, (0, 1)))) for j in (4, 5)]
    maxima = [F(0)] * 4
    horizon = F(0)
    for k, cell in enumerate(cells):
        left, right = number(cell["start"]), number(cell["end"])
        need(left == F(k / 200.) and right == F((k + 1) / 200.), "CELL_GAP_OR_GRID_CHANGE")
        need(len(cell["axis_error"]) == 6 and len(cell["balls"]) == 4, "MISSING_FOUR_CHANNELS")
        radii, speed, acceleration, mean_speed, mean_acceleration = [], [], [], [], []
        for axis, errors in enumerate(cell["axis_error"]):
            need(len(errors) == 3, "MISSING_AXIS_DERIVATIVE")
            row = []
            for derivative, pair in enumerate(errors):
                need(len(pair) == 2, "INVALID_AXIS_INTERVAL")
                lo, hi = map(number, pair)
                need(lo <= hi, "INVERTED_AXIS_INTERVAL")
                row.append(max(abs(lo), abs(hi)) + F(2e-10))
                if derivative:
                    nominal = polynomial(means[axis], derivative, (left, right))
                    magnitude = max(abs(nominal[0] + lo), abs(nominal[1] + hi))
                    (speed if derivative == 1 else acceleration).append(magnitude)
                    (mean_speed if derivative == 1 else mean_acceleration).append(max(map(abs, nominal)))
            radii.append(row)
        balls = list(map(number, cell["balls"]))
        need(all(v >= 0 for v in balls) and balls[2] <= F(math.pi), "INVALID_FOUR_BALLS")
        for d in (0, 1):
            need(balls[d] ** 2 >= sum((radii[j][d] ** 2 for j in range(3)), F(0)), "SHRUNK_TRANSLATION_BALL")
        orientation = sum((radii[j][0] for j in range(3, 6)), F(0)) if orientation_bounds is None else number(orientation_bounds[k])
        need(orientation >= 0 and balls[2] >= orientation, "SHRUNK_ORIENTATION_BALL")
        required = sum((radii[j][1] for j in range(3, 6)), F(0)) + (rates[0] + rates[1]) * radii[3][0] + rates[1] * radii[4][0] + F(2e-10)
        need(balls[3] >= required, "SHRUNK_ANGULAR_VELOCITY_BALL")
        if origin + right > 1030:
            continue
        horizon = right
        linear_v = F(root_up(sum((v * v for v in speed[:3]), F(0))))
        linear_a = F(root_up(sum((v * v for v in acceleration[:3]), F(0))))
        mean_v = F(root_up(sum((v * v for v in mean_speed[:3]), F(0))))
        mean_a = F(root_up(sum((v * v for v in mean_acceleration[:3]), F(0))))
        angular = sum(speed[3:], F(0))
        alpha = sum(acceleration[3:], F(0)) + speed[3] * speed[4] + speed[3] * speed[5] + speed[4] * speed[5]
        mean_w = sum(mean_speed[3:], F(0))
        mean_alpha = sum(mean_acceleration[3:], F(0)) + mean_speed[3] * mean_speed[4] + mean_speed[3] * mean_speed[5] + mean_speed[4] * mean_speed[5]
        # Also meet the existing guard's conservative NED-to-deck consistency gate.
        values = [max(linear_v, mean_v + balls[1]), max(linear_a, mean_a),
                  max(angular, mean_w * (1 + balls[2]) + balls[3]), max(alpha, mean_alpha)]
        maxima = list(map(max, zip(maxima, values)))
    need(horizon > 0, "NO_COMPLETE_CELL_BEFORE_TASK_END")
    return dict(trusted_horizon_s=down(horizon), coverage_interval_s=[0., down(horizon)],
                deck_motion=dict(zip(("speed_mps", "acceleration_mps2", "angular_speed_radps",
                                      "angular_acceleration_radps2"), map(up, maxima))))


def fingerprint(path):
    if source_archive.view(path) is not None:
        return source_archive.input_fingerprint(path)
    path = Path(path)
    digest = hashlib.sha256()
    with path.open("rb") as data:
        for block in iter(lambda: data.read(1024 * 1024), b""):
            digest.update(block)
    return {"path": str(path.resolve()), "bytes": path.stat().st_size, "sha256": digest.hexdigest()}


def records(path):
    with source_archive.open_binary(path) as data:
        for _, _, value in journal.records(data):
            yield unpack_physical_record(value)


def load_publication_journal(path):
    """Change only storage opening; retain the original owner/axis decoder and sparse expansion."""
    values, failure = [], None
    try:
        with source_archive.open_binary(path) as data:
            for _, _, value in position_math.old.completed.previous.cpj.records(data):
                values.append(position_math.old.completed.previous.expand(value))
    except (ValueError, EOFError) as error:
        failure = str(error)
    return values, failure


def world_intervals(cells, strip, world, anchor, origin):
    """Recenter the proven strip errors without discarding floating-point gauge error."""
    need(len(strip) == len(world) == 6, "SIX_WORLD_REFERENCES")
    need(strip[3:] == world[3:] and all(strip[j][2] == world[j][2] for j in range(3)),
         "WORLD_GAUGE_CHANGED_ORIENTATION_OR_ACCELERATION")
    delta, residual = [], []
    for j in range(3):
        dp = (number(strip[j][0]) + number(anchor["body_position_ned"][j]) +
              number(anchor["body_velocity_ned"][j]) * (number(origin) - number(anchor["time_s"])) - number(world[j][0]))
        dv = number(strip[j][1]) + number(anchor["body_velocity_ned"][j]) - number(world[j][1])
        delta.append((dp, dv))
        residual.append(dict(position_exact=str(dp), velocity_exact=str(dv)))
    intervals = []
    for cell in cells:
        row = [[tuple(map(number, pair)) for pair in axis] for axis in cell["axis_error"]]
        for j, (dp, dv) in enumerate(delta):
            offsets = [dp + number(t) * dv for t in (cell["start"], cell["end"])]
            row[j][0] = row[j][0][0] + min(offsets), row[j][0][1] + max(offsets)
            row[j][1] = tuple(v + dv for v in row[j][1])
        intervals.append(row)
    return intervals, residual


def forecast_nodes(means, cells):
    geometry = stream_math.geometry
    def multiply(a, b):
        w, x, y, z = a
        q, r, s, t = b
        return [w*q-x*r-y*s-z*t, w*r+x*q+y*t-z*s,
                w*s-x*t+y*q+z*r, w*t+x*s-y*r+z*q]
    out = []
    for k in range(201):
        tau = k / 200.
        values = [[geometry.mf(polynomial(m, d, (F(tau), F(tau)))[0]) for d in range(3)] for m in means]
        rotation, omega, alpha = geometry.motion(values)
        yaw, roll, pitch = [v[0] for v in values[3:]]
        quaternion = multiply(multiply(multiply([0, 1, 0, 0],
            [mp.cos(yaw/2), 0, 0, mp.sin(yaw/2)]),
            [mp.cos(roll/2), mp.sin(roll/2), 0, 0]), [mp.cos(pitch/2), 0, mp.sin(pitch/2), 0])
        q = list(map(float, quaternion))
        w, x, y, z = map(mp.mpf, q)
        represented = mp.matrix([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                                 [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                                 [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])
        need(abs(w*w+x*x+y*y+z*z-1) < mp.mpf(2e-10) and
             max(abs(represented[i, j]-rotation[i, j]) for i in range(3) for j in range(3)) < mp.mpf(2e-10),
             "NODE_QUATERNION_TRANSCRIPTION")
        for v in [v for row in values for v in row] + list(omega) + list(alpha):
            need(abs(mp.mpf(float(v))-v) < mp.mpf(2e-10), "NODE_REFERENCE_TRANSCRIPTION")
        adjacent = cells[max(0, k-1):min(200, k+1)]
        out.append(dict(tau=tau, p=[float(v[0]) for v in values[:3]], v=[float(v[1]) for v in values[:3]],
                        a=[float(v[2]) for v in values[:3]], q_wxyz=q, omega_ned=list(map(float, omega)),
                        alpha_ned=list(map(float, alpha)), balls=[max(c["balls"][j] for c in adjacent) for j in range(4)]))
    return out


def current_velocity_errors(data,leaves,predictions):
    """Use independently verified current supports and p-endpoint leaves, never snapshot fields."""
    need(set(predictions)==set(range(6)) and
         data['reference_axes']==[predictions[j] for j in range(6)],'CERTIFIED_CURRENT_REFERENCE_BINDING')
    models=[m for axis in data['axes'] for m in axis['models']]
    by_id={leaf['id']:leaf for leaf in leaves}
    need(len(by_id)==len(leaves)==len(models) and set(by_id)=={m['id'] for m in models},'ALL_ORIGINAL_ENDPOINTS')
    endpoints={m['id']:[[-by_id[m['id']]['upper'][e][0],by_id[m['id']]['upper'][e][1]] for e in range(2)] for m in models}
    means=[predictions[j]['curve']['mean_pva'] for j in range(6)]
    old_errors=position_math.physical.errors(models,endpoints,means)
    return intersect_errors(old_errors,[predictions[j] for j in range(6)],data['origin'])


class BootstrapProof:
    """Dynamic tree orchestration; all numerical tests reuse the existing forest reader."""
    def __init__(self, axis, history, origin, counts):
        self.axis, self.history, self.origin, self.counts = axis, copy.deepcopy(history), origin, counts
        self.nodes, self.retained = {}, []
        self.lower = [[None] * 3 for _ in range(3)]
        self.upper = [[None] * 3 for _ in range(3)]
        self.complete = False

    def node(self, e):
        old = stream_math.old
        need(not self.complete and e["axis"] == self.axis and e["id"] == len(self.nodes)
             and 0 <= e["depth"] <= 15 and len(self.nodes) < 8191, "BOOTSTRAP_NODE_ORDER")
        old.verify_spec(e, self.history, self.axis)
        s, cache = e["spec"], {}
        if e["parent"] == -1:
            need(e["id"] == e["depth"] == 0 and e["inherited_cap"] == [0., 0., 1., 0., .35, .35][self.axis]
                 and e["inherited_ranges"] == [[-1., 1.], [-1., 1.]], "ORIGINAL_BOOTSTRAP_ROOT")
            need(not s["harmonic"] or e["interval"] == [.1, 3.], "COMPLETE_ORIGINAL_FREQUENCY_DOMAIN")
        else:
            parent = self.nodes[e["parent"]]
            need(parent["kind"] == "SPLIT" and e["depth"] == parent["depth"] + 1 and
                 e["inherited_cap"] == parent["cap"] and e["inherited_ranges"] == parent["child_ranges"], "VALID_SPLIT_INHERITANCE")
            halves = [[parent["interval"][0], parent["middle"]], [parent["middle"], parent["interval"][1]]]
            need(e["interval"] in halves and e["interval"] not in parent["children"], "NO_MISSING_OR_DUPLICATE_FREQUENCY_HALF")
            parent["children"].append(e["interval"])
        if s["harmonic"]:
            old.verify_extra(e["base_extra_a"], e["base_extra_b"], e["inherited_ranges"], s["product_factor"])
        else:
            need(e["base_extra_a"] == e["base_extra_b"] == [], "AFFINE_NO_EXTRA_FACES")
        base, m = old.verify_pool(e["base_pool"], s, self.history, e["inherited_cap"], e["base_extra_a"], e["base_extra_b"], cache)
        need(e["base_rows"] == m, "BOOTSTRAP_BASE_ROW_COUNT")
        self.counts["bootstrap_phases"] += old.phase_check(e["phase"], base, len(s["scale"]))
        info = dict(kind=e["kind"], interval=e["interval"], middle=s["frequency"], depth=e["depth"],
                    children=[], cap=e["inherited_cap"], child_ranges=e["inherited_ranges"])
        if e["kind"] == "PRUNED":
            need(e["phase"]["pruned"], "STRICT_BOOTSTRAP_PRUNE_REQUIRED")
        else:
            need(not e["phase"]["pruned"] and 0 <= F(e["cap"]) <= F(e["inherited_cap"]), "VALID_RETAINED_CAP")
            ranges, cap = e["ranges"], F(e["cap"])
            if s["harmonic"]:
                need(len(e["coefficients"]) == 4, "FOUR_BOOTSTRAP_COEFFICIENTS")
                for j in range(2):
                    for sign, q in zip((-1, 1), e["coefficients"][2*j:2*j+2]):
                        direction = [0.] * 7
                        direction[2+j] = float(sign)
                        need(q["q"] == direction, "COEFFICIENT_DIRECTION")
                        self.counts["bootstrap_supports"] += old.support_check(q, base)
                    need(ranges[j] == [max(-1., -e["coefficients"][2*j]["bound"]), min(1., e["coefficients"][2*j+1]["bound"])], "EXACT_COEFFICIENT_RANGE")
                fallback = any(a > b for a, b in ranges)
                need(e.get("coefficient_contradiction_fallback", False) == fallback, "COEFFICIENT_CONTRADICTION_FALLBACK")
                if fallback:
                    need(cap == F(e["inherited_cap"]) and e["extra_a"] == e["extra_b"] == [], "NO_UNPROVEN_CAP_AFTER_CONTRADICTION")
                else:
                    magnitude = [max(map(abs, map(F, pair))) for pair in ranges]
                    need(cap == F(e["inherited_cap"]) or cap * cap >= F(s["scale"][2]) ** 2 * sum(v*v for v in magnitude), "PROVEN_BOOTSTRAP_CAP")
                    old.verify_extra(e["extra_a"], e["extra_b"], ranges, s["product_factor"])
                    info["child_ranges"] = ranges
            else:
                need(e["coefficients"] == [] and cap == 0 and e["extra_a"] == e["extra_b"] == [], "ORIGINAL_AFFINE_BOOTSTRAP")
            info["cap"] = e["cap"]
            pool, m = old.verify_pool(e["refined_pool"], s, self.history, cap, e["extra_a"], e["extra_b"], cache)
            need(e["refined_rows"] == m, "BOOTSTRAP_REFINED_ROW_COUNT")
            self.counts["bootstrap_phases"] += old.phase_check(e["refined_phase"], pool, len(s["scale"]))
            if e["kind"] == "REFINED_PRUNED":
                need(e["refined_phase"]["pruned"], "STRICT_REFINED_PRUNE_REQUIRED")
            else:
                need(not e["refined_phase"]["pruned"], "ACTIVE_NODE_NOT_PRUNED")
                if e["kind"] == "RETAINED":
                    seen = {}
                    for q in e["supports"]:
                        d, k, sign = q["derivative"], [.05, .25, 1.].index(q["tau"]), q["sign"]
                        need(d in (0, 1, 2) and sign in (-1, 1) and (d, k, sign) not in seen, "ALL_BOOTSTRAP_DIRECTIONS")
                        seen[d, k, sign] = q
                        self.counts["bootstrap_supports"] += old.support_check(q, pool)
                        required = old.padding(s, F(self.origin) + F(q["tau"]), d, [sign*v for v in q["q"]], cap, cache) + F(2e-10)
                        need(F(q["pad"]) >= required and F(q["pad"]) - required < F(1e-8), "BOOTSTRAP_PHYSICAL_PADDING")
                    need(len(seen) == 18, "ALL_18_BOOTSTRAP_DIRECTIONS")
                    for d in range(3):
                        for k in range(3):
                            minus, plus = seen[d, k, -1], seen[d, k, 1]
                            offset = F(s["offset"]) if d == 0 else F(0)
                            lo, hi = offset-F(minus["bound"])-F(minus["pad"]), offset+F(plus["bound"])+F(plus["pad"])
                            self.lower[d][k] = lo if self.lower[d][k] is None else min(self.lower[d][k], lo)
                            self.upper[d][k] = hi if self.upper[d][k] is None else max(self.upper[d][k], hi)
                    self.retained.append(dict(id=e["id"], interval=e["interval"], cap=e["cap"]))
                else:
                    need(e["kind"] == "SPLIT", "KNOWN_BOOTSTRAP_NODE_KIND")
        self.nodes[e["id"]] = info
        self.counts["bootstrap_nodes"] += 1

    def finish(self, e):
        need(not self.complete and self.nodes and self.retained and e["axis"] == self.axis and
             e["nodes"] == len(self.nodes) and e["remaining_frontier"] == 0 and e["complete"] is True
             and e["retained"] == self.retained, "COMPLETE_BOOTSTRAP_POPULATION")
        need(e["phase_failures"] == e["support_backend_failures"] == 0, "BOOTSTRAP_NUMERICAL_GATE")
        for node in self.nodes.values():
            need(len(node["children"]) == (2 if node["kind"] == "SPLIT" else 0), "FULL_FREQUENCY_TREE_COVERAGE")
        for d in range(3):
            for k in range(3):
                lo, hi = F(e["lower"][d][k]), F(e["upper"][d][k])
                need(lo <= self.lower[d][k] <= self.upper[d][k] <= hi and
                     self.lower[d][k]-lo < F(1e-8) and hi-self.upper[d][k] < F(1e-8), "BOOTSTRAP_AGGREGATE_BOUNDS")
        need(e["nominal"]["valid"] is True and e["nominal"]["status"] == 0, "ORIGINAL_BOOTSTRAP_NOMINAL_GATE")
        self.complete = True


class SourceVerifier:
    def __init__(self, runtime_epoch=None):
        need(runtime_epoch is None or type(runtime_epoch) is int and 0 < runtime_epoch < 2**64, "VALID_RUNTIME_EPOCH")
        self.runtime_epoch = runtime_epoch
        self.tick = -1
        self.verified = None
        self.counts = collections.Counter()
        self.contexts = {}
        self.histories = [{"times": [], "values": [], "errors": []} for _ in range(6)]
        self.generations = [0] * 6
        self.bootstrap = {}
        self.inputs = []
        self.anchor = None
        self.last_visible = self.last_yaw = None
        self.current = {}
        self.queries = {}
        self.predictions = {}
        self.physical_verifier = self.physical_end = None
        self.prefix_digest = hashlib.sha256()
        random = np.random.RandomState(1100000001).randint(0, 2 ** 32, size=1 + 601 * 6, dtype=np.uint32)
        self.phase = int(random[0] % 31)
        self.noise = np.sqrt(3.) * np.array([.01, .01, .015, .003, .003, .003]) * (2 * (random[1:].astype(float).reshape(601, 6) + .5) / 4294967296. - 1.)

    def observation(self, event, result, live):
        tick, origin = result["tick"], result["origin"]
        need(type(tick) is int and tick == self.tick + 1 and 0 <= tick <= 600 and
             result["sequence"] == tick and origin == 1000. + tick * .05, "CONTIGUOUS_ORIGINAL_OBSERVATION_CLOCK")
        observation = result["observation"]
        emitted = dict(observation, record="observation", episode=0, frame_id=tick)
        need(event == emitted and observation["episode"] == "controller_development_static_1100000001" and
             observation["seed"] == 1100000001 and observation["scene"] == "static" and
             observation["split"] == "development" and observation["sequence"] == tick and
             observation["time_s"] == origin and observation["tick"] == tick, "EXACT_CURRENT_OBSERVATION_IDENTITY")
        if live is not None:
            need(live["tick"] == tick and live["origin"] == origin and live["observation"] == observation and
                 live["body_position"] == observation["body_position_ned"] and
                 live["body_velocity"] == observation["body_velocity_ned"], "SAME_ACTUAL_HARNESS_BODY_INPUT")
        available = (tick + self.phase) % 31 >= 2 and not (120 <= tick % 300 <= 128 or 200 <= tick % 300 <= 246)
        need(observation["dropout_phase"] == self.phase and observation["available"] is available, "ORIGINAL_DROPOUT_RULE")
        body, velocity, relative, quaternion = [observation[k] for k in
            ("body_position_ned", "body_velocity_ned", "relative_position_ned", "quaternion_wxyz")]
        need(all(len(v) == n for v, n in ((body, 3), (velocity, 3), (relative, 3), (quaternion, 4))), "RAW_OBSERVATION_SHAPE")
        for v in body + velocity + relative + quaternion:
            number(v)
        # This checks the fixed sensor recipe, never feeds truth to prediction/control.
        need(max(abs(relative[j] + body[j] - self.noise[tick, j]) for j in range(3)) < 3e-12, "ORIGINAL_RELATIVE_NOISE_RECIPE")
        need(all(abs(mp.mpf(relative[j])+mp.mpf(body[j])) <= mp.sqrt(3)*mp.mpf((.01, .01, .015)[j])
                 for j in range(3)), "ACTUAL_TRANSLATION_NOISE_WITHIN_ORIGINAL_BOUND")
        rotation_noise = [mp.mpf(float(v)) for v in self.noise[tick, 3:]]
        angle = mp.sqrt(sum(v*v for v in rotation_noise))
        vector = [v * mp.sin(angle/2) / angle if angle else mp.mpf(0) for v in rotation_noise]
        expected_q = [-vector[0], mp.cos(angle/2), vector[2], -vector[1]]
        need(max(abs(mp.mpf(v)-q) for v, q in zip(quaternion, expected_q)) < mp.mpf(3e-12), "ORIGINAL_ROTATION_NOISE_RECIPE")
        qw, qx, qy, qz = map(mp.mpf, quaternion)
        rotation_vector = [-qw, -qz, qy]
        length = mp.sqrt(sum(v*v for v in rotation_vector))
        scale = 2*mp.atan2(length, qx)/length if length else mp.mpf(0)
        need(all(abs(v*scale) <= mp.sqrt(3)*mp.mpf(.003) for v in rotation_vector), "ACTUAL_ROTATION_NOISE_WITHIN_ORIGINAL_BOUND")
        if available:
            if self.anchor is None:
                self.anchor = dict(time_s=origin, body_position_ned=body, body_velocity_ned=velocity)
                need(all(abs(number(v)) <= 8 for v in velocity), "ANCHOR_OUTSIDE_ORIGINAL_DRIFT_PRIOR")
            w, x, y, z = map(mp.mpf, quaternion)
            norm = mp.sqrt(w*w+x*x+y*y+z*z)
            need(abs(norm-1) < mp.mpf(2e-10), "INVALID_SENSOR_QUATERNION")
            w, x, y, z = [v/norm for v in (w, x, y, z)]
            yaw = mp.atan2(-2*(x*y-w*z), -1+2*(x*x+z*z))
            roll = mp.asin(-2*(y*z+w*x))
            pitch = mp.atan2(2*(x*z-w*y), -1+2*(x*x+y*y))
            need(abs(roll) <= mp.mpf(.36) and abs(pitch) <= mp.mpf(.36), "ORIGINAL_OBSERVATION_CHART")
            rho = mp.sqrt(3)*mp.mpf(.003)
            left, right = yaw-mp.mpf(.010), yaw+mp.mpf(.010)
            support = max(abs(mp.sin(t))+abs(mp.cos(t)) for t in (left, right))
            if any(left <= mp.pi/4+k*mp.pi/2 <= right for k in range(-8, 9)):
                support = mp.sqrt(2)
            path = min(mp.mpf(.35)+mp.sqrt(3)*rho, abs(roll)+mp.mpf(.010))
            errors = [mp.sqrt(3)*mp.mpf(s) for s in (.01, .01, .015)] + [rho*(1+mp.tan(path)*support), rho*support, rho*support/mp.cos(path)]
            recapture = self.last_visible is not None and 4*(F(origin)-F(self.last_visible))+F(.020) >= F(math.pi)
            need(observation["recapture"] is recapture, "ORIGINAL_YAW_REACQUISITION_RULE")
            if recapture:
                self.histories[3] = dict(times=[], values=[], errors=[])
                self.generations[3] += 1
            elif self.last_visible is not None:
                yaw += 2*mp.pi*round(float((self.last_yaw-yaw)/(2*mp.pi)))
            anchor = self.anchor
            values = [mp.mpf(relative[j])+mp.mpf(body[j])-mp.mpf(anchor["body_position_ned"][j])-
                      mp.mpf(anchor["body_velocity_ned"][j])*(mp.mpf(origin)-mp.mpf(anchor["time_s"])) for j in range(3)] + [yaw, roll, pitch]
            need(len(observation["values"]) == len(observation["errors"]) == 6, "SIX_OBSERVED_CHANNELS")
            for j, history in enumerate(self.histories):
                value, error = observation["values"][j], observation["errors"][j]
                need(number(error) > 0 and mp.mpf(error) >= errors[j]+abs(values[j]-mp.mpf(value)), "ORIGINAL_NOISE_AND_TRANSFORM_ERROR_OUTER")
                history["times"].append(origin)
                history["values"].append(value)
                history["errors"].append(error)
            self.last_visible, self.last_yaw = origin, yaw
        else:
            need(observation["values"] is None and observation["errors"] is None and observation["recapture"] is False, "NO_FAKE_OBSERVATION_DURING_DROPOUT")
        need(observation["axis_generation"] == self.generations[3], "ORIGINAL_YAW_GENERATION")
        if self.anchor is not None:
            need(observation["anchor"] == self.anchor and observation["last_visible"] == self.last_visible, "UNCHANGED_CAUSAL_ANCHOR")
        self.tick = tick
        self.counts["observations"] += 1

    def current_problem(self, e):
        key = e["axis"], e["axis_generation"], e["original_leaf"]
        c, h = self.contexts[key], self.histories[key[0]]
        need(c["active"] and e["revision"] == c["rhs_revision"] and e["samples"] == len(h["times"])
             and e["observed"] == h["times"][-1], "CURRENT_P_VERSION_OR_SAMPLES_MISMATCH")
        need(e["spec"] == dict(c["spec"], amplitude=c["cap"]) and e["queries_accepted"] is True and
             not c["pending_rhs"], "CURRENT_P_SPEC_OR_NUMERICAL_GATE")
        n, problem = len(c["spec"]["scale"]), e["problem"]
        rows = c["m0"] + 2*n + 2*(len(h["times"])-c["init"])
        need(problem["columns"] == n and len(problem["b"]) == rows and len(problem["a"]) == rows*n,
             "COMPLETE_CURRENT_P_ROW_COUNT")
        for v in problem["a"] + problem["b"]:
            number(v)
        full = dict(e, leaf=key[2], rhs_revision=e["revision"], initial_rows=c["m0"],
                    row_caps=c["row_caps"] + [c["cap"]]*(len(h["times"])-len(c["row_caps"])),
                    extra_a=c["extra_a"], extra_b=c["extra_b"],
                    row_pool=[dict(id=i, a=problem["a"][i*n:(i+1)*n], b=b) for i, b in enumerate(problem["b"])])
        if c.get("product_expected"):
            full["product_bounds"] = c["product_bounds"]
        check = copy.deepcopy(c)
        check["pool"], check["pool_revision"] = {}, {}
        stream_math.check_pool(full, check, h, self.counts)
        # Every already consumed certificate row must be the same full-P row/version.
        for i, (a, b) in c["pool"].items():
            need(tuple(map(F, problem["a"][i*n:(i+1)*n])) == tuple(map(F, a)), "CURRENT_P_CHANGED_STABLE_A")
            if c["pool_revision"].get(i) == c["rhs_revision"]:
                need(problem["b"][i] == b, "CURRENT_P_CHANGED_CONSUMED_RHS")
        need(key not in self.current, "DUPLICATE_CURRENT_P")
        self.current[key] = e
        self.counts["full_current_problems"] += 1

    def event(self, e, origin):
        kind = e["record"]
        axis, generation = e["axis"], e["axis_generation"]
        need(type(axis) is int and 0 <= axis < 6 and generation == self.generations[axis], "CURRENT_AXIS_GENERATION")
        h, tree_key = self.histories[axis], (axis, generation)
        if kind in ("bootstrap_node", "bootstrap_axis"):
            tree = self.bootstrap.setdefault(tree_key, BootstrapProof(axis, h, origin, self.counts))
            if kind == "bootstrap_axis":
                tree.finish(e)
            else:
                tree.node(e)
                if e["kind"] == "RETAINED":
                    key, spec, N = (axis, generation, e["id"]), dict(e["spec"], amplitude=e["cap"]), len(h["times"])
                    need(key not in self.contexts, "UNIQUE_BOOTSTRAP_LEAF")
                    self.contexts[key] = dict(spec=spec, cap=e["cap"], init=N, m0=(12 if spec["harmonic"] else 0)+2*N+len(e["extra_b"]),
                        extra_a=e["extra_a"], extra_b=e["extra_b"], row_caps=[e["cap"]]*N, pool={}, cache={}, active=True,
                        interval=e["interval"], versioned_rhs=True, rhs_revision=0, pool_revision={}, pending_rhs=False,
                        product_expected=spec["harmonic"], product_start=None, initial_ranges=e["ranges"])
            return
        if kind == "product_bounds_initialized":
            stream_math.initialize_products(e, self.contexts[axis, generation, e["leaf"]], self.counts)
            return
        need(tree_key in self.bootstrap and self.bootstrap[tree_key].complete, "COMPLETE_BOOTSTRAP_BEFORE_CURRENT_USE")
        if kind == "persistent_axis_initialized":
            return
        if kind == "current_problem":
            self.current_problem(e)
            return
        if kind == "axis_prediction":
            self.prediction(axis, e["prediction"], origin)
            return
        key = axis, generation, e["leaf"]
        c = self.contexts[key]
        need(c["active"] and e["samples"] == len(h["times"]), "CURRENT_CAUSAL_SAMPLE_COUNT")
        if kind == "rhs_event":
            stream_math.apply_rhs_event(e, c, self.counts)
            return
        need(kind in ("cap_event", "product_support_event", "phase_event", "current_query_proof"), "UNKNOWN_OR_FAILED_SOURCE_EVENT")
        need(e["initial_samples"] == c["init"] and e["interval"] == c["interval"], "UNCHANGED_INITIAL_SAMPLES_AND_LEAF")
        stream_math.check_pool(e, c, h, self.counts)
        for support in e["supports"]:
            stream_math.support(support, c, self.counts)
        if kind in ("cap_event", "product_support_event"):
            stream_math.coefficient_event(e, c, self.counts)
        elif kind == "phase_event" and e["pruned"]:
            proof = e["phase"]["certificate"]
            need(e["phase"]["valid"] and e["phase"]["status"] == 0 and proof is not None, "STRICT_CURRENT_PHASE_REQUIRED")
            stream_math.current_rows(c, proof["rows"])
            stream_math.certificate([0.] * len(c["spec"]["scale"]), proof["rows"], proof["weights"], c["pool"], proof["bound"], True)
            need(proof["bound"] > 1e-10, "STRICT_CURRENT_PHASE_MARGIN")
            c["active"] = False
            self.counts["strict_phase_prunes"] += 1
        elif kind == "current_query_proof":
            need(key in self.current and key not in self.queries and e["query_time"] == h["times"][-1] and
                 0 <= F(origin)-F(e["query_time"]) <= 1 and e["time"] == origin and len(e["supports"]) == 6, "SIX_CURRENT_STATE_SUPPORTS")
            seen = {}
            for q in e["supports"]:
                d, sign = q["derivative"], q["sign"]
                need(d in (0, 1, 2) and sign in (-1, 1) and q["tau"] == 0 and (d, sign) not in seen, "CURRENT_SUPPORT_DIRECTION")
                seen[d, sign] = q
                pad = stream_math.padding(c["spec"], e["query_time"], d, [sign*v for v in q["q"]], c["cap"], c["cache"]) + F(2e-10)
                need(F(q["pad"]) >= pad, "CURRENT_PHYSICAL_PADDING")
            for d in range(3):
                lo, hi = seen[d, -1], seen[d, 1]
                offset = F(c["spec"]["offset"]) if d == 0 else F(0)
                need(F(e["lower"][d]) <= offset-F(lo["bound"])-F(lo["pad"]) and
                     F(e["upper"][d]) >= offset+F(hi["bound"])+F(hi["pad"]), "CURRENT_STATE_OUTER")
            self.queries[key] = e

    def prediction(self, axis, p, origin):
        active = {key: c for key, c in self.contexts.items() if key[:2] == (axis, self.generations[axis]) and c["active"]}
        need(active and p["complete"] is True and p["failures"] == 0 and p["current_time"] == origin and
             p["H_s"] == 0 and axis not in self.predictions, "COMPLETE_CURRENT_AXIS_PREDICTION")
        expected = [dict(id=key[2], cap=c["cap"], interval=c["interval"]) for key, c in active.items()]
        need(p["retained"] == expected and {key for key in self.current if key[0] == axis} == set(active) and
             {key for key in self.queries if key[0] == axis} == set(active), "COMPLETE_CURRENT_RETAINED_POPULATION")
        for d in range(3):
            need(p["current_lower"][d] == min(self.queries[key]["lower"][d] for key in active) and
                 p["current_upper"][d] == max(self.queries[key]["upper"][d] for key in active), "EXACT_CURRENT_UNION")
        need(F(p["physical_jerk_cap"]) >= stream_math.physical_cap(p["retained"], 3), "ORIGINAL_CURRENT_PHYSICAL_JERK")
        for d in range(3):
            for k, tau in enumerate((.05, .25, 1.)):
                lo, hi = stream_math.current_math.add(stream_math.current_math.reference(p["curve"], origin, d, (tau, tau)),
                                                     stream_math.current_math.error(p, origin, d, (tau, tau)))
                need(F(p["lower"][d][k]) <= lo <= hi <= F(p["upper"][d][k]), "ORIGINAL_CURRENT_TAYLOR_OUTER")
        self.predictions[axis] = p

    def publication_records(self, models, records):
        """Adapt physical Source duals only after the full current models are bound."""
        models = sorted(models, key=lambda m: m["id"])
        adapted = list(records)
        for index, record in enumerate(records):
            if record["record"] != "upper" or not ({"initial_rows", "physical_rows"} & record.keys()):
                continue
            need({"initial_rows", "physical_rows"} <= record.keys(), "COMPLETE_NATIVE_ROW_METADATA")
            leaf = record["leaf"]
            need(type(leaf) is int and 0 <= leaf < len(models), "CURRENT_NATIVE_LEAF")
            model = models[leaf]
            problem = model["problem"]
            n, total = problem["columns"], len(problem["b"])
            initial, physical = record["initial_rows"], record["physical_rows"]
            need(type(initial) is int and type(physical) is int and 0 <= initial <= physical,
                 "INTEGER_NATIVE_ROW_METADATA")
            if initial == physical == total:
                continue
            key = tuple(model["key"][1:])
            need(key in self.contexts, "VERIFIED_NATIVE_SOURCE_CONTEXT")
            context = self.contexts[key]
            need(context["active"] and initial == context["m0"] and physical + 2*n == total and
                 physical == context["m0"] + 2*(model["samples"]-context["init"]),
                 "CAUSAL_NATIVE_PHYSICAL_ROW_IDENTITY")
            for offset in range(2*n):
                row = initial + offset
                need(problem["a"][row*n:(row+1)*n] ==
                     [float((1 if offset % 2 == 0 else -1) if k == offset//2 else 0) for k in range(n)]
                     and problem["b"][row] == 1., "ORIGINAL_NATIVE_STABLE_BOX")
            if not record["raw"]["backend_attempted"]:
                continue
            backend = record["raw"]["backend"]
            need(len(backend["dual"]) == physical, "PHYSICAL_NATIVE_DUAL_SHAPE")
            dual = [max(F(0), number(v)) for v in backend["dual"]]
            ids = list(range(initial)) + list(range(initial+2*n, total))
            rhs = sum((w*number(problem["b"][i]) for i, w in zip(ids, dual)), F(0))
            residual = [number(q)-sum((w*number(problem["a"][i*n+k]) for i, w in zip(ids, dual)), F(0))
                        for k, q in enumerate(record["q"])]
            need(number(backend["bound"]) >= rhs + sum(map(abs, residual), F(0)),
                 "ORIGINAL_PHYSICAL_NATIVE_BOUND")
            # Only the legacy reader view gains zero stable-box multipliers; raw evidence stays immutable.
            adapted[index] = copy.deepcopy(record)
            adapted[index]["raw"]["backend"]["dual"] = (
                backend["dual"][:initial] + [0.]*(2*n) + backend["dual"][initial:])
        return adapted

    def physical_event(self, event, result, directory):
        """Accumulate strict physical uppers; publication still requires the old full-P audit."""
        need(result.get("physical_refinement_requested") is True and result["ready"] is True and
             result["failed"] is False, "NO_UNREQUESTED_OR_FAILED_PHYSICAL_REFINEMENT")
        kind = event["record"]
        need(self.physical_end is None, "NO_RECORD_AFTER_PHYSICAL_REFINEMENT_END")
        if kind == "physical_refinement_begin":
            need(self.physical_verifier is None, "UNIQUE_PHYSICAL_REFINEMENT_BEGIN")
            with source_archive.open_binary(directory / "input.json") as stream:
                data = json.loads(stream.read().decode())
            histories = [[dict(time=t, value=v, epsilon=e) for t, v, e in
                          zip(h["times"], h["values"], h["errors"])] for h in self.histories]
            self.physical_verifier = physical_math.PhysicalPointVerifier(data, histories, event)
        else:
            need(self.physical_verifier is not None, "PHYSICAL_BEGIN_BEFORE_BIN_OR_END")
            if kind == "physical_bin":
                self.physical_verifier.add(event)
            else:
                need(kind == "physical_refinement_end" and event["schema"] == "physical_forecast_v1" and
                     number(event["origin"]) == number(result["origin"]) and
                     type(event["observation_sequence"]) is int and event["observation_sequence"] == self.tick,
                     "PHYSICAL_REFINEMENT_END_IDENTITY")
                self.physical_end = event

    def physical_publication(self, data, result):
        """Bind the streamed proof to its unique result and generate actual consumer q once."""
        need(self.physical_verifier is not None and self.physical_end is not None and
             physical_math._same_typed(self.physical_verifier.data, data), "COMPLETE_PHYSICAL_REFINEMENT_PROOF")
        block = result["physical_refinement"]
        end = {key: value for key, value in self.physical_end.items()
               if key not in ("record", "tick", "episode", "frame_id", "axis_generation")}
        need(physical_math._same_typed(end, block), "PHYSICAL_RESULT_AND_END_BINDING")
        points, strip, summary = self.physical_verifier.finish()
        need(physical_math._same_typed(block["point_bounds"], points) and
             physical_math._same_typed(block["strip_mean_pva"], strip) and
             physical_math._same_typed(block["summary"], summary), "DERIVED_PHYSICAL_POINTS_MEAN_AND_SUMMARY")
        world = block["world_mean_pva"]
        intervals = physical_math.verify_world_cells(points, strip,
            [self.predictions[j]["physical_jerk_cap"] for j in range(6)], data["origin"], world,
            self.anchor, block["world_publication"]["cells"], block["coordinate_rounding"])
        world_data = copy.deepcopy(data)
        for axis, mean in zip(world_data["reference_axes"], world):
            axis["curve"] = dict(kind="current_state_taylor", reference=data["origin"], mean_pva=mean)
        snapshot = position_math.physical.snapshot(world_data, intervals)
        # These are the actual values later sealed in the receipt and consumed by C++.
        # The orientation proof must check these very qhat, without regenerating them.
        nodes = forecast_nodes(world, snapshot["cells"])
        from physical_orientation_reference import refine_orientation
        cells, orientation_bounds, diagnostics = refine_orientation(snapshot["cells"], world, nodes)
        snapshot["cells"] = cells
        for k, node in enumerate(nodes):
            adjacent = cells[max(0, k-1):min(200, k+1)]
            node["balls"] = [max(c["balls"][j] for c in adjacent) for j in range(4)]
        motion = coverage_motion(cells, world, data["origin"], orientation_bounds)
        _, residual = world_intervals([], strip, world, self.anchor, data["origin"])
        detail = dict(schema="physical_forecast_v1", verified=True, summary=summary,
                      orientation=diagnostics, original_full_P_and_four_groups_verified=True)
        self.counts.update(physical_bins=summary["bins"], physical_upper_certificates=summary["queries"],
                           physical_continuous_cells=200, actual_orientation_nodes=201)
        return world, snapshot, nodes, motion, residual, detail

    def publication(self, directory, result):
        with source_archive.open_binary(directory / "input.json") as stream:
            data = json.loads(stream.read().decode())
        need(data["origin"] == result["origin"] and data["observation_sequence"] == self.tick and
             data["anchor"] == self.anchor and data["source_registered"] is False and
             len(data["axes"]) == len(data["reference_axes"]) == 6 and len(self.predictions) == 6,
             "COMPLETE_CURRENT_INPUT_IDENTITY")
        models, mapping = [], {"owners": []}
        for axis, a in enumerate(data["axes"]):
            need(a["axis"] == axis and a["generation"] == self.generations[axis] and
                 a["observed"] == self.histories[axis]["times"][-1] == data["origin"] and
                 a["expected_samples"] == len(self.histories[axis]["times"]) and
                 data["reference_axes"][axis] == self.predictions[axis], "CURRENT_INPUT_AXIS_BINDING")
            expected = []
            for leaf in self.predictions[axis]["retained"]:
                key = axis, self.generations[axis], leaf["id"]
                model = {k: v for k, v in self.current[key].items() if k not in ("record", "episode", "frame_id", "tick", "axis_generation")}
                model.update(id=len(models), key=[0, *key], interval=leaf["interval"])
                expected.append(model)
                models.append(model)
            need(a["models"] == expected, "FULL_CURRENT_P_INPUT_BINDING")
            count = min((1, 1, 3, 1, 3, 3)[axis], len(expected))
            for local in range(count):
                selected = expected[local::count]
                mapping["owners"].append(dict(axis=axis, owner=local, count=count,
                    model_ids=[m["id"] for m in selected], original_leaf_ids=[m["key"][3] for m in selected]))
        self.inputs.append(fingerprint(directory / "input.json"))
        for index, assignment in enumerate(mapping["owners"]):
            path = directory / f"owner_{index}.cpj"
            part, error = load_publication_journal(path)
            need(error is None and len(part) == 2 and part[0]["record"] == "owner_begin" and
                 part[1]["record"] == "owner_ready", "COMPLETE_CURRENT_OWNER_PREPARATION")
            begin, ready = part
            need(begin["index"] == ready["index"] == index and begin["axis"] == ready["axis"] == assignment["axis"] and
                 begin["owner"] == assignment["owner"] and begin["count"] == assignment["count"] and
                 begin["ids"] == ready["ids"] == assignment["model_ids"] and
                 ready["source_gate_pass"] is False and ready["adoptable"] is False, "CURRENT_OWNER_IDENTITY")
            self.inputs.append(fingerprint(path))
        leaves, reports = [], []
        for axis in range(6):
            path = directory / f"axis_{axis}.cpj"
            part, error = load_publication_journal(path)
            need(error is None, "COMPLETE_CURRENT_AXIS_JOURNAL")
            part = self.publication_records(data["axes"][axis]["models"], part)
            report = position_math.axis_audit(data, mapping, axis, part)
            need(report["complete"] and report["verified_groups"] == 4, "STRICT_CURRENT_GLOBAL_NUMERICAL_GATE")
            leaves.extend(report["leaves"])
            reports.append(report)
            self.inputs.append(fingerprint(path))
        expected_errors = current_velocity_errors(data, leaves, self.predictions)
        position_math.check_snapshot(data, leaves, result["publication"], expected_errors=expected_errors)
        strip = [p["curve"]["mean_pva"] for p in data["reference_axes"]]
        need(result["strip_mean_pva"] == strip and result["current_mean_frame"] == "NED", "CURRENT_WORLD_REFERENCE_IDENTITY")
        world = result["current_mean_pva"]
        intervals, residual = world_intervals(result["publication"]["cells"], strip, world, self.anchor, data["origin"])
        world_data = copy.deepcopy(data)
        for a, mean in zip(world_data["reference_axes"], world):
            a["curve"]["mean_pva"] = mean
        snapshot = position_math.physical.snapshot(world_data, intervals)
        motion = coverage_motion(snapshot["cells"], world, data["origin"])
        self.counts.update(global_groups=sum(r["verified_groups"] for r in reports),
                           global_coefficients=sum(r["coefficients"] for r in reports),
                           global_endpoint_certificates=4*len(models), continuous_cells=200)
        self.counts["publications"] += 1
        refinement = None
        if result.get("physical_refinement_requested", False):
            world, snapshot, nodes, motion, residual, refinement = self.physical_publication(data, result)
        else:
            need(self.physical_verifier is None and self.physical_end is None and "physical_refinement" not in result,
                 "NO_UNREQUESTED_PHYSICAL_REFINEMENT_RESULT")
            nodes = forecast_nodes(world, snapshot["cells"])
        return dict(schema="observed_static_source_receipt_v1", validated=True, deterministic_source_verified=True,
                    verified=True, reason="VERIFIED_DYNAMIC_SOURCE", purpose="test_only_observed_static_exact_odometry",
                    epoch=self.runtime_epoch, source_episode_index=0, sequence=self.tick,
                    observation_time_s=self.last_visible, origin_s=data["origin"], axis_generation=self.generations.copy(),
                    world_mean_pva=world, cells=snapshot["cells"], forecast=nodes,
                    physical_refinement=refinement,
                    coordinate_rounding_exact=residual, **motion,
                    original_ideal_inside_cells=result["publication"]["ideal_inside_cells"],
                    original_longest_ideal_run_s=result["publication"]["longest_ideal_run_s"],
                    inputs=self.inputs.copy(), proof_prefix_sha256=self.prefix_digest.hexdigest(), counts=dict(self.counts),
                    source_gate_pass=False, qualified_adoption=False, runtime_qualified=False, full_offline_goal_pass=False,
                    known_synthetic=False, GT_read=False, real_odometry_qualified=False)

    def verify_frame(self, frame_directory, live_record=None):
        """Read one immutable, complete causal frame; only full publications get a receipt."""
        directory = Path(frame_directory).resolve()
        physical_input = directory.parent.parent / "method_3_scene_0_contact_input.json"
        epoch = json.loads(physical_input.read_text())["epoch"]
        need(type(epoch) is int and 0 < epoch < 2**64 and
             (self.runtime_epoch is None or self.runtime_epoch == epoch), "EXACT_RUNTIME_EPOCH_MAPPING")
        if self.runtime_epoch is None:
            self.runtime_epoch = epoch
        if self.tick == -1:
            self.inputs.extend(source_archive.archive_metadata(directory / "source.cpj"))
            self.inputs.append(fingerprint(physical_input))
        result = json.loads((directory / "result.json").read_text())
        self.verified = None
        self.current, self.queries, self.predictions = {}, {}, {}
        self.physical_verifier = self.physical_end = None
        self.inputs.append(fingerprint(directory / "result.json"))
        identity = fingerprint(directory / "source.cpj")
        self.inputs.append(identity)
        self.prefix_digest.update(json.dumps(identity, sort_keys=True).encode())
        ended = False
        try:
            for index, event in enumerate(records(directory / "source.cpj")):
                kind = event["record"]
                need(not ended, "NO_RECORD_AFTER_SOURCE_END")
                if index == 0:
                    need(kind == "observation", "RAW_OBSERVATION_BEFORE_SOURCE")
                    self.observation(event, result, live_record)
                    continue
                need(event["tick"] == self.tick, "SAME_FRAME_SOURCE_EVENT")
                if kind == "source_frame_end":
                    need(event["ready"] == result["ready"] and event["failed"] == result["failed"] and
                         event["reason"] == result["reason"] and event["source_registered"] is False and event["H_s"] == 0,
                         "COMPLETE_SOURCE_END_BINDING")
                    need(type(event.get("physical_refinement_requested", False)) is bool and
                         type(result.get("physical_refinement_requested", False)) is bool and
                         event.get("physical_refinement_requested", False) == result.get("physical_refinement_requested", False),
                         "PHYSICAL_REFINEMENT_REQUEST_BINDING")
                    ended = True
                else:
                    need(event["episode"] == 0 and event["frame_id"] == self.tick, "SAME_EPISODE_SOURCE_EVENT")
                    if kind in ("physical_refinement_begin", "physical_bin", "physical_refinement_end"):
                        self.physical_event(event, result, directory)
                    else:
                        need(self.physical_verifier is None, "ORIGINAL_SOURCE_BEFORE_PHYSICAL_REFINEMENT")
                        self.event(event, result["origin"])
            need(ended and result["failed"] is False, "COMPLETE_NONFAILED_SOURCE_FRAME")
            need(all(not c["pending_rhs"] for c in self.contexts.values()), "NO_PENDING_UNPROVEN_RHS")
            if not result["ready"]:
                need(not self.predictions and not self.current, "NO_PARTIAL_PUBLICATION_AS_WARMUP")
                need(self.physical_verifier is None and "physical_refinement" not in result,
                     "NO_PARTIAL_PHYSICAL_REFINEMENT_AS_WARMUP")
                return None
            receipt = self.publication(directory, result)
            receipt["verifier"] = fingerprint(Path(__file__))
            receipt["artifact_sha256"] = hashlib.sha256(json.dumps(receipt, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()
            self.verified = result, receipt
            return self.issue_receipt(result)
        except (AssertionError, KeyError, TypeError, ValueError, IndexError, OSError) as error:
            raise ProofRejected(f"tick={result.get('tick')} record={locals().get('kind', 'read')} axis={locals().get('event', {}).get('axis')} {type(error).__name__}: {error}") from error

    def issue_receipt(self, result):
        need(self.verified is not None and result == self.verified[0], "NO_VERIFIED_DYNAMIC_PREFIX")
        return copy.deepcopy(self.verified[1])


def identify(receipt):
    receipt.pop("artifact_sha256", None)
    receipt["artifact_sha256"] = hashlib.sha256(json.dumps(receipt, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()
    return receipt


def seal_receipt(path, receipt, run_root=None, evidence_root=None):
    from storage_budget import budget_for_case, MAX_RECORD_BYTES
    encoded = (json.dumps(receipt, indent=2, allow_nan=False) + "\n").encode()
    need(len(encoded) <= MAX_RECORD_BYTES, "RECEIPT_EXCEEDS_RESERVED_RECORD")
    budget_for_case(path.parent.parent.parent, run_root=run_root, evidence_root=evidence_root).check(
        next_bytes=len(encoded), inflight_bytes=MAX_RECORD_BYTES)
    with path.open("xb") as output:
        output.write(encoded)
        output.flush()
        os.fsync(output.fileno())
    descriptor = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)
class ReceiptSession:
    """A process-local proof state; failures latch, restarts replay original evidence."""
    def __init__(self, run_root=None, evidence_root=None):
        self.run_root, self.evidence_root = run_root, evidence_root
        self.verifier = None
        self.attempt = None
        self.failed = None
        self.harness_prefix = hashlib.sha256().hexdigest()
        self.immutable = {}

    def request(self, request):
        frame, output = Path(request["frame_directory"]).resolve(), Path(request["output"]).resolve()
        attempt = frame.parent.parent
        need(output.parent == frame and not output.exists(), "NEW_RECEIPT_IN_CURRENT_FRAME_REQUIRED")
        epoch = request.get("runtime_epoch")
        tick = json.loads((frame / "result.json").read_text())["tick"]
        started = time.monotonic()
        try:
            need(self.failed is None, "PROOF_SESSION_LATCHED: " + str(self.failed))
            if self.verifier is None:
                self.verifier, self.attempt = SourceVerifier(epoch), attempt
            need(self.attempt == attempt and (epoch is None or epoch == self.verifier.runtime_epoch or self.verifier.tick == -1), "UNCHANGED_PROOF_SESSION_IDENTITY")
            verifier = self.verifier
            archive_started = time.monotonic()
            archive_inputs = source_archive.prepare_runtime_prefix(attempt, tick, self.run_root, self.evidence_root)
            archive_elapsed = time.monotonic() - archive_started
            need(type(tick) is int and tick > verifier.tick and frame.name == f"frame_{tick}", "NO_REPLAYED_OR_STALE_FRAME_REQUEST")
            for path, old in self.immutable.items():
                stat = Path(path).stat()
                need((stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns) == old, "VERIFIED_EVIDENCE_CHANGED: " + path)
            digest, prefix_bytes, receipt = hashlib.sha256(), 0, None
            with (attempt / "source_frames.jsonl").open("rb") as live:
                for index in range(tick + 1):
                    line = live.readline()
                    need(bool(line) and line.endswith(b"\n"), "COMPLETE_ACTUAL_HARNESS_PREFIX")
                    digest.update(line)
                    prefix_bytes += len(line)
                    if index == verifier.tick:
                        need(digest.hexdigest() == self.harness_prefix, "VERIFIED_HARNESS_PREFIX_CHANGED")
                    if index > verifier.tick:
                        receipt = verifier.verify_frame(frame.parent / f"frame_{index}", json.loads(line))
            need(receipt is not None and receipt["sequence"] == tick, "NO_COMPLETE_DYNAMIC_PUBLICATION")
            self.harness_prefix = digest.hexdigest()
            receipt["actual_harness_prefix"] = dict(path=str(attempt / "source_frames.jsonl"),
                bytes=prefix_bytes, sha256=self.harness_prefix, records=tick+1)
            if archive_inputs:
                existing = {identity["path"] for identity in receipt["inputs"]}
                receipt["inputs"].extend(identity for identity in archive_inputs if identity["path"] not in existing)
                receipt["source_archive_profile"] = source_archive.RUNTIME_PROFILE
                receipt["source_archive_wallclock_s"] = archive_elapsed
            for identity in receipt["inputs"]:
                path = identity["path"]
                if path not in self.immutable:
                    stat = Path(path).stat()
                    self.immutable[path] = stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns
            receipt["verifier_dependencies"] = [fingerprint(path) for path in sorted({
                Path(module.__file__).resolve() for module in list(sys.modules.values()) if getattr(module, "__file__", None)
                and HERE in Path(module.__file__).resolve().parents and Path(module.__file__).is_file()}
                | {Path(source_archive.__file__).resolve()})]
        except (ProofRejected, OSError, ValueError, KeyError, TypeError, AssertionError) as error:
            self.failed = str(error)
            receipt = dict(schema="observed_static_source_receipt_v1", validated=False, verified=False,
                deterministic_source_verified=False, first_blocker=self.failed, reason=self.failed, sequence=tick,
                counts=dict(self.verifier.counts) if self.verifier else {}, source_gate_pass=False,
                qualified_adoption=False, runtime_qualified=False, full_offline_goal_pass=False)
        receipt["verification_wallclock_s"] = time.monotonic() - started
        identify(receipt)
        seal_receipt(output, receipt, self.run_root, self.evidence_root)
        return {k: v for k, v in receipt.items() if k in ("verified", "validated", "deterministic_source_verified",
                "first_blocker", "reason", "sequence", "counts", "verification_wallclock_s", "artifact_sha256")}


def read_request(connection):
    data = bytearray()
    while not data.endswith(b"\n"):
        block = connection.recv(4096)
        need(bool(block), "INCOMPLETE_PROOF_SOCKET_MESSAGE")
        data.extend(block)
        need(len(data) <= 16384, "PROOF_SOCKET_MESSAGE_TOO_LARGE")
    return json.loads(data)


def serve(path, run_root=None, evidence_root=None):
    need(not path.exists(), "PROOF_SOCKET_ALREADY_EXISTS")
    session, stopping = ReceiptSession(run_root, evidence_root), [False]
    previous = signal.signal(signal.SIGTERM, lambda *_: stopping.__setitem__(0, True))
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
            server.bind(str(path))
            os.chmod(path, 0o600)
            server.listen(1)
            server.settimeout(1.)
            print(json.dumps(dict(ready=True, socket=str(path), pid=os.getpid())), flush=True)
            while not stopping[0]:
                try:
                    connection, _ = server.accept()
                except socket.timeout:
                    continue
                with connection:
                    try:
                        connection.settimeout(10.)
                        request = read_request(connection)
                        connection.settimeout(None)
                        report = session.request(request)
                    except Exception as error:
                        session.failed = f"{type(error).__name__}: {error}"
                        report = dict(verified=False, deterministic_source_verified=False, reason=session.failed)
                    connection.sendall((json.dumps(report) + "\n").encode())
                    print(json.dumps(report), flush=True)
        return 0
    finally:
        signal.signal(signal.SIGTERM, previous)
        if path.exists():
            path.unlink()  # Only this process's IPC socket, never a retained proof artifact.


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--serve", type=Path)
    parser.add_argument("--frame-directory", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--runtime-epoch", type=int)
    parser.add_argument("--run-root", type=Path)
    parser.add_argument("--evidence-root", type=Path)
    args = parser.parse_args()
    if args.serve:
        need(args.frame_directory is None and args.output is None, "SERVER_OR_FRAME_MODE")
        return serve(args.serve, args.run_root, args.evidence_root)
    need(args.frame_directory is not None and args.output is not None, "FRAME_AND_OUTPUT_REQUIRED")
    request = dict(frame_directory=str(args.frame_directory.resolve()), output=str(args.output.resolve()), runtime_epoch=args.runtime_epoch)
    address = os.environ.get("CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET")
    if address:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
            connection.connect(address)
            connection.sendall((json.dumps(request) + "\n").encode())
            report = read_request(connection)
    else:
        report = ReceiptSession(args.run_root, args.evidence_root).request(request)
    print(json.dumps(report), flush=True)
    return 0 if report.get("deterministic_source_verified") is True else 2


if __name__ == "__main__":
    sys.exit(main())
