"""Bounded read-only audit of the frozen moving support records."""
from dataclasses import dataclass
from fractions import Fraction
from decimal import Decimal, localcontext
import hashlib
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
ARCHIVE = Path("build/contact_dynamic_support_reference_zoh_20261202")
PAIR = Path("build/contact_dynamic_causal_pair_20261201")
BEGIN = float(Fraction("1.895"))
DEADLINE = 2.0
TARGET = Fraction("0.100")
SUBSTEPS = 32
FOOT_GATES = ("footprint_x_m", "footprint_y_m", "gap_m", "normal_mps", "tangent_mps")
GATES = ("contact_history", "total_normal_n", "attitude_trace_margin", "rate_radps",
         *(f"foot{j}.{name}" for j in range(4) for name in FOOT_GATES))


def down(x):
    return math.nextafter(x, -math.inf)


def up(x):
    return math.nextafter(x, math.inf)


@dataclass(frozen=True)
class I:
    lo: float
    hi: float = None

    def __post_init__(self):
        if self.hi is None:
            object.__setattr__(self, "hi", self.lo)
        if not (math.isfinite(self.lo) and math.isfinite(self.hi) and self.lo <= self.hi):
            raise ArithmeticError("INVALID_INTERVAL")

    def __add__(a, b):
        b = interval(b)
        return I(down(a.lo + b.lo), up(a.hi + b.hi))

    __radd__ = __add__

    def __neg__(a):
        return I(-a.hi, -a.lo)

    def __sub__(a, b):
        return a + -interval(b)

    def __rsub__(a, b):
        return interval(b) + -a

    def __mul__(a, b):
        b = interval(b)
        products = [x * y for x in (a.lo, a.hi) for y in (b.lo, b.hi)]
        return I(down(min(products)), up(max(products)))

    __rmul__ = __mul__

    def __truediv__(a, b):
        b = interval(b)
        if b.lo <= 0 <= b.hi:
            raise ArithmeticError("DIVISION_BY_ZERO_INTERVAL")
        return a * I(down(1 / b.hi), up(1 / b.lo))

    def __abs__(a):
        return I(max(0, a.lo, -a.hi), max(abs(a.lo), abs(a.hi)))

    def square(a):
        b = abs(a)
        return I(max(0, down(b.lo * b.lo)), up(b.hi * b.hi))

    def sqrt(a):
        return I(max(0, down(math.sqrt(max(0, a.lo)))), up(math.sqrt(a.hi)))

    def bounds(a):
        return [a.lo, a.hi]


def interval(x):
    return x if isinstance(x, I) else I(x)


def trig(x, cosine=False):
    # All frozen angles lie in (-1.25, 1.25).
    # The next Taylor term bounds the remainder there.
    if abs(x).hi > 1.25:
        raise ArithmeticError("TRIG_DOMAIN")

    def endpoint(v):
        v = I(v)
        term = I(1) if cosine else v
        total = term
        for k in range(1, 11):
            n = 2 * k + (not cosine)
            term = -term * v.square() / (n * (n - 1))
            total += term
        n += 2
        tail = abs(term * v.square() / (n * (n - 1))).hi
        return total + I(-tail, tail)

    a, b = endpoint(x.lo), endpoint(x.hi)
    high = 1 if cosine and x.lo <= 0 <= x.hi else max(a.hi, b.hi)
    return I(min(a.lo, b.lo), high)


def cross(a, b):
    return [a[(j + 1) % 3] * b[(j + 2) % 3] -
            a[(j + 2) % 3] * b[(j + 1) % 3] for j in range(3)]


def add(a, b):
    return [x + y for x, y in zip(a, b)]


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def mul(a, b):
    return [x * b for x in a]


def norm2(a):
    return sum(interval(x).square() for x in a)


def rotate(q, x):
    # Eigen's polynomial quaternion-vector product.
    twice = mul(cross(q[1:], x), 2)
    return add(x, add(mul(twice, q[0]), cross(q[1:], twice)))


class ContactSwitch(ArithmeticError):
    def __init__(self, foot, gap, footprint):
        super().__init__(f"FOOT{foot}_GAP_OR_FOOTPRINT_SWITCH")
        self.bounds = dict(gap_m=gap.bounds(), footprint_margin_m=[v.bounds() for v in footprint])


class FrozenEquations:
    def __init__(self, config):
        self.model = config["model"]
        self.scene = config["scene"]
        self.arm = [sub(list(map(I, f)), self.model["r_bg_body_m"])
                    for f in self.model["support_points_body_m"]]

    def deck(self, t):
        a, w, p = self.scene["heave"]
        b, f, r = self.scene["roll"]
        h, roll = t * w + p, t * f + r
        phi = trig(roll) * b
        return ([0, 0, trig(h) * a], [0, 0, trig(h, True) * I(a) * w],
                [trig(roll, True) * I(b) * f, I(0), I(0)],
                trig(phi), trig(phi, True))

    def evaluate(self, x, u, deck):
        p, v, q, omega = x[:3], x[3:6], x[6:10], x[10:]
        dp, dv, dw, s, c = deck
        m = self.model
        k, damping, mu, eps, tau = self.scene["contact"]
        mass = m["mass_kg"]
        inertia = [row[j] for j, row in enumerate(m["inertia_com_body_kgm2"])]
        hx, hy = m["deck_half_length_x_m"], m["deck_half_width_y_m"]
        # Frozen RK stages normalize rotation, while qdot uses the raw state.
        q_norm = norm2(q).sqrt()
        if q_norm.lo <= 1e-12:
            raise ArithmeticError("QUATERNION_NORM_DOMAIN")
        unit_q = [component / q_norm for component in q]
        qc = [unit_q[0]] + [-i for i in unit_q[1:]]

        def to_deck(a):
            x_, y, z = a
            return [x_, -c*y - s*z, s*y - c*z]

        def to_world(a):
            x_, y, z = a
            return [x_, -c*y + s*z, -s*y - c*z]

        torque = [I(0)] * 3
        force = sub([I(0), I(0), I(mass) * m["gravity_mps2"]],
                    mul(rotate(unit_q, [0, 0, 1]), u[0]))
        gates = {"contact_history": I(1)}
        load = I(0)
        branches = []
        for j, arm in enumerate(self.arm):
            rho = to_deck(sub(add(p, rotate(unit_q, arm)), dp))
            rel = sub(to_deck(sub(add(v, rotate(unit_q, cross(omega, arm))), dv)),
                      cross(dw, [rho[0], rho[1], I(0)]))
            margins = [hx - abs(rho[0]), hy - abs(rho[1]), .002 - abs(rho[2]),
                       .01 - abs(rel[2]), .02 - norm2(rel[:2]).sqrt()]
            gates.update({f"foot{j}.{name}": value for name, value in
                          zip(FOOT_GATES, margins)})
            if rho[2].lo > 0 or any(i.hi < 0 for i in margins[:2]):
                fn = I(0)
                branches.append("separated")
            elif rho[2].hi < 0 and all(i.lo > 0 for i in margins[:2]):
                raw = -k * rho[2] - damping * rel[2]
                fn = I(max(0., raw.lo), max(0., raw.hi))
                branches.append("positive" if raw.lo > 0 else
                                "unloaded" if raw.hi < 0 else "max_hull")
            else:
                raise ContactSwitch(j, rho[2], margins[:2])
            denom = (norm2(rel[:2]) + I(eps).square()).sqrt()
            f = to_world([-mu * fn * rel[0] / denom, -mu * fn * rel[1] / denom, fn])
            load += fn
            force = add(force, f)
            torque = add(torque, cross(arm, rotate(qc, f)))

        gates["total_normal_n"] = load - .02
        # For the original rotation log, norm is the principal rotation angle.
        axes = [[int(j == k) for j in range(3)] for k in range(3)]
        trace = sum(to_deck(rotate(unit_q, axis))[j] * sign
                    for j, (axis, sign) in enumerate(zip(axes, (1, -1, -1))))
        if trace.lo <= 0:
            raise ArithmeticError("ATTITUDE_LOG_DOMAIN")
        gates["attitude_trace_margin"] = trace - (1 + 2 * trig(I(.10), True))
        gates["rate_radps"] = .20 - norm2(sub(to_deck(rotate(unit_q, omega)), dw)).sqrt()
        qdot = [-sum(a*b for a, b in zip(q[1:], omega))]
        qdot.extend(add(mul(omega, q[0]), cross(q[1:], omega)))
        gyro = cross(omega, [a*b for a, b in zip(inertia, omega)])
        odot = [(u_ - w_) / I(tau) + g / moment
                for u_, w_, g, moment in zip(u[1:], omega, sub(torque, gyro), inertia)]
        return v + [f / mass for f in force] + mul(qdot, .5) + odot, gates, branches


def decide(margin, strict=False):
    if margin.lo > 0 or (not strict and margin.lo == 0):
        return "PASS"
    if margin.hi < 0 or (strict and margin.hi == 0):
        return "FAIL"
    return "UNKNOWN"


def propagate(error, duration, defect):
    box = error
    for _ in range(12):
        residual = defect(box)
        image = add(error, mul(residual, I(0, duration.hi)))
        if all(b.lo < y.lo and y.hi < b.hi for b, y in zip(box, image)):
            return image, add(error, mul(residual, duration))
        box = [I(min(y.lo, e.lo), max(y.hi, e.hi)) for y, e in zip(image, error)]
        box = [b + I(-1, 1) * ((I(b.hi) - b.lo) * .125 + 1e-14) for b in box]
    raise ArithmeticError("PICARD_INCLUSION_FAILED")


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def validate_steps(rows, start, identities):
    require(len(rows) == len(identities), "COVERAGE_COUNT")
    for row, ident in zip(rows, identities):
        require(row["start_epoch_s"] == start < row["end_epoch_s"], "COVERAGE_CLOCK")
        require(row["identity"] == ident, "HOLD_IDENTITY")
        start = row["end_epoch_s"]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rows(path):
    return list(enumerate(map(json.loads, path.read_bytes().splitlines()), 1))


def read(path):
    return json.loads(path.read_bytes())


def verify_inputs():
    manifest = read(HERE / "inputs.json")
    for entry in manifest["files"]:
        p = ROOT / entry["path"]
        require(p.is_file(), f"MISSING {p}")
        require(sha(p) == entry["sha256"], f"SHA256 {p}")
    return manifest


def injected():
    raw = rows(ROOT / ARCHIVE / "actual.jsonl")
    cfg = read(ROOT / ARCHIVE / "run.input.json")
    first, end = raw[0][1], raw[-1][1]
    require(first["kind"] == "START" and end["kind"] == "END" and
            first["physical_first_contact"] == "NOT_APPLICABLE", "INJECTION_EVENT")
    regfile = ROOT / ARCHIVE / "preregistration.json"
    reg = read(regfile)
    started, finished = (read(ROOT / ARCHIVE / f"run.{name}.json")
                         for name in ("started", "finished"))
    require(reg["input"] == cfg and reg["input_sha256"] == sha(ROOT / ARCHIVE / "run.input.json")
            and started["registration_sha256"] == sha(regfile)
            and started["start_utc"] == finished["start_utc"]
            and finished["raw_sha256"] == sha(ROOT / ARCHIVE / "actual.jsonl")
            and started["run_number"] == reg["plant_runs"] == 1
            and finished["returncode"] == 0 and cfg["scene"]["seed"] == 0
            and cfg["scene"]["id"] == "analytic_heave_roll", "REGISTERED_SCOPE")
    refpath = ROOT / "build/contact_dynamic_support_moving_reference_20261202/points.json"
    with refpath.open() as source:
        require(next(source).strip() == "[", "REFERENCE_ARRAY")
        first_ref = []
        for txt in source:
            first_ref.append(txt)
            if txt.rstrip() == "  },":
                break
    ref = json.loads("".join(first_ref).rstrip().removesuffix(","))
    initial = cfg["state"]
    require(ref["time_abs_s"] == cfg["start"] and ref["original_quiet"] is True and
            all(initial[k] == ref[field] for k, field in
                zip(("p", "v", "q", "omega"), ("com_ned_m", "velocity_ned_mps",
                                               "quaternion_wxyz", "omega_body_radps"))),
            "REFERENCE_INITIAL_STATE")
    state = first["state"]
    require(state == {"contacted": True, "packed": sum(
        (initial[k] for k in ("p", "v", "q", "omega")), [])}, "INJECTION_STATE")
    previous = cfg["previous"]
    source = (ROOT / previous["archive_file"]).read_bytes().splitlines(keepends=True)[previous["archive_line"] - 1]
    require(hashlib.sha256(source).hexdigest() == previous["archive_row_sha256"] and
            json.loads(source)["identity"] == previous["identity"] and
            json.loads(source)["u"] == previous["u"] == first["preset_previous"], "PRESET_IDENTITY")
    steps, adoptions, samples = [], [], []
    past, active, command = None, None, previous["u"]
    for line, r in raw[1:-2]:
        if r["kind"] == "ADOPT":
            tick = len(adoptions)
            now = float(Fraction("1001.8") + tick * Fraction(".05"))
            identity = dict(adopted_abs_s=now, created_abs_s=now, input_abs_s=now,
                            epoch=cfg["epoch"], source_epoch=cfg["epoch"],
                            sequence=36 + tick, source="LOCAL_ZOH")
            require(r["identity"] == identity and r["previous_identity"] == active and
                    r["state"] == state and r["old"] == command and r["absolute_s"] == now and
                    len(steps) == 10 * tick and all(math.isfinite(u) for u in r["u"]) and
                    len(r["u"]) == 4, "ADOPT_IDENTITY_CHAIN")
            past, command, active = command, r["u"], r["identity"]
            adoptions.append((line, r))
            if tick == 0:
                samples.append((line, "/metrics/quiet", r["epoch_s"], r["metrics"]["quiet"]))
            continue
        require(r["kind"] == "STEP" and r["accepted"] is True and not r["failure"] and
                r["first_contact"] is False and r["precontact_duration_s"] == 0 and
                r["before"] == state and r["next_or_trial"]["contacted"] is True and
                r["identity"] == active and r["u"] == command and r["old"] == past and
                r["start_abs_s"] == cfg["origin"] + r["start_epoch_s"] and
                r["end_abs_s"] == cfg["origin"] + r["end_epoch_s"] and
                abs(r["end_epoch_s"] - r["start_epoch_s"] - .005) < 1e-13,
                "ACCEPTED_STEP_CHAIN")
        state = r["next_or_trial"]
        require(len(state["packed"]) == 13 and all(map(math.isfinite, state["packed"])),
                "STATE_FINITE")
        for j, point in enumerate(r["internal"]):
            t, q = point["epoch_s"], point["quiet"]
            require(samples[-1][2] < t <= r["end_epoch_s"] and
                    (q is None or type(q) is bool), "SAMPLE_CLOCK")
            samples.append((line, f"/internal/{j}/quiet", t, q))
        require(samples[-1][2:] == (r["end_epoch_s"], r["metrics"]["quiet"]),
                "SAMPLE_ENDPOINT")
        steps.append((line, r))
    validate_steps([r for _, r in steps], first["epoch_s"],
                   [a["identity"] for _, a in adoptions for _ in range(10)])
    require(len(steps) == 40 and len(adoptions) == 4 and end["accepted"] == end["attempted"] == 40
            and end["adoptions"] == 4 and end["last_abs_s"] == cfg["deadline"] == 1002 and
            end["last_epoch_s"] == steps[-1][1]["end_epoch_s"] and end["failure"] == "",
            "FROZEN_SCOPE")
    require(len(samples) == 207 and all(p[-1] is True for p in samples), "SAMPLED_DENOMINATOR")
    return cfg, steps, adoptions, samples


def sampled_margins(cfg, steps, adoptions):
    """Recompute margins of stored metrics in independent decimal arithmetic."""
    def decimal(x):
        return Decimal.from_float(x) if isinstance(x, float) else Decimal(x)

    def length(v):
        return sum(decimal(x)**2 for x in v).sqrt()

    def gate_margins(r):
        m = r["metrics"]
        load = list(map(decimal, m["normal_n"]))
        require(len(load) == 4 and all(v >= 0 for v in load), "METRIC_VALIDITY")
        values = dict(contact_history=Decimal(1), total_normal_n=sum(load) - decimal(.02),
                      attitude_rad=decimal(.10) - length(m["attitude_rad"]),
                      rate_radps=decimal(.20) - length(m["rate_radps"]))
        for j, (p, v) in enumerate(zip(m["rho_m"], m["relative_mps"])):
            limits = [cfg["model"]["deck_half_length_x_m"], cfg["model"]["deck_half_width_y_m"],
                      .002, .01, .02]
            measures = [abs(decimal(x)) for x in [*p, v[2]]] + [length(v[:2])]
            values.update({f"foot{j}.{name}": decimal(limit) - measure for name, limit, measure
                           in zip(FOOT_GATES, limits, measures)})
        require(len(values) == len(GATES) and m["quiet"] is all(v >= 0 for v in values.values()),
                "METRIC_GATE_PARITY")
        return {key: str(value) for key, value in values.items()}

    with localcontext() as ctx:
        ctx.prec = 70
        result = [{"line": line, "pointer": "/metrics", "margin": gate_margins(r)}
                  for line, r in steps]
        for line, r in adoptions:
            result.extend({"line": line, "pointer": "/" + key,
                           "margin": gate_margins({"metrics": r[key]})}
                          for key in ("old_metrics", "metrics"))
        return result




def declared_boundary_point_checks(cfg, adoptions):
    rhs = FrozenEquations(cfg)
    result = []
    for line, r in adoptions:
        x = list(map(I, r["state"]["packed"]))
        deck = rhs.deck(I(r["epoch_s"]))
        for command, key in (("old", "old_metrics"), ("u", "metrics")):
            f, margins, branches = rhs.evaluate(x, r[command], deck)
            # Diagnostic parity on rounded stored states, with no role in the proof.
            misses = [max(0., bound.lo - v, v - bound.hi)
                      for bound, v in zip(f, r[key]["derivative"])]
            require(len(misses) == 13 and max(misses) < 1e-12, "BOUNDARY_RHS_PARITY")
            result.append(dict(line=line, command_pointer="/" + command,
                               metrics_pointer="/" + key, epoch_s=r["epoch_s"],
                               derivative=[v.bounds() for v in f],
                               logged_derivative=r[key]["derivative"],
                               max_logged_derivative_distance=max(misses),
                               margins={k: v.bounds() for k, v in margins.items()},
                               branches=branches, scope="ARCHIVED_POINT_ONLY"))
    return result


def applied_boundary_checks(cfg, steps, adoptions, segments, failure):
    rhs = FrozenEquations(cfg)
    result = []
    for j, (adopt_line, adoption) in enumerate(adoptions):
        index = 10 * j
        step_line, step = steps[index]
        t = step["start_epoch_s"]
        require(step["before"] == adoption["state"] and
                all(step[key] == adoption[key] for key in ("old", "u")),
                "APPLIED_BOUNDARY_IDENTITY")
        x = list(map(I, step["before"]["packed"]))
        deck = rhs.deck(I(t))
        entry = segments[index]["incoming_error"] if segments else None
        prior_failure = ({"line": failure["line"], "reason": failure["reason"],
                          "time_epoch_s": failure["time_epoch_s"]}
                         if failure and entry is None else None)
        for side, key in (("left", "old"), ("right", "u")):
            def evaluate(state):
                try:
                    derivative, margins, branches = rhs.evaluate(state, step[key], deck)
                except ArithmeticError as exc:
                    return dict(status="UNKNOWN", reason=str(exc),
                                branch_bounds=exc.bounds if isinstance(exc, ContactSwitch) else None)
                return dict(status="COVERED", derivative=[v.bounds() for v in derivative],
                            gates={name: dict(margin=v.bounds(), verdict=decide(v))
                                   for name, v in margins.items()}, branches=branches)

            point = evaluate(x)
            continuous_state = (evaluate(add(x, [I(*v) for v in entry])) if entry is not None
                                else dict(status="UNKNOWN",
                                          reason="NO_PROPAGATED_STATE" if segments else
                                          "PROPAGATION_NOT_RUN",
                                          blocking_segment=prior_failure))
            result.append(dict(adoption_line=adopt_line, step_line=step_line,
                               epoch_s=t, absolute_s=step["start_abs_s"], side=side,
                               state_pointer="/before/packed",
                               clock_pointer="/start_epoch_s",
                               command_pointer="/" + key, command=step[key],
                               preset_at_injection=j == 0 and side == "left",
                               recorded_state_point=point, continuous_state=continuous_state))
    return result


def pair_result(arm, raw=None):
    path = PAIR / f"{arm}.jsonl"
    if raw is None:
        raw = rows(ROOT / path)
    first, end = raw[0][1], raw[-1][1]
    require(first["kind"] == "START" and first["arm"] == arm and
            end["kind"] == "END" and end["reason"] == "ORIGINAL_DEADLINE" and
            end["time_abs_s"] == 1002 and end["landing_success"] is None, "PAIR_SCOPE")
    events, points, uses = [], [], []
    active, u, state, clock = (first["previous_identity"], first["previous"],
                               first["state"], first["time_abs_s"])
    for line, r in raw[1:-1]:
        if r["kind"] == "ADOPT":
            require(r["old_id"] == active and r["old"] == u and r["before"] == state and
                    r["time_abs_s"] == clock and
                    r["identity"] == f'{r["source"]}:{r["sequence"]}', "PAIR_ADOPT_IDENTITY")
            expected = state if state["contacted"] else dict(
                state, packed=state["packed"][:10] + r["u"][1:])
            require(r["state"] == expected, "PAIR_ADOPT_TWIST")
            active, u, state = r["identity"], r["u"], r["state"]
            uses.append(line)
        elif r["kind"] == "STEP":
            require(r["identity"] == active and r["u"] == u and r["before"] == state and
                    r["start_abs_s"] == clock < r["end_abs_s"] and not r["failure"],
                    "PAIR_STEP_CHAIN")
            state, clock = r["next_or_trial"], r["end_abs_s"]
            if r["event"] is not None:
                event = r["event"]
                require(r["event_provenance"] == "ORIGINAL_EVALUATOR_EVENT" and
                        r["before"]["contacted"] is event["left"]["contacted"] is False and
                        state["contacted"] is True and
                        r["start_abs_s"] <= event["time_abs_s"] <= clock and
                        type(event["foot"]) is int and 0 <= event["foot"] < 4,
                        "PAIR_EVENT_IDENTITY")
                events.append((line, event["time_abs_s"], event["foot"], active))
            for j, (t, q) in enumerate(r["quiet_points"]):
                require(len(events) == 1 and (points[-1][2] if points else events[0][1]) < t
                        <= clock and (q is None or type(q) is bool), "PAIR_SAMPLE_CLOCK")
                points.append((line, f"/quiet_points/{j}/1", t, q))
        else:
            raise ValueError("PAIR_RECORD_KIND")
    require(clock == end["time_abs_s"] and state == end["state"] and active == end["identity"] and
            len(events) == 1 and len(uses) == 20, "PAIR_COVERAGE")
    line, event, foot, command = events[0]
    bad = [Fraction.from_float(t) for _, _, t, q in points if q is False]
    require(len(bad) == len(points) == {"CENTER_RELATIVE": 294, "CONTACT_POINT": 286}[arm],
            "PAIR_DENOMINATOR")
    bounds = [Fraction.from_float(event), *bad, Fraction(1002)]
    upper = max(b - a for a, b in zip(bounds, bounds[1:]))
    return dict(arm=arm, raw=str(path), sha256=sha(ROOT / path), adoption_lines=uses,
                event=dict(line=line, foot=foot, time_abs_s=event, adopted_identity=command),
                end_line=raw[-1][0], observation_abs_s=[event, clock], sampled_pass=0,
                sampled_total=len(points), samples=points, max_violation_gap_s=up(float(upper)),
                continuous_100ms="EXCLUDED_IN_SEALED_RECORD" if upper < TARGET else "UNKNOWN",
                one_second_observation="INSUFFICIENT")


def segment_box(entry, a, b, t0, t1, start, end, rhs, command):
    duration = I(b) - a
    window = I(a, b)
    normalized_time = (window - t0) / (I(t1) - t0)
    delta = sub(end, start)
    slope = [i / (I(t1) - t0) for i in delta]
    reference = add(start, mul(delta, normalized_time))
    deck = rhs.deck(window)

    def defect(error):
        return sub(rhs.evaluate(add(reference, error), command, deck)[0], slope)

    tube, exit_error = propagate(entry, duration, defect)
    _, margins, branches = rhs.evaluate(add(reference, tube), command, deck)
    return exit_error, margins, branches


def continuous(cfg, steps, adoptions):
    rhs = FrozenEquations(cfg)
    # The runner injects the archived quaternion directly. Endpoint projections
    # belong to the numerical reference, and do not reset continuous error.
    error = [I(0)] * 13
    failure = None
    evidence = []
    for j, (line, record) in enumerate(steps):
        t0, t1 = (record[k] for k in ("start_epoch_s", "end_epoch_s"))
        start = list(map(I, record["before"]["packed"]))
        end = list(map(I, record["next_or_trial"]["packed"]))
        grid = sorted({t0, t1, *(t0 + (t1 - t0) * k / SUBSTEPS
                                  for k in range(1, SUBSTEPS)),
                       *([BEGIN] if t0 < BEGIN < t1 else [])})
        merged = {}
        sides = [set() for _ in range(4)]
        entry = [e.bounds() for e in error] if failure is None else None
        until = t0
        for a, b in zip(grid, grid[1:]):
            if failure:
                break
            try:
                error, margins, branches = segment_box(
                    error, a, b, t0, t1, start, end, rhs, record["u"])
            except ArithmeticError as exc:
                failure = dict(reason=str(exc), line=line, time_epoch_s=[a, b],
                               time_abs_s=[cfg["origin"] + a, cfg["origin"] + b],
                               incoming_error=[i.bounds() for i in error],
                               branch_bounds=exc.bounds if isinstance(exc, ContactSwitch) else None)
                break
            until = b
            for name, v in margins.items():
                prior = merged.get(name, v)
                merged[name] = I(min(prior.lo, v.lo), max(prior.hi, v.hi))
            for side, branch in zip(sides, branches):
                side.add(branch)
        evidence.append(dict(line=line, adoption_line=adoptions[j // 10][0],
                             time_abs_s=[record["start_abs_s"], record["end_abs_s"]],
                             time_epoch_s=[t0, t1], propagated_through_epoch_s=until if entry is not None else None,
                             incoming_error=entry,
                             outgoing_error=[e.bounds() for e in error] if until == t1 else None,
                             gate_bounds={name: dict(margin=v.bounds(), verdict=decide(v))
                                          for name, v in merged.items()},
                             full_segment_gates={
                                 name: dict(margin=merged[name].bounds(), verdict=decide(merged[name]))
                                 if until == t1 else
                                 dict(margin=[1, 1], verdict="PASS") if name == "contact_history" else
                                 dict(margin=None, verdict="UNKNOWN")
                                 for name in GATES},
                             coverage_complete=until == t1,
                             branches=[sorted(s) for s in sides]))
    return evidence, failure


def main():
    manifest = verify_inputs()
    cfg, steps, adoptions, samples = injected()
    table = [pair_result(arm) for arm in ("CENTER_RELATIVE", "CONTACT_POINT")]
    if sys.argv[1:] != ["--table-only"]:
        segments, failure = continuous(cfg, steps, adoptions)
    else:
        segments, failure = [], None
    sampled = sampled_margins(cfg, steps, adoptions)
    # Only complete, consecutive all-pass closed segments count as positive coverage.
    connected = longest = Fraction(0)
    violations = []
    for row in segments:
        a, b = map(Fraction.from_float, row["time_epoch_s"])
        a, b = max(a, Fraction("1.895")), min(b, Fraction(2))
        if b <= a:
            continue
        gates = row["gate_bounds"]
        if row["coverage_complete"] and gates and all(g["verdict"] == "PASS" for g in gates.values()):
            connected += b - a
            longest = max(longest, connected)
        else:
            connected = Fraction(0)
            if row["coverage_complete"] and any(g["verdict"] == "FAIL" for g in gates.values()):
                violations.extend((a, b))
    anchors = [Fraction("1.895"), *sorted(set(violations)), Fraction(2)]
    upper = max(b - a for a, b in zip(anchors, anchors[1:]))
    verdict = ("CERTIFIED" if longest >= TARGET else
               "EXCLUDED" if upper < TARGET else "UNKNOWN")
    table.append(dict(arm="INJECTED_LOCAL_ZOH", raw=str(ARCHIVE / "actual.jsonl"),
                      sha256=sha(ROOT / ARCHIVE / "actual.jsonl"),
                      event=dict(line=1, status="NOT_APPLICABLE"),
                      adoption_lines=[line for line, _ in adoptions],
                      end_line=47, observation_abs_s=[1001.8, 1002.0],
                      last_sample_epoch_s=samples[-1][2], sampled_pass=len(samples),
                      sampled_total=len(samples), samples=samples,
                      continuous_100ms=verdict, one_second_observation="INSUFFICIENT"))
    result = dict(schema_version=2, verified_inputs=len(manifest["files"]),
                  time_origin_abs_s=1000, audit_abs_s=[1001.895, 1002],
                  first_propagation_failure=failure, segments=segments, publication_rows=table,
                  sampled_metric_margins_decimal70=sampled,
                  declared_boundary_point_checks=declared_boundary_point_checks(cfg, adoptions),
                  applied_boundary_checks=applied_boundary_checks(
                      cfg, steps, adoptions, segments, failure),
                  hold_boundaries=[dict(line=line, declared_abs_s=r["absolute_s"],
                                        declared_epoch_s=r["epoch_s"],
                                        applied_step_epoch_s=steps[10*j][1]["start_epoch_s"],
                                        old_u=r["old"], adopted_u=r["u"])
                                   for j, (line, r) in enumerate(adoptions)],
                  uncovered_deadline_tail_epoch_s=[steps[-1][1]["end_epoch_s"], DEADLINE],
                  certified_longest_s=max(0., down(float(longest))), violation_gap_upper_s=up(float(upper)),
                  research_items="2/8", new_formal_experiments=0)
    print(json.dumps(result, sort_keys=True, allow_nan=False, indent=2))


if __name__ == "__main__":
    if sys.argv[1:] not in ([], ["--table-only"]):
        raise SystemExit("usage: check.py [--table-only]")
    main()
