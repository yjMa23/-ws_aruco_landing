"""Causal row identities and physical Taylor coefficients for the frozen probe.

No solver, GT, future observation, source registration or executed-state update.
"""
from fractions import Fraction as F
import math
import mpmath as mp
import numpy as np

mp.mp.dps = 80
mp.iv.dps = 80


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value):
    require(type(value) in (int, float) and math.isfinite(value), "finite number required")
    return F(value)


def bounds(lo, hi=None):
    """Smallest enclosing binary64 endpoints for exact rational endpoints."""
    hi = lo if hi is None else hi
    require(lo <= hi, "reversed exact interval")
    a, b = float(lo), float(hi)
    require(math.isfinite(a) and math.isfinite(b), "interval overflow")
    if F(a) > lo:
        a = math.nextafter(a, -math.inf)
    if F(b) < hi:
        b = math.nextafter(b, math.inf)
    return [a, b]


def iv(value):
    q = F(value)
    return mp.iv.mpf(q.numerator) / mp.iv.mpf(q.denominator)


def mp_fraction(value):
    sign, mantissa, exponent, _ = value
    return F(-mantissa if sign else mantissa) * (F(2) ** exponent)


def outward(value):
    return bounds(mp_fraction(value._mpi_[0]), mp_fraction(value._mpi_[1]))


def validate_spec(spec, current):
    t = number(current)
    for key in ["first", "reference", "offset", "frequency", "radius", "amplitude", "product_factor"]:
        number(spec[key])
    require(type(spec["harmonic"]) is bool, "harmonic flag required")
    require(len(spec["scale"]) == (7 if spec["harmonic"] else 2)
            and all(number(x) > 0 for x in spec["scale"]), "invalid scale")
    require(F(spec["first"]) <= t <= F(spec["first"]) + 30 + F(1e-9), "current clock outside original history")
    require(0 <= spec["frequency"] <= 3 and spec["radius"] >= 0 and spec["amplitude"] >= 0,
            "invalid physical parameters")
    if not spec["harmonic"]:
        require(spec["frequency"] == spec["radius"] == spec["amplitude"] == 0, "nonaffine affine spec")
    return t - F(spec["reference"])


def derivative_jet(spec, current):
    """Nine derivatives of the original lifted model, including fixed scale."""
    offset = validate_spec(spec, current)
    n = len(spec["scale"])
    s, w = iv(offset), iv(spec["frequency"])
    sn, cs = mp.iv.sin(w*s), mp.iv.cos(w*s)
    sine, cosine = [sn, cs, -sn, -cs], [cs, -sn, -cs, sn]
    jet = []
    for m in range(9):
        row = [iv(0) for _ in range(n)]
        if m == 0:
            row[0], row[1] = iv(1), s
        elif m == 1:
            row[1] = iv(1)
        if spec["harmonic"]:
            row[2] = w**m * sine[m % 4]
            row[3] = w**m * cosine[m % 4] - (iv(1) if m == 0 else iv(0))
            row[4] = s * w**m * cosine[m % 4]
            row[5] = -s * w**m * sine[m % 4]
            if m:
                row[4] += m * w**(m-1) * cosine[(m-1) % 4]
                row[5] -= m * w**(m-1) * sine[(m-1) % 4]
        jet.append([outward(value * iv(scale)) for value, scale in zip(row, spec["scale"])])
    return jet


def jet_padding(spec, current):
    """The original second-frequency-derivative remainder, extended to m<=8."""
    s = abs(validate_spec(spec, current))
    if not spec["harmonic"]:
        return [0.] * 9
    factor = F(spec["amplitude"]) * F(spec["radius"])**2 / 2
    result = []
    for m in range(9):
        term = F(3)**m * s*s
        if m:
            term += 2*m * F(3)**(m-1) * s
        if m >= 2:
            term += m*(m-1) * F(3)**(m-2)
        result.append(bounds(factor*term)[1])
    return result


def polynomials(spec, current, mean_pva, omega_max):
    """Positive directions and both signed additive polynomials, degree seven.

    The same quadratic reference supplies all derivatives. Negative direction
    controls are the exact negation of positive controls after the native map.
    """
    validate_spec(spec, current)
    require(len(mean_pva) == 3 and all(math.isfinite(float(number(x))) for x in mean_pva), "invalid reference")
    number(omega_max)
    require((spec["frequency"] <= omega_max <= 3) if spec["harmonic"] else omega_max == 0,
            "invalid leaf frequency maximum")
    jet, pads = derivative_jet(spec, current), jet_padding(spec, current)
    directions, additive, remainders = [], [], []
    for d in range(3):
        q = []
        for k in range(7):
            q.append([bounds(F(lo)/math.factorial(k), F(hi)/math.factorial(k)) for lo, hi in jet[d+k]])
        q.append([[0., 0.] for _ in spec["scale"]])
        directions.append(q)
        remainder = F(spec["amplitude"]) * F(omega_max)**(d+7) / math.factorial(7)
        remainder_upper = bounds(remainder)[1]
        remainders.append(remainder_upper)
        signed = []
        for sign in [1, -1]:
            a = [F(pads[d+k])/math.factorial(k) for k in range(7)] + [F(remainder_upper)]
            a[0] += sign * F(spec["offset"] if d == 0 else 0) + F(2e-10)
            for k in range(3-d):
                a[k] -= sign * F(mean_pva[d+k]) / math.factorial(k)
            signed.append([bounds(value) for value in a])
        additive.append(signed)
    return dict(jet=jet, pads=pads, directions=directions, additive=additive,
                remainder_coefficients=remainders)


class RowPool:
    """Keep original stable row identities; stale RHS never silently becomes current."""
    def __init__(self):
        self.contexts = {}
        self.rows_published = self.rows_refreshed = self.rhs_updates = 0

    @staticmethod
    def key(event):
        values = tuple(event[name] for name in ["episode", "axis", "axis_generation", "leaf"])
        require(all(type(x) is int and x >= 0 for x in values) and values[1] < 6, "invalid row identity")
        return values

    @staticmethod
    def signature(spec):
        return tuple(spec[name] for name in ["first", "reference", "offset", "frequency", "radius", "harmonic", "product_factor"]) + tuple(spec["scale"])

    def apply(self, event):
        if event.get("record") == "rhs_event":
            key = self.key(event)
            require(key in self.contexts, "RHS without original coordinate context")
            state = self.contexts[key]
            require(event["previous_revision"] == state["revision"] and event["rhs_revision"] == state["revision"] + 1,
                    "RHS version discontinuity")
            state["revision"] += 1
            self.rhs_updates += 1
            return
        if "row_pool" not in event:
            return
        key, spec = self.key(event), event["spec"]
        require(event["row_pool_incremental"] is True, "incremental row pool required")
        n, revision = len(spec["scale"]), event["rhs_revision"]
        require(n in (2, 7) and type(revision) is int and revision >= 0, "invalid coordinate/revision")
        state = self.contexts.setdefault(key, dict(signature=self.signature(spec), n=n, revision=0, rows={}))
        require(state["signature"] == self.signature(spec) and state["revision"] == revision, "coordinate or RHS version differs")
        seen = set()
        for row in event["row_pool"]:
            index = row["id"]
            require(type(index) is int and index >= 0 and index not in seen, "duplicate/invalid row id")
            seen.add(index)
            number(row["b"])
            if "a" in row:
                require(index not in state["rows"] and len(row["a"]) == n
                        and all(math.isfinite(float(number(x))) for x in row["a"]), "invalid first row")
                state["rows"][index] = dict(a=list(row["a"]), b=row["b"], revision=revision)
                self.rows_published += 1
            else:
                require(index in state["rows"], "refresh without original A")
                previous = state["rows"][index]
                require(previous["revision"] < revision and row["b"] <= previous["b"], "invalid RHS refresh")
                previous.update(b=row["b"], revision=revision)
                self.rows_refreshed += 1

    def selected(self, event, indices):
        key = self.key(event)
        require(key in self.contexts and len(indices) == len(set(indices)) and len(indices) <= 7, "missing context/duplicate rows")
        state = self.contexts[key]
        require(state["signature"] == self.signature(event["spec"]) and state["revision"] == event["rhs_revision"], "selected coordinate/version differs")
        result = dict(columns=state["n"], a=[], b=[])
        for index in indices:
            require(index in state["rows"], "selected row missing")
            row = state["rows"][index]
            require(row["revision"] == state["revision"], "selected stale RHS")
            result["a"].extend(row["a"])
            result["b"].append(row["b"])
        return result


def candidate_transform(problem):
    n, m = problem["columns"], len(problem["b"])
    if m != n:
        return [0.] * (m*n), "UNITBOX_SHAPE"
    matrix = np.array(problem["a"], dtype=float).reshape(m, n)
    if np.linalg.matrix_rank(matrix) != n:
        return [0.] * (m*n), "UNITBOX_RANK"
    try:
        transform = np.linalg.inv(matrix).T
    except np.linalg.LinAlgError:
        return [0.] * (m*n), "UNITBOX_INVERSE_FAILURE"
    if not np.all(np.isfinite(transform)):
        return [0.] * (m*n), "UNITBOX_NONFINITE_INVERSE"
    return transform.ravel().tolist(), "INVERSE_TRANSPOSE"
