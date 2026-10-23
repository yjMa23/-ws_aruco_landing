"""Independent formal-series and exact symbolic checks, without constructor imports."""
from fractions import Fraction as F
import math
import mpmath as mp

mp.mp.dps = 100
mp.iv.dps = 100


def require(condition, message):
    if not condition:
        raise ValueError(message)


def iv(value):
    value = F(value)
    return mp.iv.mpf(value.numerator) / mp.iv.mpf(value.denominator)


def endpoints(value):
    def exact(bits):
        sign, mantissa, exponent, _ = bits
        return F(-mantissa if sign else mantissa) * F(2)**exponent
    return exact(value._mpi_[0]), exact(value._mpi_[1])


def formal_jet(spec, current):
    """Coefficient recurrence of sin(w(s+h)), then formal multiplication by s+h."""
    n, s, w = len(spec["scale"]), iv(F(current)-F(spec["reference"])), iv(spec["frequency"])
    sine, cosine = [mp.iv.sin(w*s)], [mp.iv.cos(w*s)]
    for k in range(8):
        sine.append(w*cosine[k]/(k+1))
        cosine.append(-w*sine[k]/(k+1))
    result = []
    for m in range(9):
        coefficients = [iv(0) for _ in range(n)]
        if m == 0:
            coefficients[0], coefficients[1] = iv(1), s
        elif m == 1:
            coefficients[1] = iv(1)
        if spec["harmonic"]:
            coefficients[2], coefficients[3] = sine[m], cosine[m] - (iv(1) if m == 0 else iv(0))
            coefficients[4] = s*cosine[m] + (cosine[m-1] if m else iv(0))
            coefficients[5] = -s*sine[m] - (sine[m-1] if m else iv(0))
        # Affine entries above are derivatives, while harmonic entries are series coefficients.
        for j in range(2, n):
            coefficients[j] *= math.factorial(m)
        result.append([endpoints(value*iv(scale)) for value, scale in zip(coefficients, spec["scale"])])
    return result


def poly_add(a, b, sign=1):
    out = dict(a)
    for key, value in b.items():
        out[key] = out.get(key, 0) + sign*value
        if not out[key]:
            del out[key]
    return out


def poly_derivative(p, variable):
    out = {}
    for powers, value in p.items():
        exponent = powers[variable]
        if exponent:
            key = list(powers)
            key[variable] -= 1
            out[tuple(key)] = value*exponent
    return out


def poly_times(p, variable):
    out = {}
    for powers, value in p.items():
        key = list(powers)
        key[variable] += 1
        out[tuple(key)] = value
    return out


def trig_derivative(pair, variable):
    a, b = pair
    other = 1-variable
    return (poly_add(poly_derivative(a, variable), poly_times(b, other), -1),
            poly_add(poly_derivative(b, variable), poly_times(a, other)))


def frequency_hessian(m):
    # Polynomial variables are (omega,s); sin/cos factors stay symbolic.
    pair = ({(0, 0): 1}, {})
    for _ in range(m):
        pair = trig_derivative(pair, 1)
    return trig_derivative(trig_derivative(pair, 0), 0)


def padding_bound(spec, current, m):
    if not spec["harmonic"]:
        return F(0)
    pair, s = frequency_hessian(m), abs(F(current)-F(spec["reference"]))
    factor = sum(abs(value)*F(3)**w*s**power for polynomial in pair
                 for (w, power), value in polynomial.items())
    return F(spec["amplitude"])*F(spec["radius"])**2*factor/2


def pair(stored):
    require(len(stored) == 2 and all(type(x) in (int, float) and math.isfinite(x) for x in stored)
            and stored[0] <= stored[1], "invalid stored interval")
    return tuple(map(F, stored))


def minimal_interval(stored, lo, hi):
    a, b = pair(stored)
    require(a <= lo <= hi <= b, "physical coefficient interval underbound")
    require(F(math.nextafter(stored[0], math.inf)) > lo and
            F(math.nextafter(stored[1], -math.inf)) < hi, "unexpected coefficient widening")


def minimal_upper(stored, exact):
    require(math.isfinite(stored) and F(stored) >= exact, "physical remainder underbound")
    require((stored == exact == 0) or F(math.nextafter(stored, -math.inf)) < exact,
            "unexpected physical remainder widening")


def verify_polynomial(context):
    spec, current, stored = context["spec"], context["current_time"], context["polynomial"]
    exact_jet = formal_jet(spec, current)
    require(len(stored["jet"]) == len(stored["pads"]) == 9, "jet/pad dimensions")
    for m in range(9):
        require(len(stored["jet"][m]) == len(spec["scale"]), "jet coordinate count")
        for observed, exact in zip(stored["jet"][m], exact_jet[m]):
            outer = pair(observed)
            require(outer[0] <= exact[0] <= exact[1] <= outer[1], "formal-series derivative underbound")
        minimal_upper(stored["pads"][m], padding_bound(spec, current, m))
    for d in range(3):
        for k in range(7):
            for got, original in zip(stored["directions"][d][k], stored["jet"][d+k]):
                lo, hi = pair(original)
                minimal_interval(got, lo/math.factorial(k), hi/math.factorial(k))
        require(all(pair(x) == (0, 0) for x in stored["directions"][d][7]), "nonzero seventh direction coefficient")
        remainder = F(spec["amplitude"])*F(context["omega_max"])**(d+7)/math.factorial(7)
        minimal_upper(stored["remainder_coefficients"][d], remainder)
        for signed, sign in enumerate([1, -1]):
            expected = [F(stored["pads"][d+k])/math.factorial(k) for k in range(7)]
            expected.append(F(stored["remainder_coefficients"][d]))
            expected[0] += sign*F(spec["offset"] if d == 0 else 0) + F(2e-10)
            for k in range(3-d):
                expected[k] -= sign*F(context["mean_pva"][d+k])/math.factorial(k)
            for got, exact in zip(stored["additive"][d][signed], expected):
                minimal_interval(got, exact, exact)
    return dict(jet_coefficients=9*len(spec["scale"]), frequency_remainders=9, physical_Taylor_remainders=3)
