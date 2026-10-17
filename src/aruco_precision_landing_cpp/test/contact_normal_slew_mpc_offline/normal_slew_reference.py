"""独立构造法向QP、80位KKT及实际有序请求链；不调用CPP或优化后端。"""
from decimal import Decimal, localcontext
from fractions import Fraction
import collections
import math
import numpy as np


def close(a, b, budget=1e-10):
    a, b = np.asarray(a, float), np.asarray(b, float)
    assert a.shape == b.shape and np.isfinite(a).all() and np.isfinite(b).all()
    error = float(np.max(np.abs(a-b))) if a.size else 0.
    assert error <= budget, (error, budget)
    return error


def problem(state, deck_p, deck_q, physical, previous, holds, rotation):
    x, p, h = np.asarray(state), np.asarray(physical), np.asarray(holds)
    r, d = rotation(x[6:10]), rotation(np.asarray(deck_q))
    feet = (x[:3] + (p[17:29].reshape(4, 3)-p[8:11]) @ r.T-deck_p) @ d
    gap = float(feet[:, 2].min())
    alignment = float(d[:, 2] @ r[:, 2])
    pre = (p[0]*p[1]*d[2, 2]+.1)/alignment
    v, gravity, coefficient = d[:, 2] @ x[3:6], p[1]*d[2, 2], -alignment/p[0]
    n = len(h)
    s = np.diag(1./(3.*h/.05))
    for j in range(1, n):
        s[j, j-1] = -1./(3.*h[j]/.05)
    b = np.zeros(n); b[0] = previous[0]/(3.*h[0]/.05)
    P, q = 2.*s.T@s, -2.*s.T@b
    A = np.zeros((3*n+2, n)); lower = np.full(3*n+2, -1e30); upper = -lower.copy()
    A[:n] = np.eye(n)/30.; lower[:n] = 0.; upper[:n] = 1.
    A[n:2*n] = s; lower[n:2*n] = b-1.; upper[n:2*n] = b+1.
    t = 0.
    for i in range(n):
        t += h[i]; start = 0.
        for j in range(i+1):
            A[2*n+i, j] = coefficient*h[j]*(t-start-.5*h[j])/.002
            start += h[j]
        lower[2*n+i] = -(gap+v*t+.5*gravity*t*t)/.002
    upper[3*n-1] = lower[3*n-1]
    A[3*n] = coefficient*h/.010
    lower[3*n] = upper[3*n] = (-.005-v-gravity*t)/.010
    A[3*n+1, -1] = 1./30.
    lower[3*n+1] = upper[3*n+1] = pre/30.
    return P, q, A, lower, upper, gap, pre


def decimal_kkt(P, q, B, b):
    """80位主元消元独立求解等式问题；仅将原float系数精确提升。"""
    n, k = len(q), len(b)
    matrix = np.block([[P, B.T], [B, np.zeros((k, k))]])
    rhs = np.r_[-q, b]
    with localcontext() as context:
        context.prec = 80
        a = [[Decimal.from_float(float(v)) for v in row]+[Decimal.from_float(float(y))]
             for row, y in zip(matrix, rhs)]
        for col in range(n+k):
            pivot = max(range(col, n+k), key=lambda row: abs(a[row][col]))
            assert a[pivot][col] != 0, 'rank deficient KKT'
            a[col], a[pivot] = a[pivot], a[col]
            for row in range(col+1, n+k):
                factor = a[row][col]/a[col][col]
                a[row][col] = Decimal(0)
                for j in range(col+1, n+k+1):
                    a[row][j] -= factor*a[col][j]
        answer = [Decimal(0)]*(n+k)
        for i in reversed(range(n+k)):
            answer[i] = (a[i][-1]-sum(a[i][j]*answer[j] for j in range(i+1, n+k)))/a[i][i]
        residual = max(abs(sum(Decimal.from_float(float(v))*answer[j] for j, v in enumerate(row))
                           - Decimal.from_float(float(y))) for row, y in zip(matrix, rhs))
        assert residual < Decimal('1e-60'), residual
    return np.array([float(v) for v in answer[:n]]), np.array([float(v) for v in answer[n:]])


def exact_farkas(e):
    """有界Farkas用有理数精确累加，原box仍0..30，非近零残差假设。"""
    assert e['status'] == 3
    A = [[Fraction.from_float(float(v)) for v in row] for row in e['A']]
    y = [Fraction.from_float(float(v)) for v in e['certificate']]
    lower = list(map(lambda v: Fraction.from_float(float(v)), e['lower']))
    upper = list(map(lambda v: Fraction.from_float(float(v)), e['upper']))
    r = [sum(row[j]*v for row, v in zip(A, y)) for j in range(len(A[0]))]
    support = sum((u if v >= 0 else l)*v for u, l, v in zip(upper, lower, y))
    minimum = 30*sum(min(v, 0) for v in r)
    assert support < minimum
    return dict(exact_rational_bounded_Farkas=True, support=float(support),
                minimum_box_value=float(minimum), strict_margin=float(minimum-support))


def predict(state, deck_p, deck_q, p, previous, plan, holds, time, capture, rotation, governor):
    x = np.asarray(state, float).copy(); prior = np.array(previous, float)
    r, d = rotation(x[6:10]), rotation(np.asarray(deck_q))
    arms = p[17:29].reshape(4, 3)-p[8:11]
    gap = ((x[:3]+arms@r.T-deck_p)@d)[:, 2].min()
    pre = (p[0]*p[1]*d[2, 2]+.1)/(d[:, 2]@r[:, 2])
    queue = list(zip(plan, holds)); cursor = time; adopted = []
    while queue or cursor < capture+.9-1e-10:
        demand, h = queue.pop(0) if queue else (pre, min(.05, capture+.9-cursor))
        assert demand > 0 and 0 < h <= .05
        u = governor(prior, [demand, 0, 0, 0], h); adopted.append(float(u[0]))
        acceleration = np.array([0., 0., p[1]])-u[0]/p[0]*r[:, 2]
        velocity, normal_a = d[:, 2]@x[3:6], d[:, 2]@acceleration
        roots = []
        if gap <= 0:
            roots = [0.]
        elif normal_a == 0:
            if velocity < 0: roots = [-gap/velocity]
        else:
            disc = velocity*velocity-2.*normal_a*gap
            if disc >= 0:
                z = -.5*(velocity+math.copysign(math.sqrt(disc), velocity))
                roots = [z/(.5*normal_a)]
                if z != 0: roots.append(gap/z)
        roots = [v for v in roots if 0 <= v <= h]
        root = min(roots) if roots else None
        end = root if root is not None else h
        feet = (x[:3]+arms@r.T-deck_p)@d
        v, a = d.T@x[3:6], d.T@acceleration
        for foot in feet:
            for k in range(2):
                vertex = min(end, max(0., -v[k]/a[k])) if a[k] != 0 else 0.
                assert all(abs(foot[k]+v[k]*t+.5*a[k]*t*t) <= p[29+k] for t in [0., end, vertex])
        if root is not None:
            return cursor+root, velocity+normal_a*root, adopted
        gap += velocity*h+.5*normal_a*h*h
        x[:3] += x[3:6]*h+.5*acceleration*h*h; x[3:6] += acceleration*h
        cursor += h; prior = u
    return -1., 0., adopted


class Auditor:
    def __init__(self, physical, capture, rotation, governor):
        self.p = np.array(physical); self.capture = capture
        self.rotation, self.governor = rotation, governor
        self.target = None; self.expected = None; self.tail = []; self.tail_holds = []
        self.preload = False; self.counts = collections.Counter(); self.max_kkt_error = 0.
        self.window = []
        self.prediction_boundary_roundoff = []

    def matrices(self, e, x, deck_p, deck_q, old, h):
        values = problem(x, deck_p, deck_q, self.p, old, h, self.rotation)
        for key, v in zip(['P', 'q', 'A', 'lower', 'upper'], values): close(e[key], v)
        return values

    def windows(self, e, x, deck_p, deck_q, old, time):
        assert len(e['window']) == 16
        retained = []
        for n, w in enumerate(e['window'], 3):
            h = [.03]+[.05]*(n-1); close(h, w['holds'], 0.)
            assert w['target'] == self.capture+.05*n
            P, q, A, l, u, gap, pre = problem(x, deck_p, deck_q, self.p, old, h, self.rotation)
            prefix = []; prior = old.copy()
            while prior[0] > pre and len(prefix) < n-3:
                j = len(prefix); demand = max(np.finfo(float).tiny, prior[0]-3.*h[j]/.05)
                prior = self.governor(prior, [demand, 0, 0, 0], h[j]); prefix.append(prior[0])
            close(prefix, w['prefix'], 0.)
            B = list(A[[3*n-1, 3*n, 3*n+1]]); b = list(l[[3*n-1, 3*n, 3*n+1]])
            for j, v in enumerate(prefix):
                row = np.zeros(n); row[j] = 1./30.; B.append(row); b.append(v/30.)
            B, b = np.array(B), np.array(b)
            solution, dual = decimal_kkt(P, q, B, b)
            self.max_kkt_error = max(self.max_kkt_error, close(solution, w['x'], 2e-8), close(dual, w['multipliers'], 2e-7))
            close(w['raw_plan'], w['x'], 0.)
            real = []; prior = old.copy()
            for demand, h0 in zip(w['raw_plan'], h):
                if demand <= 0: break
                prior = self.governor(prior, [demand, 0, 0, 0], h0); real.append(prior[0])
            valid = False; reason = 'ACTUATOR_REJECTED'
            if len(real) == n:
                residual = float(abs(B@real-b).max()); middle = float((A@real-l)[2*n:3*n-1].min())
                close(residual, w['terminal_residual'], 1e-10); close(middle, w['minimum_middle_gap'], 1e-9)
                reason = 'NO_SUFFICIENT_ENDPOINT_WITNESS'
                if residual <= 1e-8 and middle >= 0:
                    first, velocity, _ = predict(x, deck_p, deck_q, self.p, old, w['raw_plan'], h, time, self.capture, self.rotation, self.governor)
                    valid = self.capture+.02 <= first <= self.capture+.9 and -.010 <= velocity <= 0.
                    reason = 'NUMERICAL_NOMINAL_WITNESS' if valid else 'PREDICTED_FIRST_CONTACT_REJECTED'
                    if bool(w['valid']):
                        close(first, w['first'], 1e-10); close(velocity, w['first_velocity'], 1e-10)
                    elif valid:
                        # 严格端点附近允许CPP保守拒绝；不授予该候选或放宽物理窗。
                        assert w['reason'] == 'PREDICTED_FIRST_CONTACT_REJECTED' and abs(first-(self.capture+.9)) <= 1e-10
                        valid = False; reason = w['reason']
            assert bool(w['valid']) == valid and w['reason'] == reason, (n, reason, w['reason'])
            if valid:
                close(real, w['governed_plan'], 0.); retained.append(w['target'])
            self.window.append(dict(N=n, valid=bool(valid), reason=reason, prefix=prefix))
        assert retained
        return min(retained)

    def verify(self, e, feedback):
        x = np.array(feedback['measured']); old = np.array(feedback['previous']); h0 = feedback['hold_s']; time = feedback['time']
        deck_p, deck_q = np.array(feedback['deck_p']), np.array(feedback['deck_q'])
        assert e['time'] == time and not e['reason'] and h0 > 0 and h0 <= .05
        r, d = self.rotation(x[6:10]), self.rotation(deck_q)
        close(d[:, 2], [0, 0, -1], 0.)
        assert np.all(abs(old[1:]) <= .15*h0/.05)
        P, q, A, l, u, gap, pre = problem(x, deck_p, deck_q, self.p, old, [h0], self.rotation)
        assert gap >= -.002
        if self.target is None:
            assert abs(time-(self.capture+.02)) <= 1e-10 and abs(h0-.03) <= 1e-10
            self.target = self.windows(e, x, deck_p, deck_q, old, time)
        else:
            assert not e['window']
            assert abs(time-self.expected_at) <= 1e-10; close(old, self.expected_cache, 0.)
        assert e['target'] == self.target
        reached = time >= self.target or (self.expected is not None and not self.tail and abs(time-self.target) <= 1e-10)
        post = self.preload or reached or gap <= 0
        if post:
            assert e['mode'] == 'PRELOAD'; holds, plan = [h0], [pre]; self.preload = True
        else:
            if self.expected is not None:
                error = max(close(x[:10], self.expected, 1e-9), close(x[10:], [0., 0., 0.], 1e-9))
                close(error, e['model_error'], 1e-12)
            holds = [h0]; cursor = time+h0
            while cursor < self.target-1e-10:
                dt = min(.05, self.target-cursor); holds.append(dt); cursor += dt
            n = len(holds)
            if n < 3:
                assert e['mode'] == 'TAIL' and e['tail_source'] == self.tail_source
                close(holds, self.tail_holds); plan = self.tail.copy()
            else:
                assert e['mode'] == 'SOLVE' and e['status'] == 1 and e['tail_source'] == time
                P, q, A, l, u, _, _ = self.matrices(e, x, deck_p, deck_q, old, holds)
                primal, dual = np.array(e['x']), np.array(e['y']); av = A@primal
                assert max(0., (l-av).max(), (av-u).max()) <= 1e-8
                assert abs(P@primal+q+A.T@dual).max() <= 1e-8
                for i in range(len(l)):
                    if l[i] != u[i]: assert abs(dual[i]*((av[i]-u[i]) if dual[i] >= 0 else (av[i]-l[i]))) <= 1e-8
                indices = [3*n-1, 3*n, 3*n+1]
                for i in sorted(range(3*n-1), key=lambda j: -abs(dual[j])):
                    if abs(dual[i]) > 1e-7 and np.linalg.matrix_rank(A[indices+[i]], tol=1e-10) > len(indices): indices.append(i)
                b = np.array([l[i] if l[i] == u[i] or dual[i] < 0 else u[i] for i in indices])
                exact, _ = decimal_kkt(P, q, A[indices], b)
                self.max_kkt_error = max(self.max_kkt_error, close(primal, exact, 3e-7))
                plan = list(primal); self.tail_source = time
            first, velocity, real = predict(x, deck_p, deck_q, self.p, old, plan, holds, time, self.capture, self.rotation, self.governor)
            close(first, e['predicted_first']); close(velocity, e['predicted_first_velocity'])
            assert self.capture+.02 <= first <= self.capture+.9 and -.010 <= velocity <= 0.
            recorded = e['governed_plan']
            common = min(len(real), len(recorded)); close(real[:common], recorded[:common], 0.)
            if len(real) != len(recorded):
                assert abs(len(real)-len(recorded)) == 1
                assert common == len(plan) and abs(first-(time+sum(holds))) <= 1e-10
                extra = real[-1] if len(real) > common else recorded[-1]
                preload = self.governor([real[common-1], 0., 0., 0.], [pre, 0., 0., 0.], .05)
                close(extra, preload[0], 0.)
                self.prediction_boundary_roundoff.append(dict(time=time, first=first, independent_commands=len(real), CPP_commands=len(recorded)))
        close(holds, e['holds']); close(plan, e['raw_plan'], 1e-12)
        request = [plan[0], 0., 0., 0.]; assert plan[0] > 0
        actual = self.governor(old, request, h0)
        close(request, e['requested']); close(actual, e['governed'], 0.)
        close(request, feedback['requested']); close(actual, feedback['governed'], 0.)
        self.expected = x[:10].copy()
        if not post:
            acceleration = np.array([0., 0., self.p[1]])-actual[0]/self.p[0]*r[:, 2]
            self.expected[:3] += x[3:6]*h0+.5*acceleration*h0*h0
            self.expected[3:6] += acceleration*h0
        self.tail, self.tail_holds = plan[1:], holds[1:]
        self.expected_at, self.expected_cache = time+h0, actual
        self.counts[e['mode']] += 1

    def summary(self):
        return dict(target=self.target, window=self.window, modes=dict(self.counts),
                    prediction_boundary_roundoff=self.prediction_boundary_roundoff,
                    max_80digit_KKT_comparison_error=self.max_kkt_error,
                    independent_controller_math_pass=True, unseen_controller=False)
