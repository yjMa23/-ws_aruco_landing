"""独立Fraction区间重建连续能量证明；Decimal80仅提供精确平方确认的sqrt候选。"""
from decimal import Decimal, localcontext
from fractions import Fraction
import math


def rational(x):
    return Fraction.from_float(x) if isinstance(x, float) else Fraction(x)


class B:
    def __init__(self, lo, hi=None):
        self.lo, self.hi = rational(lo), rational(lo if hi is None else hi)
        assert self.lo <= self.hi

    def __add__(self, value):
        b = bound(value); return B(self.lo+b.lo, self.hi+b.hi)

    __radd__ = __add__

    def __sub__(self, value):
        b = bound(value); return B(self.lo-b.hi, self.hi-b.lo)

    def __rsub__(self, value): return bound(value)-self

    def __mul__(self, value):
        b = bound(value); products = [x*y for x in [self.lo, self.hi] for y in [b.lo, b.hi]]
        return B(min(products), max(products))

    __rmul__ = __mul__

    def __truediv__(self, value):
        b = bound(value); assert b.lo*b.hi > 0
        return self*B(1/b.hi, 1/b.lo)

    def square(self):
        low = 0 if self.lo <= 0 <= self.hi else min(self.lo*self.lo, self.hi*self.hi)
        return B(low, max(self.lo*self.lo, self.hi*self.hi))

    def root(self):
        assert self.lo >= 0
        if self.hi == 0: return B(0)
        with localcontext() as context:
            context.prec = 80
            low = (Decimal(self.lo.numerator)/Decimal(self.lo.denominator)).sqrt()
            high = (Decimal(self.hi.numerator)/Decimal(self.hi.denominator)).sqrt()
            # 不信任Decimal转换/开方的舍入方向；用原有理数平方逐项证实。
            low = low.next_minus() if low else Decimal(0)
            high = high.next_plus()
            while Fraction(low)**2 > self.lo: low = low.next_minus()
            while Fraction(high)**2 < self.hi: high = high.next_plus()
            assert low >= 0 and Fraction(low)**2 <= self.lo and Fraction(high)**2 >= self.hi
            return B(Fraction(low), Fraction(high))

    def absolute(self):
        return B(0 if self.lo <= 0 <= self.hi else min(abs(self.lo), abs(self.hi)), max(abs(self.lo), abs(self.hi)))

    def exact(self):
        # 十六进制保留所有位，避免整数十进制输出长度限制；不是截断的摘要证据。
        return dict(lo=float(self.lo), hi=float(self.hi), lo_num_hex=hex(self.lo.numerator),
                    lo_den_hex=hex(self.lo.denominator), hi_num_hex=hex(self.hi.numerator), hi_den_hex=hex(self.hi.denominator))


def bound(x): return x if isinstance(x, B) else B(x)
def norm(values): return sum((x.square() for x in values), B(0)).root()
def maximum(a, b): return B(max(a.lo, b.lo), max(a.hi, b.hi))
def minimum(a, b): return B(min(a.lo, b.lo), min(a.hi, b.hi))


class Rejected(Exception): pass


def calculate(packet):
    """只用原输入重建界；支持域/原门由精确有理数比较，失败保留部分已算区间。"""
    values = {}
    def keep(name, value): values[name] = value; return value
    def require(condition, reason):
        if not condition: raise Rejected(reason)
    try:
        raw, p, c = packet['state'], packet['physical'], packet['contact']
        origin = packet['motion']['origin']; radius, clock = packet['state_radius'], packet['time_radius']
        require(all(math.isfinite(v) for v in raw+p+c+origin), 'INVALID_NUMERIC_INPUT')
        require(math.isfinite(radius) and radius >= 2e-9 and math.isfinite(clock) and clock >= 1e-10, 'INVALID_OR_SHRUNK_BUDGET')
        require(packet['end'] == packet['capture']+1., 'INCOMPLETE_ORIGINAL_END')
        require(packet['frozen_original_tail'][0]['pre_contacted'], 'NO_ACTUAL_POSTCONTACT_HISTORY')
        require(packet['motion']['mode'] == 0, 'UNSUPPORTED_MOTION')
        require(all(p[j] > 0 for j in [0, 1, 2, 3, 4, 29, 30]) and c[0] > 0 and c[1] > 0 and c[2] >= 0 and c[3] > 0 and c[4] > 0, 'INVALID_MODEL')
        require(p[5:8] == [0, 0, 0] and p[17] < 0 and p[18] < 0 and
                p[17] == -p[20] == p[23] == -p[26] and p[18] == p[21] == -p[24] == -p[27] and
                p[19] == p[22] == p[25] == p[28], 'UNSUPPORTED_GEOMETRY_OR_INERTIA')
        cursor = packet['begin']; thrusts = []
        for hold in packet['holds']:
            require(hold['begin'] == cursor and hold['end'] > cursor and hold['end'] <= packet['end'], 'INVALID_HOLD_COVERAGE')
            u = hold['control']; require(all(math.isfinite(v) for v in u), 'INVALID_CONTROL')
            require(0 < u[0] <= 30, 'CONTROL_BOX_REJECTED'); require(u[1:] == [0, 0, 0], 'UNSUPPORTED_NONZERO_RATE')
            cursor = hold['end']; thrusts.append(u[0])
        require(thrusts and cursor == packet['end'], 'INVALID_HOLD_COVERAGE')
        tmin, tmax = keep('T_min', B(min(thrusts))), keep('T_max', B(max(thrusts)))
        rho, delta = B(.10), B(.1)
        base = B(packet['end'])-B(packet['begin']); pad = rational(clock)*2
        duration = keep('duration', B(base.lo-pad, base.hi+pad))
        require(duration.lo >= Fraction(1, 10), 'LESS_THAN_REQUIRED_CONTINUOUS_TIME')
        m, g, k, damping = B(p[0]), B(p[1]), B(c[0]), B(c[1])
        rx, ry, rz = keep('mean_arm_x', B(-p[8])), keep('mean_arm_y', B(-p[9])), keep('mean_arm_z', B(p[19])-B(p[10]))
        require(rz.lo > 0, 'UNSUPPORTED_MEAN_ARM')
        sx, sy = keep('S_x', 4*B(p[17]).square()), keep('S_y', 4*B(p[18]).square())
        cone = 1-rho.square(); c0 = keep('convexity_subtraction', delta*rz/(cone*cone.root()))
        qx, qy = keep('Q_x', k*sx-c0), keep('Q_y', k*sy-c0)
        lam = keep('lambda', minimum(qx, qy)); require(lam.lo > 0, 'CONVEXITY_NOT_PROVEN')
        hx, hy = delta*rx, delta*ry
        require((lam*rho-norm([hx, hy])).lo > 0, 'INTERIOR_MINIMUM_NOT_PROVEN')
        star = keep('beta_star_bound', norm([hx/qx, hy/qy]))
        inertia_min = B(min(p[2:5]))
        V, W, H = keep('V', (B(2)/m).root()), keep('W', (B(2)/inertia_min).root()), keep('H', (B(2)/lam).root())
        span = keep('arm_span', norm([B(p[17]), B(p[18])]))
        arms = [[B(p[17+3*j+a])-B(p[8+a]) for a in range(3)] for j in range(4)]
        arm_max = keep('arm_max', B(max(norm(arm).lo for arm in arms), max(norm(arm).hi for arm in arms)))
        inv_sqrt = B(1)/(2*k).root(); D = keep('D', delta/4-k*span*star)
        K = keep('K', k*(inv_sqrt+span*H)+damping*(V+arm_max*W))
        require(D.lo > 0 and K.lo > 0, 'CONTACT_SUPPORT_CAP_NOT_PROVEN')
        cap = keep('energy_cap', (D/(2*K)).square()); bcap = keep('beta_cap', star+H*cap.root())
        require(bcap.hi < rho.lo, 'CAP_OUTSIDE_CONVEX_CONE')
        x = [B(rational(v)-rational(radius), rational(v)+rational(radius)) for v in raw]
        qnorm = keep('initial_q_norm_squared', sum((v.square() for v in x[6:10]), B(0)))
        require(qnorm.lo > rational(1e-24) and x[6].lo > 0, 'UNSUPPORTED_QUATERNION')
        qw, q1, q2, q3 = x[6:10]
        R = [[1-2*(q2.square()+q3.square())/qnorm, 2*(q1*q2-q3*qw)/qnorm, 2*(q1*q3+q2*qw)/qnorm],
             [2*(q1*q2+q3*qw)/qnorm, 1-2*(q1.square()+q3.square())/qnorm, 2*(q2*q3-q1*qw)/qnorm],
             [2*(q1*q3-q2*qw)/qnorm, 2*(q2*q3+q1*qw)/qnorm, 1-2*(q1.square()+q2.square())/qnorm]]
        bx, by, bz = [keep('initial_beta_'+axis, value) for axis, value in zip('xyz', R[2])]
        b0 = keep('initial_beta_norm', norm([bx, by])); require(b0.hi < rho.lo and bz.lo > 0, 'INITIAL_OUTSIDE_CONVEX_CONE')
        eta = keep('initial_eta', x[2]-B(origin[2])+bx*rx+by*ry+bz*rz-delta/(4*k))
        coefficient = keep('initial_attitude_remainder_coefficient', c0/2-delta*rz/(1+bz))
        require(coefficient.lo >= 0, 'INITIAL_ENERGY_DECOMPOSITION_NOT_PROVEN')
        translation = m/2*sum((v.square() for v in x[3:6]), B(0))
        rotation = sum((B(p[2+j])*x[10+j].square() for j in range(3)), B(0))/2
        attitude = (qx*(bx+hx/qx).square()+qy*(by+hy/qy).square())/2+coefficient*(bx.square()+by.square())
        energy = keep('initial_energy', translation+rotation+2*k*eta.square()+attitude)
        require(energy.lo >= 0, 'INITIAL_ENERGY_NOT_NONNEGATIVE')
        weight = m*g-delta
        ez = keep('vertical_force_error', maximum((weight-tmin).absolute(), (weight-tmax).absolute())+tmax*bcap.square()/(1+cone.root()))
        C, L = keep('C', V*(tmax*star+ez)), keep('L', V*tmax*H)
        denominator = keep('comparison_denominator', 1-L*duration/2); require(denominator.lo > 0, 'COMPARISON_DENOMINATOR_NOT_POSITIVE')
        Y = keep('sqrt_energy_enclosure', (energy.root()+C*duration/2)/denominator)
        enclosure = keep('energy_enclosure', Y.square()); margin = keep('energy_cap_margin', cap-enclosure)
        require(margin.lo > 0, 'ENERGY_BOOTSTRAP_NOT_CLOSED')
        beta, velocity, omega = keep('beta_enclosure', star+H*Y), keep('velocity_enclosure', V*Y), keep('omega_enclosure', W*Y)
        foot_velocity = keep('foot_velocity_enclosure', (V+arm_max*W)*Y)
        gap_error = (inv_sqrt+span*H)*Y+span*star
        gap = keep('gap_absolute_enclosure', delta/(4*k)+gap_error)
        penetration = keep('penetration_lower', delta/(4*k)-gap_error)
        fn = keep('single_foot_force_lower', delta/4-k*gap_error-damping*foot_velocity)
        total = keep('total_force_lower', delta-4*k*inv_sqrt*Y-4*damping*(V+norm([rx, ry, rz])*W)*Y)
        theta0 = keep('initial_attitude_enclosure', 2*norm(x[7:10])/x[6])
        theta, travel = keep('attitude_enclosure', theta0+omega*duration), keep('foot_travel_enclosure', foot_velocity*duration)
        margins = []
        for a in range(2):
            candidates = [B(p[29+a])]
            for arm in arms:
                position = x[a]-B(origin[a])+sum((R[a][j]*arm[j] for j in range(3)), B(0))
                candidates.append(B(p[29+a])-position.absolute()-travel)
            margins.append(B(min(v.lo for v in candidates), min(v.hi for v in candidates)))
        keep('footprint_x_margin', margins[0]); keep('footprint_y_margin', margins[1])
        require(beta.hi < rho.lo and penetration.lo > 0 and fn.lo > 0 and all(v.lo >= 0 for v in margins), 'CONTINUOUS_SUPPORT_NOT_PROVEN')
        # 精确十进制门比float字面量的部分边界更严格，只接受充分界。
        require(total.lo >= Fraction(1, 50) and gap.hi <= Fraction(1, 500) and foot_velocity.hi <= Fraction(1, 100)
                and foot_velocity.hi <= Fraction(1, 50) and theta.hi <= Fraction(1, 10) and omega.hi <= Fraction(1, 5), 'ORIGINAL_QUIET_GATE_NOT_PROVEN')
        return True, 'CONDITIONAL_CONTINUOUS_ODE_DWELL_CERTIFIED', values
    except Rejected as refusal:
        return False, str(refusal), values


def audit_candidate(packet, candidate):
    qualified, reason, exact = calculate(packet)
    assert qualified == candidate['qualified'] and reason == candidate['reason'], (packet['name'], reason, candidate['reason'])
    assert set(candidate['bounds']) == set(exact)
    for name, interval in exact.items():
        value = candidate['bounds'][name]
        assert math.isfinite(value['lo']) and math.isfinite(value['hi'])
        assert rational(value['lo']) <= interval.lo <= interval.hi <= rational(value['hi']), (packet['name'], name)
    assert candidate['full_5m_exact_ODE_proven'] is False and candidate['observed_initial_ball_proven'] is False and candidate['landing_success'] is None
    return qualified, reason, exact
