"""原 STATIC 混合13D模型的独立有向包含；数值重放不是证明假设。

所有区间端点均为2**112格点；整数有向运算与逐运算Fraction量化完全相同。
触前用恒rate矩阵指数的收敛级数及几何尾界，触后用严格Picard包含和
自治RHS的区间Taylor余项。模式跨界时只用覆盖全部分支的一阶包含。
"""
import argparse
from datetime import datetime, timezone
from fractions import Fraction as F
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path

BITS = 112
SCALE = 1 << BITS
ORDER = 8
MAX_STEP = F(1, 10000)
EVENT_WIDTH = F(1, 10**11)
MAX_STEPS = 30000
MAX_WIDTH = F(1, 1000)
HERE = Path(__file__).resolve().parent
READER_SHA256 = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
_spec = importlib.util.spec_from_file_location('full_trajectory_original_physics',
    HERE.parent/'contact_postcapture_offline/test_postcapture_reference.py')
original = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(original)


class Rejected(ValueError):
    pass


def need(condition, reason):
    if not condition: raise Rejected(reason)


def check_deadline():
    stop = os.environ.get('CONTACT_OBSERVED_STATIC_STOP_FILE')
    if stop and Path(stop).exists():
        try:
            request = json.loads(Path(stop).read_text())
            reason = request['first_blocker']
            need(isinstance(reason, str) and bool(reason), 'INVALID_WORK_STOP_REQUEST')
        except (OSError, ValueError, KeyError, TypeError) as error:
            raise Rejected('INVALID_WORK_STOP_REQUEST') from error
        raise Rejected(reason)
    deadline = os.environ.get('CONTACT_OBSERVED_STATIC_WORK_DEADLINE_UTC')
    if deadline:
        try: stamp = datetime.fromisoformat(deadline.replace('Z', '+00:00'))
        except ValueError as error: raise Rejected('INVALID_WORK_DEADLINE') from error
        need(stamp.tzinfo is not None, 'INVALID_WORK_DEADLINE')
        need(datetime.now(timezone.utc) < stamp, 'BLOCKED_BUDGET')


def fraction(value):
    if isinstance(value, float): need(math.isfinite(value), 'NONFINITE_INPUT')
    try: return F(value)
    except (ValueError, OverflowError, TypeError) as error: raise Rejected('INVALID_NUMBER') from error


def lower(value):
    value = fraction(value)
    return F((value.numerator*SCALE)//value.denominator, SCALE)


def upper(value):
    value = fraction(value)
    return -lower(-value)


from dyadic_interval import make_interval

I = make_interval(BITS, Rejected)
DYADIC_SHA256 = hashlib.sha256((HERE/"dyadic_interval.py").read_bytes()).hexdigest()

def interval(value): return value if isinstance(value, I) else I(value)
def hull(*values):
    values = [interval(v) for v in values]
    return I(min(v.lo for v in values), max(v.hi for v in values))
def magnitude(value): return interval(value).absolute().hi
def square(value): return value*value if isinstance(value, Jet) else value.square() if hasattr(value, 'square') else interval(value).square()
def root(value): return value.sqrt()
def dot(a, b): return sum((x*y for x, y in zip(a, b)), 0)
def cross(a, b): return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
def matrix(a, x): return [dot(row, x) for row in a]
def transpose(a): return list(map(list, zip(*a)))
def multiply(a, b):
    v = cross(a[1:], b[1:])
    return [a[0]*b[0]-dot(a[1:], b[1:])] + [a[0]*b[j]+b[0]*a[j]+v[j-1] for j in range(1, 4)]


def normalize(q):
    norm = root(sum((square(v) for v in q), I(0)))
    need(norm.lo > 0, 'ZERO_QUATERNION')
    return [v/norm for v in q]


def rotation(q):
    w, x, y, z = q
    norm = sum((square(v) for v in q), 0)
    return [[1-2*(square(y)+square(z))/norm, 2*(x*y-w*z)/norm, 2*(x*z+w*y)/norm],
            [2*(x*y+w*z)/norm, 1-2*(square(x)+square(z))/norm, 2*(y*z-w*x)/norm],
            [2*(x*z-w*y)/norm, 2*(y*z+w*x)/norm, 1-2*(square(x)+square(y))/norm]]


def free_flow(x, control, physical, duration):
    """恒rate精确闭式的有限级数包含；所有积分尾项以算子1范数控制。"""
    t = interval(duration)
    need(t.lo >= 0, 'NEGATIVE_DURATION')
    u = list(map(interval, control)); p = list(map(interval, physical))
    w = u[1:]; radius = sum(magnitude(v) for v in w)
    rotation0 = rotation(x[6:10]); h = t.hi
    if not radius:
        acceleration = [I(0), I(0), p[1]]
        direction = matrix(rotation0, [I(0), I(0), I(1)])
        acceleration = [a-u[0]/p[0]*v for a, v in zip(acceleration, direction)]
        return [x[j]+x[3+j]*t+acceleration[j]*t*t/2 for j in range(3)] + [
            x[3+j]+acceleration[j]*t for j in range(3)] + x[6:10] + w
    need(radius*h < 1, 'FREE_SERIES_DOMAIN_REQUIRES_COMMAND_SPLIT')
    n = 32
    direction = [I(0), I(0), I(1)]; integrated = [I(0)]*3; twice = [I(0)]*3
    qterm = x[6:10]; quaternion = [I(0)]*4
    for k in range(n+1):
        integrated = [a+b*t**(k+1)/math.factorial(k+1) for a, b in zip(integrated, direction)]
        twice = [a+b*t**(k+2)/math.factorial(k+2) for a, b in zip(twice, direction)]
        quaternion = [a+b*t**k/math.factorial(k) for a, b in zip(quaternion, qterm)]
        direction = cross(w, direction)
        qterm = [v/2 for v in multiply(qterm, [I(0)]+w)]
    vtail = radius**(n+1)*h**(n+2)/math.factorial(n+2)/(1-radius*h/F(n+3))
    ptail = radius**(n+1)*h**(n+3)/math.factorial(n+3)/(1-radius*h/F(n+4))
    qtail = sum(magnitude(v) for v in x[6:10])*(radius*h/2)**(n+1)/math.factorial(n+1)/(1-radius*h/F(2*(n+2)))
    integrated = matrix(rotation0, [v+I(-vtail, vtail) for v in integrated])
    twice = matrix(rotation0, [v+I(-ptail, ptail) for v in twice])
    position = [x[j]+x[3+j]*t-u[0]/p[0]*twice[j]+(p[1]*t*t/2 if j == 2 else 0) for j in range(3)]
    velocity = [x[3+j]-u[0]/p[0]*integrated[j]+(p[1]*t if j == 2 else 0) for j in range(3)]
    return position+velocity+[v+I(-qtail, qtail) for v in quaternion]+w


def _power(self, exponent):
    need(isinstance(exponent, int) and exponent >= 0, 'INVALID_POWER')
    value = I(1)
    for _ in range(exponent): value = value*self
    return value
I.__pow__ = _power


class Jet:
    """归一化时间导数的区间幂级数；不从数值差分估计余项。"""
    def __init__(self, coefficients):
        self.c = [interval(v) for v in coefficients]; self.order = len(self.c)-1
    @classmethod
    def constant(cls, value, order): return cls([value]+[I(0)]*order)
    def coerce(self, value): return value if isinstance(value, Jet) else Jet.constant(value, self.order)
    def __add__(self, value):
        b = self.coerce(value); return Jet([a+v for a, v in zip(self.c, b.c)])
    __radd__ = __add__
    def __neg__(self): return Jet([-v for v in self.c])
    def __sub__(self, value): return self+-self.coerce(value)
    def __rsub__(self, value): return -self+value
    def __mul__(self, value):
        b = self.coerce(value)
        return Jet([sum((self.c[k]*b.c[n-k] for k in range(n+1)), I(0)) for n in range(self.order+1)])
    __rmul__ = __mul__
    def __truediv__(self, value):
        b = self.coerce(value); result = []
        for n in range(self.order+1):
            result.append((self.c[n]-sum((b.c[k]*result[n-k] for k in range(1, n+1)), I(0)))/b.c[0])
        return Jet(result)
    def __rtruediv__(self, value): return self.coerce(value)/self
    def sqrt(self):
        result = [self.c[0].sqrt()]
        for n in range(1, self.order+1):
            result.append((self.c[n]-sum((result[k]*result[n-k] for k in range(1, n)), I(0)))/(2*result[0]))
        return Jet(result)


def geometry(x, physical, motion):
    need(motion['mode'] == 0, 'ONLY_ORIGINAL_STATIC_PLANT')
    p = list(map(interval, physical)); r = rotation(x[6:10])
    arms = [[p[17+3*j+k]-p[8+k] for k in range(3)] for j in range(4)]
    # 原STATIC甲板 D=diag(1,-1,-1)，NED到甲板仍保留原符号。
    rho, speeds = [], []
    for arm in arms:
        offset = matrix(r, arm); spin = matrix(r, cross(x[10:13], arm))
        rho.append([(x[k]+offset[k]-motion['origin'][k])*(1 if k == 0 else -1) for k in range(3)])
        speeds.append([(x[3+k]+spin[k])*(1 if k == 0 else -1) for k in range(3)])
    return arms, r, rho, speeds


def free_rhs(x, control, physical):
    p = list(map(I, physical)); u = list(map(I, control)); r = rotation(x[6:10])
    acceleration = [(p[1] if j == 2 else 0)-u[0]/p[0]*r[j][2] for j in range(3)]
    qdot = [v/2 for v in multiply(x[6:10], [I(0)]+u[1:])]
    return x[3:6]+acceleration+qdot+[I(0)]*3


def contact_rhs(x, control, physical, contact, motion, fixed_modes=None):
    """原13D接触RHS；gap/Fn/footprint的非光滑分支全部向外包含。"""
    p, c, u = list(map(interval, physical)), list(map(interval, contact)), list(map(interval, control))
    arms, r, rho, speeds = geometry(x, physical, motion)
    jet = isinstance(x[0], Jet)
    modes, forces = [], []
    for j in range(4):
        force = -c[0]*rho[j][2]-c[1]*speeds[j][2]
        if fixed_modes is None or fixed_modes[j] is None:
            need(not jet, 'JET_REQUIRES_PROVEN_FIXED_MODES')
            outside = (rho[j][2].lo > 0 or rho[j][0].absolute().lo > p[29].hi or rho[j][1].absolute().lo > p[30].hi)
            inside = rho[j][2].hi <= 0 and rho[j][0].absolute().hi <= p[29].lo and rho[j][1].absolute().hi <= p[30].lo
            mode = 'ZERO' if force.hi <= 0 else 'NONE' if outside else 'POSITIVE' if inside and force.lo >= 0 else 'MIXED'
        else: mode = fixed_modes[j]
        modes.append(mode)
        if mode in ('NONE', 'ZERO'): fn = rho[j][2]*0
        elif mode == 'POSITIVE': fn = force
        elif mode == 'CLAMP':
            fn = force.positive_part() if hasattr(force, 'positive_part') else I(max(F(0), force.lo), max(F(0), force.hi))
        else:
            need(not jet, 'NONSMOOTH_TAYLOR_REJECTED')
            fn = I(0, max(F(0), force.hi))
        denominator = root(square(speeds[j][0])+square(speeds[j][1])+square(c[3]))
        deck_force = [-c[2]*fn*speeds[j][0]/denominator, -c[2]*fn*speeds[j][1]/denominator, fn]
        forces.append([deck_force[0], -deck_force[1], -deck_force[2]])
    inertia = [[p[2], p[5], p[6]], [p[5], p[3], p[7]], [p[6], p[7], p[4]]]
    # 物理参数不投影：一般惯量通过精确有理数逆保留全部非对角元。
    inverse = inverse3(inertia)
    iw = matrix(inertia, x[10:13])
    servo = matrix(inertia, [(u[1+j]-x[10+j])/c[4] for j in range(3)])
    torques = [cross(arm, matrix(transpose(r), force)) for arm, force in zip(arms, forces)]
    gyro = cross(x[10:13], iw)
    angular = matrix(inverse, [servo[j]+sum(t[j] for t in torques)-gyro[j] for j in range(3)])
    external = [(p[0]*p[1] if j == 2 else 0)-u[0]*r[j][2]+sum(force[j] for force in forces) for j in range(3)]
    qdot = [v/2 for v in multiply(x[6:10], [x[0]*0]+x[10:13])]
    return x[3:6]+[v/p[0] for v in external]+qdot+angular, modes


def inverse3(a):
    cofactors = [[a[(j+1)%3][(k+1)%3]*a[(j+2)%3][(k+2)%3]-a[(j+1)%3][(k+2)%3]*a[(j+2)%3][(k+1)%3] for k in range(3)] for j in range(3)]
    determinant = dot(a[0], cofactors[0])
    need(determinant.lo > 0, 'INVALID_INERTIA')
    return [[v/determinant for v in row] for row in transpose(cofactors)]


def coefficients(x, control, p, c, motion, modes, order):
    result = [[v] for v in x]
    for n in range(order):
        check_deadline()
        jets = [Jet(row) for row in result]
        derivatives, _ = contact_rhs(jets, control, p, c, motion, modes)
        for row, derivative in zip(result, derivatives): row.append(derivative.c[n]/(n+1))
    return result


def constrained_modes(values, control, p, c, motion, active_feet):
    """事件单侧约束是显式前提；整tube下降或严格负gap才允许持续激活。"""
    _, modes = contact_rhs(values, control, p, c, motion)
    _, _, gaps, speeds = geometry(values, p, motion)
    for foot in active_feet:
        gap, speed = gaps[foot][2], speeds[foot][2]
        force = -I(c[0])*gap-I(c[1])*speed
        # 原max截断在整tube非正时，激活与未激活的力和摩擦严格同为零。
        if force.hi <= 0:
            modes[foot] = 'ZERO'
            continue
        need(gap.lo <= 0, 'EVENT_SIDE_CONSTRAINT_DISJOINT_FROM_STATE')
        need(gap.hi <= 0 or speed.hi < 0, 'EVENT_SIDE_INVARIANT_CLOSING_NOT_PROVEN')
        need(gaps[foot][0].absolute().hi < fraction(p[29]) and
             gaps[foot][1].absolute().hi < fraction(p[30]), 'EVENT_SIDE_FOOTPRINT_NOT_PROVEN')
        modes[foot] = 'POSITIVE' if force.lo >= 0 else 'ZERO' if force.hi <= 0 else 'MIXED'
    return modes


def validated_step(x, control, p, c, motion, duration, active_feet=(), fixed_modes=None):
    """严格自包含tube以及固定模式高阶Taylor/跨模式Picard端点包含。"""
    check_deadline(); h = fraction(duration)
    need(h > 0, 'NONPOSITIVE_STEP')
    def rhs_at(values):
        modes = fixed_modes if fixed_modes is not None else constrained_modes(values, control, p, c, motion, active_feet)
        return contact_rhs(values, control, p, c, motion, modes)
    initial_rhs, initial_modes = rhs_at(x)
    if all(v.lo == v.hi for v in x) and all(v.lo == v.hi == 0 for v in initial_rhs):
        neighborhood = [I(v.lo-F(1, 2**90), v.hi+F(1, 2**90)) for v in x]
        _, neighborhood_modes = contact_rhs(neighborhood, control, p, c, motion)
        if 'MIXED' not in neighborhood_modes and neighborhood_modes == initial_modes:
            # 原RHS在这个严格模式邻域光滑；精确F(x)=0及局部唯一性给出任意时长常解。
            return dict(end=x, tube=x, picard_image=x, order=0, remainder=[I(0)]*13,
                        modes=initial_modes, exact_equilibrium=True,
                        one_sided_mode_invariant_proven=bool(active_feet),
                        taylor_base=None, taylor_remainder_coefficient=None)
    tube = []
    for value, derivative in zip(x, initial_rhs):
        image = hull(value, value+I(0, h)*derivative)
        pad = max(F(1, 2**90), (image.hi-image.lo)/4, magnitude(derivative)*h/8)
        tube.append(I(image.lo-pad, image.hi+pad))
    image = None
    for _ in range(18):
        check_deadline()
        rhs, modes = rhs_at(tube)
        image = [value+I(0, h)*derivative for value, derivative in zip(x, rhs)]
        if all(y.interior_contains(z) for y, z in zip(tube, image)): break
        tube = [I(min(y.lo, z.lo)-(z.hi-z.lo)/4-F(1, 2**90),
                  max(y.hi, z.hi)+(z.hi-z.lo)/4+F(1, 2**90)) for y, z in zip(tube, image)]
    else: raise Rejected('PICARD_SELF_INCLUSION_FAILED')
    if 'MIXED' in modes:
        end = [value+h*derivative for value, derivative in zip(x, rhs)]
        remainder = [h*derivative for derivative in rhs]
        order = 1
        base = None; remainder_coefficient = None
    else:
        order = ORDER
        base = coefficients(x, control, p, c, motion, modes, order-1)
        final = coefficients(tube, control, p, c, motion, modes, order)
        remainder = [row[order]*h**order for row in final]
        remainder_coefficient = [row[order] for row in final]
        end = [sum((value*h**k for k, value in enumerate(row)), I(0))+error
               for row, error in zip(base, remainder)]
    return dict(end=end, tube=tube, picard_image=image, order=order, remainder=remainder, modes=modes,
                exact_equilibrium=False, one_sided_mode_invariant_proven=bool(active_feet),
                taylor_base=base, taylor_remainder_coefficient=remainder_coefficient)


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def require_same_proof(candidate, exact, reason):
    """验证候选的规范字节身份，避免数值相等掩盖字段类型或符号变化。"""
    need(candidate == exact, reason)
    encoder = json.JSONEncoder(sort_keys=True, separators=(',', ':'), allow_nan=False)
    fingerprint = hashlib.sha256()
    # 逐块读取，避免大证明额外分配一份完整的 JSON 字节串。
    for piece in encoder.iterencode({key: value for key, value in candidate.items() if key != 'proof_sha256'}):
        fingerprint.update(piece.encode())
    need(fingerprint.hexdigest() == exact['proof_sha256'], reason)


def encoded(values): return [v.exact() for v in values]
def decoded(values): return [I.read(v) for v in values]


def settings():
    return dict(arithmetic='EXACT_FRACTION_OUTWARD_BINARY_GRID', bits=BITS,
                taylor_order=ORDER, maximum_postcontact_step=str(MAX_STEP),
                maximum_steps=MAX_STEPS, event_width=str(EVENT_WIDTH),
                maximum_component_width=str(MAX_WIDTH), picard_iterations=18,
                free_exponential_degree=32, nonsmooth_method='ALL_MODE_PICARD_ORDER_ONE',
                exact_equilibrium='EXACT_ZERO_RHS_AND_SMOOTH_NEIGHBORHOOD_UNIQUENESS',
                mode_event_rule='ONE_SIDED_GAP_INVARIANT_AND_SAME_TAYLOR_EXTENSION_ROOT_ISOLATION',
                quaternion_semantics='EXACT_NORMALIZATION_ON_INITIAL_PACKET_ONLY')


def inherited_root_newton(evaluate_gaps, derivatives, guaranteed, left, right, target, iterations):
    """保留严格原桥括号；Newton仅验证继承集合的最早根外包，不宣称最优下限。"""
    need(guaranteed and all(v.hi < 0 for v in derivatives), 'INHERITED_ROOT_CLOSING_NOT_PROVEN')
    bridge_left, bridge_right = left, right
    while iterations < 128:
        check_deadline(); iterations += 1
        middle = (left+right)/2
        gaps = evaluate_gaps(I(middle))
        candidates = [I(middle)-gap/derivative for gap, derivative in zip(gaps, derivatives)]
        a = max(left, min(v.lo for v in candidates))
        b = min(right, min(candidates[j].hi for j in guaranteed))
        need(a <= b, 'INHERITED_ROOT_NEWTON_EMPTY')
        if b-a <= target or b-a >= (right-left)*F(3, 4):
            left, right = a, b; break
        left, right = a, b
    need(bridge_right-bridge_left <= EVENT_WIDTH, 'INHERITED_ROOT_EXCEEDS_ORIGINAL_ACCEPTANCE_WIDTH')
    return dict(enclosure=I(left, right).exact(), iterations=iterations,
                complete_earliest_root_enclosure_proven=True,
                original_strict_bridge_preserved=True,
                reason='DIRECTED_SIGN_UNDECIDABLE_INTERVAL_OR_GRID_LIMIT_NOT_CLAIMED_OPTIMAL')


def free_segment(x, control, p, c, motion, begin, duration, depth=0, root_target=EVENT_WIDTH):
    """证明整个触前段无首触，或严格隔离全部可能的最早足端首触。"""
    check_deadline(); h, begin = fraction(duration), fraction(begin)
    need(0 < root_target <= EVENT_WIDTH, 'ROOT_TARGET_CANNOT_WIDEN_ORIGINAL_ACCEPTANCE')
    start = x[:10]+list(map(I, control[1:]))
    tube = free_flow(start, control, p, I(0, h))
    end = free_flow(start, control, p, I(h))
    _, _, gaps, speeds = geometry(tube, p, motion)
    _, _, end_gaps, _ = geometry(end, p, motion)
    no_root = all(v[2].lo > 0 for v in gaps)
    monotone = all(v[2].hi < 0 for v in speeds)
    no_root |= monotone and all(v[2].lo > 0 for v in end_gaps)
    if no_root:
        row = dict(kind='FREE_CLOSED_FORM', begin=I(begin).exact(), end=I(begin+h).exact(),
                   control=control, start=encoded(start), tube=encoded(tube), endpoint=encoded(end),
                   all_four_gap_bounds=encoded([v[2] for v in gaps]),
                   all_four_closing_bounds=encoded([v[2] for v in speeds]),
                   endpoint_gap_bounds=encoded([v[2] for v in end_gaps]), no_earlier_first_touch_proven=True)
        return [row], end, None
    if monotone and any(v[2].hi <= 0 for v in end_gaps):
        left, right = F(0), h
        _, _, initial_gaps, _ = geometry(start, p, motion)
        need(all(v[2].lo > 0 for v in initial_gaps), 'INITIAL_CONTACT_STATE_NOT_STRICTLY_FREE')
        iterations = 0; newton_isolation = None
        while right-left > root_target:
            check_deadline()
            iterations += 1; need(iterations < 128, 'REGISTERED_ROOT_ITERATION_LIMIT')
            mid = (left+right)/2
            middle = free_flow(start, control, p, I(mid))
            _, _, middle_gaps, _ = geometry(middle, p, motion)
            if all(v[2].lo > 0 for v in middle_gaps): left = mid
            elif any(v[2].hi <= 0 for v in middle_gaps): right = mid
            else:
                def values(time):
                    return [v[2] for v in geometry(free_flow(start, control, p, time), p, motion)[2]]
                newton_isolation = inherited_root_newton(values, [v[2] for v in speeds],
                    [j for j, v in enumerate(end_gaps) if v[2].hi <= 0], left, right, root_target, iterations)
                break
        event_state = free_flow(start, control, p, I(left, right))
        _, _, event_gaps, event_speeds = geometry(event_state, p, motion)
        feet = [j for j, v in enumerate(event_gaps) if v[2].lo <= 0 <= v[2].hi]
        need(feet and all(event_speeds[j][2].hi < 0 for j in feet), 'UNPROVEN_CLOSING_FIRST_TOUCH')
        activated = feet if len(feet) == 1 else []
        transition = validated_step(event_state, control, p, c, motion, right-left, active_feet=activated)
        # exact触发时刻不重置为数值记录；[0,right-left]的全部后触解在此tube中。
        old_rhs = free_rhs(event_state, control, p)
        new_modes = constrained_modes(transition['tube'], control, p, c, motion, activated)
        new_rhs, _ = contact_rhs(transition['tube'], control, p, c, motion, new_modes)
        defect = [new-old for new, old in zip(new_rhs, old_rhs)]
        endpoint = [value+I(0, right-left)*change for value, change in
                    zip(free_flow(start, control, p, I(right)), defect)]
        need(all(event_gaps[j][0].absolute().hi <= fraction(p[29]) and
                 event_gaps[j][1].absolute().hi <= fraction(p[30]) for j in feet), 'OUTSIDE_DECK_FIRST_TOUCH')
        event = dict(time=I(begin+left, begin+right).exact(), right_exact=str(begin+right), feet=feet,
                     state=encoded(event_state), gap_bounds=encoded([v[2] for v in event_gaps]),
                     closing_bounds=encoded([v[2] for v in event_speeds]),
                     activated_feet=activated,
                     internal_root_target=str(root_target), target_reached=right-left <= root_target,
                     newton_isolation=newton_isolation,
                     event_time_drift_propagated=True, all_legal_simultaneous_foot_branches_preserved=True)
        rows = []
        if left:
            prefix = free_segment(start, control, p, c, motion, begin, left, depth+1, root_target)
            need(prefix[2] is None, 'EARLIER_EVENT_IN_ISOLATION_PREFIX')
            rows.extend(prefix[0])
        bridge_tube = [hull(a, b) for a, b in zip(event_state, endpoint)]
        rows.append(dict(kind='FIRST_TOUCH_BRIDGE', begin=I(begin+left).exact(), end=I(begin+right).exact(),
                         control=control, start=encoded(free_flow(start, control, p, I(left))),
                         tube=encoded(bridge_tube), endpoint=encoded(endpoint), event=event,
                         postcontact_picard_image=encoded(transition['picard_image']),
                         postcontact_tube=encoded(transition['tube']),
                         old_rhs=encoded(old_rhs), new_rhs=encoded(new_rhs),
                         fixed_endpoint_defect=encoded(defect)))
        return rows, endpoint, event
    need(depth < 32 and h > EVENT_WIDTH, 'FIRST_TOUCH_OR_GRAZING_NOT_ISOLATED')
    first, middle, event = free_segment(start, control, p, c, motion, begin, h/2, depth+1, root_target)
    if event is not None: return first, middle, event
    second, end, event = free_segment(middle, control, p, c, motion, begin+h/2, h/2, depth+1, root_target)
    return first+second, end, event


def taylor_value(step, time):
    if step['exact_equilibrium']: return step['end']
    need(step['order'] > 1 and step['taylor_base'] is not None, 'ROOT_REQUIRES_VALIDATED_SMOOTH_TAYLOR_EXTENSION')
    time = interval(time)
    return [sum((coefficient*time**j for j, coefficient in enumerate(row)), I(0))+
            remainder*time**step['order']
            for row, remainder in zip(step['taylor_base'], step['taylor_remainder_coefficient'])]


def contact_row(x, control, begin, duration, step, active_feet, **extra):
    kind = 'CONTACT_EXACT_EQUILIBRIUM' if step['exact_equilibrium'] else 'CONTACT_VALIDATED_TAYLOR' if step['order'] > 1 else 'CONTACT_ALL_MODE_PICARD'
    return dict(kind=kind, begin=I(begin).exact(), end=I(begin+duration).exact(),
                control=control, start=encoded(x), endpoint=encoded(step['end']), tube=encoded(step['tube']),
                picard_image=encoded(step['picard_image']), remainder=encoded(step['remainder']),
                order=step['order'], modes=step['modes'], active_side_feet=active_feet,
                one_sided_mode_invariant_proven=bool(active_feet), **extra)


def retained_active_feet(tube, p, c, motion, active_feet):
    _, _, gaps, speeds = geometry(tube, p, motion)
    return [j for j in active_feet if not
            (gaps[j][2].hi > 0 and (-I(c[0])*gaps[j][2]-I(c[1])*speeds[j][2]).hi <= 0)]


def contact_segment(x, control, p, c, motion, begin, duration, active_feet=(), root_target=EVENT_WIDTH,
                    *, tighten_recontact_bracket=False, root_bracket=None):
    """先验证旧光滑延拓，再隔离下一下降事件并传播完整时间误差。

    单足回调从同一旧延拓证明严格异号，返回精确相对端点与含查询次数的证书。
    """
    check_deadline(); begin, h = fraction(begin), fraction(duration); active_feet = list(active_feet)
    need(0 < root_target <= EVENT_WIDTH, 'ROOT_TARGET_CANNOT_WIDEN_ORIGINAL_ACCEPTANCE')
    active_feet = retained_active_feet(x, p, c, motion, active_feet)
    modes = constrained_modes(x, control, p, c, motion, active_feet)
    if 'MIXED' in modes:
        step = validated_step(x, control, p, c, motion, h, active_feet)
        return [contact_row(x, control, begin, h, step, active_feet,
                            active_feet_after=retained_active_feet(step['tube'], p, c, motion, active_feet),
                            all_legal_modes_included=True)], step['end'], begin+h, None
    step = validated_step(x, control, p, c, motion, h, fixed_modes=modes)
    _, _, gaps, speeds = geometry(step['tube'], p, motion)
    _, _, end_gaps, _ = geometry(step['end'], p, motion)
    crossing = []; incompatible = False
    for j, mode in enumerate(modes):
        need(gaps[j][0].absolute().hi < fraction(p[29]) and gaps[j][1].absolute().hi < fraction(p[30]),
             'CONTACT_FOOTPRINT_BOUNDARY_NOT_ISOLATED')
        force = -I(c[0])*gaps[j][2]-I(c[1])*speeds[j][2]
        if mode == 'NONE':
            if gaps[j][2].lo > 0 or (speeds[j][2].hi < 0 and end_gaps[j][2].lo > 0): continue
            if speeds[j][2].hi < 0: crossing.append(j)
            else: incompatible = True
        elif mode in ('POSITIVE', 'ZERO'):
            gap_ok = mode == 'ZERO' or gaps[j][2].hi <= 0 or (j in active_feet and speeds[j][2].hi < 0)
            force_ok = force.lo >= 0 if mode == 'POSITIVE' else force.hi <= 0
            incompatible |= not gap_ok or not force_ok
    if incompatible:
        # Fn铰链/脱离等尚未固定的分支仍可用原全部模式包含；不强加光滑模式。
        step = validated_step(x, control, p, c, motion, h, active_feet)
        return [contact_row(x, control, begin, h, step, active_feet,
                            active_feet_after=retained_active_feet(step['tube'], p, c, motion, active_feet),
                            all_legal_modes_included=True)], step['end'], begin+h, None
    if not crossing:
        return [contact_row(x, control, begin, h, step, active_feet,
                            active_feet_after=retained_active_feet(step['tube'], p, c, motion, active_feet),
                            no_earlier_mode_event_proven=True)], step['end'], begin+h, None
    need(any(end_gaps[j][2].hi <= 0 for j in crossing), 'POSTCONTACT_FOOT_ROOT_NOT_BRACKETED')
    left, right = F(0), h
    iterations = 0; newton_isolation = None
    use_root_bracket = root_bracket is not None and len(crossing) == 1
    if use_root_bracket:
        check_deadline()
        bracket = root_bracket(step, modes, crossing, left, right)
        need(isinstance(bracket, tuple) and len(bracket) == 3, 'CONTACT_ROOT_BRACKET_INVALID')
        lo, hi, newton_isolation = bracket
        need(type(lo) is F and type(hi) is F and left <= lo < hi <= right and isinstance(newton_isolation, dict),
             'CONTACT_ROOT_BRACKET_INVALID')
        query_count = newton_isolation.get('query_count')
        need(type(query_count) is int and 0 < query_count < 128, 'REGISTERED_ROOT_ITERATION_LIMIT')
        span = I(begin+lo, begin+hi)
        need(span.hi-span.lo <= EVENT_WIDTH, 'INHERITED_ROOT_EXCEEDS_ORIGINAL_ACCEPTANCE_WIDTH')
        left, right = lo, hi
    while not use_root_bracket and right-left > root_target:
        check_deadline()
        iterations += 1; need(iterations < 128, 'REGISTERED_ROOT_ITERATION_LIMIT')
        mid = (left+right)/2
        _, _, middle_gaps, _ = geometry(taylor_value(step, I(mid)), p, motion)
        if all(middle_gaps[j][2].lo > 0 for j in crossing): left = mid
        elif any(middle_gaps[j][2].hi <= 0 for j in crossing): right = mid
        else:
            def values(time):
                return [geometry(taylor_value(step, time), p, motion)[2][j][2] for j in crossing]
            if tighten_recontact_bracket and iterations+2 < 128:
                # 未定中点不能移动端点。按固定顺序另找严格异号端点，保留整个继承根集合。
                previous = left, right
                for probe in ((left+mid)/2, (mid+right)/2):
                    if not left < probe < right:
                        continue
                    check_deadline(); iterations += 1
                    probe_gaps = values(I(probe))
                    if all(gap.lo > 0 for gap in probe_gaps): left = probe
                    elif any(gap.hi <= 0 for gap in probe_gaps): right = probe
                if (left, right) != previous:
                    continue
            newton_isolation = inherited_root_newton(values, [speeds[j][2] for j in crossing],
                [k for k, j in enumerate(crossing) if end_gaps[j][2].hi <= 0], left, right, root_target, iterations)
            break
    event_state = taylor_value(step, I(left, right))
    _, _, event_gaps, event_speeds = geometry(event_state, p, motion)
    feet = [j for j in crossing if event_gaps[j][2].lo <= 0 <= event_gaps[j][2].hi]
    need(feet and all(event_speeds[j][2].hi < 0 for j in feet), 'POSTCONTACT_ROOT_CLOSING_NOT_PROVEN')
    activated = feet if len(feet) == 1 else []
    active_feet = retained_active_feet(step['tube'], p, c, motion, active_feet)
    next_active = sorted(set(active_feet+activated))
    transition = validated_step(event_state, control, p, c, motion, right-left, active_feet=next_active)
    old_rhs, _ = contact_rhs(event_state, control, p, c, motion, modes)
    new_modes = constrained_modes(transition['tube'], control, p, c, motion, next_active)
    new_rhs, _ = contact_rhs(transition['tube'], control, p, c, motion, new_modes)
    defect = [new-old for new, old in zip(new_rhs, old_rhs)]
    endpoint = [value+I(0, right-left)*change for value, change in zip(taylor_value(step, I(right)), defect)]
    branches = [list(active_feet)+[foot for index, foot in enumerate(feet) if mask & (1 << index)]
                for mask in range(1, 1 << len(feet))]
    event = dict(time=I(begin+left, begin+right).exact(), right_exact=str(begin+right), feet=feet,
                 internal_root_target=str(root_target), target_reached=right-left <= root_target,
                 newton_isolation=newton_isolation,
                 activated_feet=activated, all_legal_active_foot_branches=branches,
                 state=encoded(event_state), gap_bounds=encoded([v[2] for v in event_gaps]),
                 closing_bounds=encoded([v[2] for v in event_speeds]), event_time_drift_propagated=True)
    rows = []
    if left:
        prefix = dict(step, end=taylor_value(step, I(left)))
        rows.append(contact_row(x, control, begin, left, prefix, active_feet,
                                no_earlier_mode_event_proven=True,
                                root_exclusion_end_gaps=encoded([v[2] for v in geometry(prefix['end'], p, motion)[2]])))
    rows.append(dict(kind='CONTACT_MODE_EVENT_BRIDGE', begin=I(begin+left).exact(), end=I(begin+right).exact(),
                     control=control, start=encoded(taylor_value(step, I(left))), endpoint=encoded(endpoint),
                     tube=encoded([hull(a, b) for a, b in zip(event_state, transition['tube'])]),
                     event=event, active_side_feet=next_active, postcontact_tube=encoded(transition['tube']),
                     active_feet_after=retained_active_feet(transition['tube'], p, c, motion, next_active),
                     postcontact_picard_image=encoded(transition['picard_image']),
                     old_rhs=encoded(old_rhs), new_rhs=encoded(new_rhs), fixed_endpoint_defect=encoded(defect)))
    return rows, endpoint, begin+right, event


def validate_packet(packet):
    need(packet['schema'] == 'observed_static_continuous_input_v1', 'WRONG_CONTINUOUS_PACKET_SCHEMA')
    need(len(packet['case_identity']) == 64 and all(v in '0123456789abcdef' for v in packet['case_identity']), 'INVALID_CASE_IDENTITY')
    need(packet['initial_set_semantics'] == 'FROZEN_SYNTHETIC_POINT_NORMALIZED_QUATERNION', 'UNPROVEN_OR_CHANGED_INITIAL_SET')
    need(len(packet['initial']) == 13 and len(packet['physical']) == 33 and len(packet['contact']) == 5,
         'INVALID_MODEL_DIMENSION')
    need(packet['motion']['mode'] == 0 and len(packet['motion']['origin']) == 3, 'ONLY_ORIGINAL_STATIC_PLANT')
    for value in packet['initial']+packet['physical']+packet['contact']+packet['motion']['origin']: fraction(value)
    need(all(packet['physical'][j] > 0 for j in [0, 1, 2, 3, 4, 29, 30]) and
         all(packet['contact'][j] > 0 for j in [0, 1, 3, 4]) and packet['contact'][2] >= 0, 'INVALID_PHYSICAL_MODEL')
    cursor = fraction(packet['origin'])
    need(packet['holds'], 'NO_ACTUAL_COMMANDS')
    for hold in packet['holds']:
        need(fraction(hold['begin']) == cursor and fraction(hold['end']) > cursor, 'ACTUAL_COMMAND_GAP_OR_OVERLAP')
        u = hold['control']
        need(len(u) == 4 and 0 <= fraction(u[0]) <= 30 and all(abs(fraction(v)) <= F(3, 2) for v in u[1:]), 'INVALID_ACTUAL_CONTROL')
        cursor = fraction(hold['end'])
    need(cursor == fraction(packet['end']), 'INCOMPLETE_ACTUAL_COMMAND_COVERAGE')


def trajectory(packet):
    """从冻结原初态和完整实际ZOH命令构造可重算全程包含，失败保留定量部分。"""
    result = dict(schema='observed_static_full_trajectory_proof_v1', case_identity=packet.get('case_identity'),
                  packet_sha256=digest(packet), settings=settings(), segments=[], events=[],
                  full_model_trajectory_enclosure_proven=False, mode_events=[],
                  initial_set_semantics=packet.get('initial_set_semantics'),
                  source_uncertainty_set_included=False, feedback_reexecution_proven=False)
    cursor = fraction(packet.get('origin', 0)); x = []
    try:
        check_deadline()
        validate_packet(packet)
        x = list(map(I, packet['initial']))
        x[6:10] = normalize(x[6:10])
        result['normalized_initial_enclosure'] = encoded(x)
        contacted = packet.get('initial_contacted', False); active_feet = []
        need(type(contacted) is bool, 'INVALID_INITIAL_CONTACT_HISTORY')
        for index, hold in enumerate(packet['holds']):
            stop = fraction(hold['end']); u = hold['control']
            while cursor < stop:
                check_deadline()
                need(len(result['segments']) < MAX_STEPS, 'REGISTERED_SEGMENT_LIMIT')
                if not contacted:
                    h = min(stop-cursor, F(1, 20))
                    rows, x, event = free_segment(x, u, packet['physical'], packet['contact'], packet['motion'], cursor, h)
                    for row in rows: row['hold_index'] = index
                    result['segments'].extend(rows)
                    if event is None: cursor += h
                    else:
                        result['events'].append(event); contacted = True
                        active_feet = event['activated_feet']
                        cursor = fraction(event['right_exact'])
                else:
                    rhs, modes = contact_rhs(x, u, packet['physical'], packet['contact'], packet['motion'])
                    constant = all(v.lo == v.hi for v in x) and all(v.lo == v.hi == 0 for v in rhs) and 'MIXED' not in modes
                    h = stop-cursor if constant else min(stop-cursor, MAX_STEP)
                    rows, x, next_time, mode_event = contact_segment(x, u, packet['physical'],
                        packet['contact'], packet['motion'], cursor, h, active_feet)
                    for row in rows: row['hold_index'] = index
                    result['segments'].extend(rows); cursor = next_time
                    active_feet = rows[-1]['active_feet_after']
                    if mode_event is not None:
                        result['mode_events'].append(mode_event)
                need(all(v.hi-v.lo <= MAX_WIDTH for v in x), 'REGISTERED_WIDTH_LIMIT')
        need(cursor == fraction(packet['end']), 'FULL_INTERVAL_NOT_COVERED')
        result.update(full_model_trajectory_enclosure_proven=True, reason='CONTINUOUS_FIXED_ACTUAL_COMMAND_POINT_INITIAL_MODEL_TRAJECTORY_INCLUDED')
    except (Rejected, KeyError, TypeError) as error:
        result['reason'] = str(error)
    result.update(proven_through=I(cursor).exact(), final_enclosure=encoded(x),
                  component_widths=[str(v.hi-v.lo) for v in x],
                  reader_sha256=READER_SHA256,
                  dyadic_arithmetic_sha256=DYADIC_SHA256,
                  independent_original_math_sha256=hashlib.sha256(Path(original.__file__).read_bytes()).hexdigest())
    result['proof_sha256'] = digest(result)
    return result


def verify_trajectory(packet, candidate):
    """全部区间和严格余项从原packet重算，拒绝布尔位/删段/异case伪造。"""
    if candidate.get('method') == 'VALIDATED_LINEAR_DEFECT_QR':
        import validated_defect_reference as defect
        return defect.verify_trajectory(packet, candidate)
    exact = trajectory(packet)
    require_same_proof(candidate, exact, 'CONTINUOUS_PROOF_RECOMPUTATION_MISMATCH')
    return exact['full_model_trajectory_enclosure_proven']


def packet_from_case(case, case_identity):
    """直接保留原实际命令覆盖和完整原始steps身份；不假定日志数值轨迹精确。"""
    case = Path(case); name = 'method_3_scene_0'
    input_path = case/(name+'_contact_input.json'); steps_path = case/(name+'_contact_steps.jsonl')
    data = json.loads(input_path.read_text())
    summary = json.loads((case/(name+'_contact_summary.json')).read_text())
    holds = []; count = 0
    with steps_path.open() as stream:
        for line in stream:
            row = json.loads(line); need(row['ok'] and not row['failure'], 'FAILED_ACTUAL_MACRO_STEP')
            if holds and holds[-1]['end'] == row['a'] and holds[-1]['control'] == row['u']:
                holds[-1]['end'] = row['b']
            else: holds.append(dict(begin=row['a'], end=row['b'], control=row['u']))
            count += 1
    need(count == summary['actual_steps'], 'RAW_MACRO_STEP_COUNT_MISMATCH')
    return dict(schema='observed_static_continuous_input_v1', case_identity=case_identity,
                initial=data['initial'], physical=data['physical'], contact=data['contact'], motion=data['motion'],
                origin=data['time_origin'], end=summary['end_time'], capture=summary['capture_Tc'],
                initial_contacted=False, initial_set_semantics='FROZEN_SYNTHETIC_POINT_NORMALIZED_QUATERNION',
                holds=holds, raw_macro_steps=count,
                actual_input_sha256=hashlib.sha256(input_path.read_bytes()).hexdigest(),
                raw_actual_steps_sha256=hashlib.sha256(steps_path.read_bytes()).hexdigest())


def main():
    import proof_io
    parser = argparse.ArgumentParser()
    parser.add_argument('--packet', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = trajectory(proof_io.read_json(args.packet))
    proof_io.write_json(args.output, result)


if __name__ == '__main__': main()
