"""固定原RHS的有向Jacobian、已登记线性缺陷坐标与完整独立重放。"""
from fractions import Fraction as F
import argparse
import base64
from bisect import bisect_right
import gzip
import hashlib
import io
import json
import math
from pathlib import Path

import continuous_trajectory_reference as core

I, need = core.I, core.need
INTERNAL_ROOT_TARGET = F(1, 10**20)
CENTER_SPLITS = 8
ROOT_ITERATIONS = 128
PICARD_ITERATIONS = 18
PROOF_PAYLOAD_CAP = 512*2**20
PACKED_ROW_FIELDS = ('defect_evidence', 'center_event', 'input_coordinate_frame',
                     'shared_event_time_frame', 'root_affine_endpoint_signs')
STATE_SCALE = [F(1, 1000)]*3+[F(1, 10)]*3+[F(1, 1000)]*4+[F(1)]*3
READER_SHA256 = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


class Dual:
    """值和全部一阶偏导均为原112bit有向区间；无数值差分。"""
    __slots__ = ('value', 'derivatives')

    def __init__(self, value, derivatives):
        self.value = core.interval(value)
        self.derivatives = list(map(core.interval, derivatives))

    def coerce(self, value):
        return value if isinstance(value, Dual) else Dual(value, [I(0)]*len(self.derivatives))

    def __add__(self, value):
        b = self.coerce(value)
        return Dual(self.value+b.value, [a+d for a, d in zip(self.derivatives, b.derivatives)])
    __radd__ = __add__

    def __neg__(self): return Dual(-self.value, [-v for v in self.derivatives])
    def __sub__(self, value): return self+-self.coerce(value)
    def __rsub__(self, value): return -self+value

    def __mul__(self, value):
        b = self.coerce(value)
        return Dual(self.value*b.value, [a*b.value+self.value*d for a, d in zip(self.derivatives, b.derivatives)])
    __rmul__ = __mul__

    def __truediv__(self, value):
        b = self.coerce(value)
        denominator = b.value.square()
        return Dual(self.value/b.value, [(a*b.value-self.value*d)/denominator for a, d in zip(self.derivatives, b.derivatives)])
    def __rtruediv__(self, value): return self.coerce(value)/self

    def square(self): return Dual(self.value.square(), [2*self.value*d for d in self.derivatives])
    def sqrt(self):
        root = self.value.sqrt()
        need(root.lo > 0, 'AD_SQRT_NOT_LOCALLY_LIPSCHITZ')
        return Dual(root, [d/(2*root) for d in self.derivatives])

    def positive_part(self):
        value = I(max(F(0), self.value.lo), max(F(0), self.value.hi))
        slope = I(0) if self.value.hi < 0 else I(1) if self.value.lo > 0 else I(0, 1)
        return Dual(value, [slope*d for d in self.derivatives])


def checked_inactive_side(foot, tube_gap, endpoint_gap, tube_gap_dot):
    """全合法分支端点为正且整tube严格下降，证明真实解整段严格未触。"""
    need(endpoint_gap.lo > 0, 'INACTIVE_SIDE_ENDPOINT_NOT_STRICTLY_POSITIVE')
    need(tube_gap_dot.hi < 0, 'INACTIVE_SIDE_CLOSING_NOT_STRICT')
    return dict(foot=foot, tube_gap=tube_gap, endpoint_gap=endpoint_gap, tube_gap_dot=tube_gap_dot)


def inactive_side_domains(propagation, physical, motion):
    """仅消费未预置NONE的原全分支传播；不使用no-earlier布尔标签。"""
    need('tube' in propagation and 'end' in propagation, 'INACTIVE_SIDE_MISSING_VALIDATED_ENDPOINT')
    _, _, gaps, speeds = core.geometry(propagation['tube'], physical, motion)
    _, _, ends, _ = core.geometry(propagation['end'], physical, motion)
    return [checked_inactive_side(j, gap[2], end[2], speed[2])
        for j, (gap, end, speed) in enumerate(zip(gaps, ends, speeds))
        if gap[2].lo <= 0 < gap[2].hi and end[2].lo > 0 and speed[2].hi < 0]


def lipschitz_modes(x, p, c, motion, active_feet=(), inactive_domains=()):
    """仅Fn连续铰链可用广义导数；gap/footprint力跳变保留独立事件要求。"""
    _, _, gaps, speeds = core.geometry(x, p, motion)
    modes = []
    for j, (rho, speed) in enumerate(zip(gaps, speeds)):
        side = next((entry for entry in inactive_domains if entry['foot'] == j), None)
        if side is not None:
            checked_inactive_side(j, rho[2], side['endpoint_gap'], speed[2])
            need(side['tube_gap'].exact() == rho[2].exact() and
                 side['tube_gap_dot'].exact() == speed[2].exact(), 'INACTIVE_SIDE_NOT_BOUND_TO_ACTUAL_TUBE')
            modes.append('NONE'); continue
        force = -I(c[0])*rho[2]-I(c[1])*speed[2]
        if force.hi <= 0:
            modes.append('ZERO'); continue
        if rho[0].absolute().lo > F(p[29]) or rho[1].absolute().lo > F(p[30]):
            modes.append('NONE'); continue
        need(rho[0].absolute().hi < F(p[29]) and rho[1].absolute().hi < F(p[30]),
             'NONLIPSCHITZ_FOOTPRINT_BOUNDARY')
        if rho[2].lo > 0:
            modes.append('NONE'); continue
        active = rho[2].hi <= 0 or (j in active_feet and rho[2].lo <= 0 and speed[2].hi < 0)
        need(active, 'NONLIPSCHITZ_GAP_ACTIVATION')
        modes.append('POSITIVE' if force.lo >= 0 else 'CLAMP')
    return modes


def jacobian_box(x, control, physical, contact, motion, active_feet=()):
    """对原13D方程逐运算AD；只有已证明的Lipschitz模式域可返回Jacobian。"""
    core.check_deadline()
    x = list(map(core.interval, x)); n = len(x)
    need(n == 13, 'AD_ORIGINAL_STATE_DIMENSION')
    modes = lipschitz_modes(x, physical, contact, motion, active_feet)
    values, jacobian = _extension_jacobian(x, control, physical, contact, motion, modes)
    return values, jacobian, modes


def _extension_jacobian(x, control, physical, contact, motion, modes):
    n = len(x)
    variables = [Dual(value, [I(int(j == k)) for k in range(n)]) for j, value in enumerate(x)]
    derivatives, _ = core.contact_rhs(variables, control, physical, contact, motion, modes)
    return [v.value for v in derivatives], [v.derivatives for v in derivatives]


def midpoint(value):
    return I(core.lower((value.lo+value.hi)/2))


def polynomial_value(polynomial, time, derivative=0):
    """精确选定的中心多项式及其归一化导数，不重置真实状态。"""
    t = core.interval(time)
    return [sum((row[k]*math.comb(k, derivative)*t**(k-derivative)
                 for k in range(derivative, len(row))), I(0)) for row in polynomial]


def center_polynomial(center, control, physical, contact, motion, modes):
    need(all(v.lo == v.hi for v in center), 'CENTER_MUST_BE_EXACT_DYADIC_POINT')
    need(all(m in ['NONE', 'ZERO', 'POSITIVE'] for m in modes), 'CENTER_SMOOTH_EXTENSION_REQUIRED')
    return [[midpoint(v) for v in row] for row in core.coefficients(center, control,
        physical, contact, motion, modes, core.ORDER-1)]


def smooth_residual(polynomial, duration, control, physical, contact, motion, modes):
    """F_ext(z)-z'的有向Taylor余项；不对整个中心运动直接区间相减。"""
    h = F(duration); order = core.ORDER; t = I(0, h)
    at_zero = [core.Jet(row+[I(0)]*(order+1-len(row))) for row in polynomial]
    rhs, _ = core.contact_rhs(at_zero, control, physical, contact, motion, modes)
    shifted = [polynomial_value(polynomial, t, j) for j in range(order+1)]
    at_any = [core.Jet([shifted[k][j] for k in range(order+1)]) for j in range(13)]
    remainder_rhs, _ = core.contact_rhs(at_any, control, physical, contact, motion, modes)
    residual = []; coefficients = []
    for j, row in enumerate(polynomial):
        terms = [rhs[j].c[k]-(k+1)*row[k+1] if k+1 < len(row) else rhs[j].c[k]
                 for k in range(order)]
        remainder = remainder_rhs[j].c[order]
        residual.append(sum((value*t**k for k, value in enumerate(terms)), I(0))+remainder*t**order)
        coefficients.append(terms)
    return residual, dict(derivative_order=order, residual_coefficients=coefficients,
                          derivative_remainder=[v.c[order] for v in remainder_rhs])


def center_force(polynomial, time, foot, physical, contact, motion):
    state = polynomial_value(polynomial, time)
    _, _, rho, speed = core.geometry(state, physical, motion)
    return -I(contact[0])*rho[foot][2]-I(contact[1])*speed[foot][2]


def center_force_derivative(polynomial, time, foot, physical, contact, motion):
    state = polynomial_value(polynomial, time)
    variables = [Dual(value, [I(int(j == k)) for k in range(13)]) for j, value in enumerate(state)]
    _, _, rho, speed = core.geometry(variables, physical, motion)
    force = -I(contact[0])*rho[foot][2]-I(contact[1])*speed[foot][2]
    return core.dot(force.derivatives, polynomial_value(polynomial, time, 1))


def center_fn_root(polynomial, duration, foot, physical, contact, motion):
    """中心曲线Fn铰链的根，不把它宣称为全部真实轨迹的事件时刻。"""
    left, right = F(0), F(duration)
    derivative = center_force_derivative(polynomial, I(left, right), foot, physical, contact, motion)
    need(derivative.lo > 0 or derivative.hi < 0, 'CENTER_FORCE_ROOT_NOT_BRACKETED_OR_MONOTONE')
    start = center_force(polynomial, I(left), foot, physical, contact, motion)
    end = center_force(polynomial, I(right), foot, physical, contact, motion)
    potential = start.lo <= 0 <= start.hi
    if potential:
        candidate = -start/derivative
        left, right = max(F(0), candidate.lo), min(right, candidate.hi)
        need(left <= right, 'CENTER_FORCE_ROOT_NOT_BRACKETED')
    need((start.hi < 0 and end.lo > 0) or (start.lo > 0 and end.hi < 0),
         'CENTER_FORCE_ROOT_NOT_BRACKETED') if not potential else None
    for iteration in range(ROOT_ITERATIONS):
        core.check_deadline()
        if right-left <= INTERNAL_ROOT_TARGET:
            return dict(time=I(left, right), foot=foot, iterations=iteration,
                        derivative=derivative, potential_root_only=potential,
                        center_only_not_physical_event=True)
        middle = (left+right)/2
        value = center_force(polynomial, I(middle), foot, physical, contact, motion)
        candidate = I(middle)-value/derivative
        next_left, next_right = max(left, candidate.lo), min(right, candidate.hi)
        need(next_left <= next_right, 'CENTER_FORCE_NEWTON_EMPTY')
        if next_right-next_left < (right-left)*F(3, 4): left, right = next_left, next_right
        elif value.hi < 0: left, right = (middle, right) if derivative.lo > 0 else (left, middle)
        elif value.lo > 0: left, right = (left, middle) if derivative.lo > 0 else (middle, right)
        else: raise core.Rejected('CENTER_FORCE_ROOT_INHERITED_ROUNDING_LIMIT')
    raise core.Rejected('CENTER_FORCE_ROOT_ITERATION_LIMIT')


def center_force_guard(polynomial, duration, foot, physical, contact, motion):
    value = center_force(polynomial, I(0, duration), foot, physical, contact, motion)
    if value.lo >= 0: return dict(sign=1, range=value, root=None)
    if value.hi <= 0: return dict(sign=-1, range=value, root=None)
    derivative = center_force_derivative(polynomial, I(0, duration), foot, physical, contact, motion)
    need(derivative.lo > 0 or derivative.hi < 0, 'CENTER_FORCE_ROOT_NOT_BRACKETED_OR_MONOTONE')
    start = center_force(polynomial, I(0), foot, physical, contact, motion)
    end = center_force(polynomial, I(duration), foot, physical, contact, motion)
    if start.lo > 0 and end.lo > 0: return dict(sign=1, range=value, derivative=derivative, root=None)
    if start.hi < 0 and end.hi < 0: return dict(sign=-1, range=value, derivative=derivative, root=None)
    return dict(sign=0, range=value, derivative=derivative,
                root=center_fn_root(polynomial, duration, foot, physical, contact, motion))


def matmul(a, b):
    return [[core.dot(row, column) for column in zip(*b)] for row in a]


def identity(n):
    return [[I(int(j == k)) for k in range(n)] for j in range(n)]


def defect_picard(radius, a, inverse_a, jacobian, j0, delta, duration):
    """严格验证r'=A^-1[(J-J0)Ar+delta]，先相减再作有向矩阵运算。"""
    h = F(duration)
    difference = [[v-w for v, w in zip(row, old)] for row, old in zip(jacobian, j0)]
    coefficient = matmul(matmul(inverse_a, difference), a)
    forcing = core.matrix(inverse_a, delta)
    initial = [v+g for v, g in zip(core.matrix(coefficient, radius), forcing)]
    tube = []
    for value, derivative in zip(radius, initial):
        image = core.hull(value, value+I(0, h)*derivative)
        pad = max(F(1, 2**90), (image.hi-image.lo)/4, core.magnitude(derivative)*h/8)
        tube.append(I(image.lo-pad, image.hi+pad))
    for iteration in range(PICARD_ITERATIONS):
        core.check_deadline()
        rhs = [v+g for v, g in zip(core.matrix(coefficient, tube), forcing)]
        image = [v+I(0, h)*d for v, d in zip(radius, rhs)]
        if all(y.interior_contains(z) for y, z in zip(tube, image)):
            return dict(endpoint=[v+h*d for v, d in zip(radius, rhs)], tube=tube,
                        picard_image=image, coefficient=coefficient, forcing=forcing, iterations=iteration+1)
        tube = [I(min(y.lo, z.lo)-(z.hi-z.lo)/4-F(1, 2**90),
                  max(y.hi, z.hi)+(z.hi-z.lo)/4+F(1, 2**90)) for y, z in zip(tube, image)]
    raise core.Rejected('DEFECT_COORDINATE_PICARD_FAILED')


def clamp_residual(state, control, physical, contact, motion, center_modes, active_modes, guards=None):
    """原Fn截断相对中心光滑延拓的精确力差；共同的运动/servo/gyro代数消去。"""
    p, c = list(map(I, physical)), list(map(I, contact))
    arms, rotation, rho, speed = core.geometry(state, physical, motion)
    forces = []
    for j, mode in enumerate(center_modes):
        if active_modes[j] == 'NONE':
            need(mode == 'NONE', 'CENTER_INACTIVE_EXTENSION_MISMATCH'); difference = I(0)
        elif guards is not None and ((mode == 'POSITIVE' and guards[j]['sign'] == 1) or
                                     (mode == 'ZERO' and guards[j]['sign'] == -1)):
            difference = I(0)
        else:
            force = -c[0]*rho[j][2]-c[1]*speed[j][2]
            value = -force if mode == 'POSITIVE' else force
            difference = I(max(F(0), value.lo), max(F(0), value.hi))
        denominator = core.root(core.square(speed[j][0])+core.square(speed[j][1])+core.square(c[3]))
        forces.append([-c[2]*difference*speed[j][0]/denominator,
                       c[2]*difference*speed[j][1]/denominator, -difference])
    inertia = [[p[2], p[5], p[6]], [p[5], p[3], p[7]], [p[6], p[7], p[4]]]
    torques = [core.cross(arm, core.matrix(core.transpose(rotation), force)) for arm, force in zip(arms, forces)]
    angular = core.matrix(core.inverse3(inertia), [sum(t[j] for t in torques) for j in range(3)])
    return [I(0)]*3+[sum(force[j] for force in forces)/p[0] for j in range(3)]+[I(0)]*4+angular


def physical_box(frame):
    return [c+I(s)*v for c, s, v in zip(frame['center'], STATE_SCALE,
        core.matrix(frame['basis'], frame['coordinates']))]


def enclose_physical_box(values):
    values = list(map(core.interval, values))
    center = [midpoint(v) for v in values]
    return dict(center=center, basis=identity(13),
                coordinates=[(v-c)/I(s) for v, c, s in zip(values, center, STATE_SCALE)])


def prepare_contact_step(frame, control, physical, contact, motion, duration, active_feet=()):
    """先独立构造物理tube与缺陷；试探中心分界不生成未保留的QR建议。"""
    h = F(duration); need(0 < h <= core.MAX_STEP, 'DEFECT_REGISTERED_STEP_LIMIT')
    core.check_deadline()
    x = physical_box(frame)
    original_tube = core.validated_step(x, control, physical, contact, motion, h, active_feet)
    inactive_domains = inactive_side_domains(original_tube, physical, motion)
    active_modes = lipschitz_modes(original_tube['tube'], physical, contact, motion, active_feet, inactive_domains)
    _, _, rho, speed = core.geometry(frame['center'], physical, motion)
    center_modes = ['NONE' if mode == 'NONE' else 'POSITIVE' if
        (-I(contact[0])*rho[j][2]-I(contact[1])*speed[j][2]).lo >= 0 else 'ZERO'
        for j, mode in enumerate(active_modes)]
    polynomial = center_polynomial(frame['center'], control, physical, contact, motion, center_modes)
    ztube = polynomial_value(polynomial, I(0, h))
    guards = [dict(sign=0, root=None) if mode == 'NONE' else
              center_force_guard(polynomial, h, j, physical, contact, motion)
              for j, mode in enumerate(active_modes)]
    residual, residual_evidence = smooth_residual(polynomial, h, control, physical, contact, motion, center_modes)
    correction = clamp_residual(ztube, control, physical, contact, motion, center_modes, active_modes, guards)
    delta = [(v+w)/I(s) for v, w, s in zip(residual, correction, STATE_SCALE)]
    jacobian_domain = [core.hull(a, b) for a, b in zip(original_tube['tube'], ztube)]
    extensions = ['NONE' if mode == 'NONE' else 'CLAMP' for mode in active_modes]
    _, physical_jacobian = _extension_jacobian(jacobian_domain, control, physical, contact, motion, extensions)
    jacobian = [[v*I(STATE_SCALE[k])/I(STATE_SCALE[j]) for k, v in enumerate(row)]
                for j, row in enumerate(physical_jacobian)]
    j0 = [[midpoint(v) for v in row] for row in jacobian]
    return dict(duration=h, physical_tube=original_tube['tube'],
        original_picard_image=original_tube['picard_image'], active_modes=active_modes,
        center_modes=center_modes, polynomial=polynomial, center_residual=residual_evidence,
        center_force_guards=guards, clamp_residual=correction, scaled_delta=delta,
        scaled_jacobian=jacobian, j0=j0, inactive_side_domains=inactive_domains)


def finish_contact_step(frame, prepared, suggestions=None, *, zero_force_midpoint=False, fixed_force_midpoint=False):
    """保存的点矩阵只作建议；全部逆残差、指数和坐标包含重新有向核验。"""
    import validated_matrix as matrices
    h, j0 = prepared['duration'], prepared['j0']
    jacobian, delta = prepared['scaled_jacobian'], prepared['scaled_delta']
    try:
        exponent = matrices.exp_pair(j0, I(0, h), I)
        inverse_candidate = None if suggestions is None else suggestions['inverse_basis']['certificate']['candidate']
        inverse_basis = matrices.checked_inverse(frame['basis'], I, candidate=inverse_candidate)
        a = matmul(exponent['forward'], frame['basis'])
        inverse_a = matmul(inverse_basis['inverse'], exponent['inverse'])
        coordinates = defect_picard(frame['coordinates'], a, inverse_a, jacobian, j0, delta, h)
        endpoint_exponent = matrices.exp_pair(j0, I(h), I)
        endpoint_a = matmul(endpoint_exponent['forward'], frame['basis'])
        proposed_frame = None if suggestions is None else suggestions['change_frame']['frame']
        proposed_inverse = None if suggestions is None else suggestions['change_frame']['certificate']['inverse']['candidate']
        modes = prepared['active_modes']
        keep_fixed = fixed_force_midpoint and all(mode in ('ZERO', 'NONE', 'POSITIVE') for mode in modes)
        keep_zero = zero_force_midpoint and all(mode in ('ZERO', 'NONE') for mode in modes)
        if len(modes) == 4 and (keep_fixed or keep_zero):
            # 端点流中点保留已验证的关联，仍逐段验证逆矩阵和坐标包含。
            expected_frame = [[midpoint(value) for value in row] for row in endpoint_a]
            need(proposed_frame is None or matrices.encoded(proposed_frame) == matrices.encoded(expected_frame),
                 'FIXED_FORCE_FRAME_MISMATCH' if keep_fixed else 'ZERO_FORCE_FRAME_MISMATCH')
            proposed_frame = expected_frame
        changed = matrices.reframe(endpoint_a, coordinates['endpoint'], I,
                                   frame=proposed_frame, inverse_candidate=proposed_inverse)
    except matrices.MatrixRejected as error:
        raise core.Rejected(str(error)) from error
    zend = polynomial_value(prepared['polynomial'], I(h)); center = [midpoint(v) for v in zend]
    center_rounding = [(v-c)/I(s) for v, c, s in zip(zend, center, STATE_SCALE)]
    radius = [v+w for v, w in zip(changed['coordinates'], core.matrix(changed['inverse_frame'], center_rounding))]
    output_frame = dict(center=center, basis=changed['frame'], coordinates=radius)
    return dict(prepared, frame=output_frame,
        exponent=exponent, endpoint_exponent=endpoint_exponent, inverse_basis=inverse_basis,
        coordinate_proof=coordinates, change_frame=changed, center_rounding=center_rounding,
        actual_event_isolation_replaced=False)


def contact_defect_step(frame, control, physical, contact, motion, duration, active_feet=(), suggestions=None,
                        *, zero_force_midpoint=False, fixed_force_midpoint=False):
    """原物理Picard先包含真实解，线性缺陷坐标再保留其有符号状态关联。"""
    prepared = prepare_contact_step(frame, control, physical, contact, motion, duration, active_feet)
    return finish_contact_step(frame, prepared, suggestions, zero_force_midpoint=zero_force_midpoint,
                               fixed_force_midpoint=fixed_force_midpoint)


def verify_contact_defect_step(frame, control, physical, contact, motion, duration, candidate, active_feet=()):
    """逐项重算所有包含；框架/逆候选只作已验证建议，不重做浮点QR。"""
    import validated_matrix as matrices
    candidate = matrices.decoded(candidate, I)
    expected = contact_defect_step(frame, control, physical, contact, motion, duration, active_feet,
                                    suggestions=candidate)
    need(matrices.encoded(expected) == matrices.encoded(candidate), 'DEFECT_PROOF_RECOMPUTATION_MISMATCH')
    return True


def contact_defect_segment(frame, control, physical, contact, motion, begin, duration, active_feet=(), saved=None,
                           *, zero_force_midpoint=False, fixed_force_midpoint=False):
    """Fn中心分界只切验证段；所有实际状态关联跨子段/控制hold连续保留。"""
    cursor, stop = F(begin), F(begin)+F(duration); rows = []; splits = 0
    while cursor < stop:
        core.check_deadline()
        h = stop-cursor
        prepared = prepare_contact_step(frame, control, physical, contact, motion, h, active_feet)
        roots = [g['root'] for g in prepared['center_force_guards'] if g['root'] is not None]
        root = min(roots, key=lambda e:e['time'].hi) if roots else None
        parts = []
        if root is not None and h > INTERNAL_ROOT_TARGET:
            splits += 1; need(splits <= CENTER_SPLITS, 'REGISTERED_CENTER_SPLIT_LIMIT')
            left, right = root['time'].lo, root['time'].hi
            if left > 0:
                prefix = contact_defect_step(frame, control, physical, contact, motion, left, active_feet,
                    suggestions=saved(cursor, cursor+left) if saved else None, zero_force_midpoint=zero_force_midpoint,
                    fixed_force_midpoint=fixed_force_midpoint)
                parts.append((left, prefix, None, active_feet)); frame = prefix['frame']
                active_feet = core.retained_active_feet(prefix['physical_tube'], physical, contact, motion, active_feet)
            bridge_h = min(h-left, max(right-left, INTERNAL_ROOT_TARGET))
            need(bridge_h > 0, 'CENTER_ROOT_ZERO_DURATION_BRIDGE')
            bridge_begin = cursor+left
            bridge = contact_defect_step(frame, control, physical, contact, motion, bridge_h, active_feet,
                suggestions=saved(bridge_begin, bridge_begin+bridge_h) if saved else None,
                zero_force_midpoint=zero_force_midpoint, fixed_force_midpoint=fixed_force_midpoint)
            parts.append((bridge_h, bridge, root, active_feet))
        else:
            step = finish_contact_step(frame, prepared, saved(cursor, cursor+h) if saved else None,
                                       zero_force_midpoint=zero_force_midpoint, fixed_force_midpoint=fixed_force_midpoint)
            parts.append((h, step, None, active_feet))
        for length, proved, event, active_before in parts:
            active_after = core.retained_active_feet(proved['physical_tube'], physical, contact, motion, active_before)
            rows.append(dict(begin=cursor, end=cursor+length, proof=proved, center_event=event,
                             active_feet=active_before, active_feet_after=active_after))
            cursor += length; frame = proved['frame']; active_feet = active_after
    return rows, frame, active_feet


def packed_evidence(value):
    """每段完整矩阵证据无损压缩，避免在RAM累计数GB解码后的I对象。"""
    import validated_matrix as matrices
    raw = json.dumps(matrices.encoded(value), sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    need(len(raw) <= 2**20, 'DEFECT_RECORD_RESOURCE_LIMIT')
    compressed = gzip.compress(raw, compresslevel=6, mtime=0)
    return dict(codec='GZIP6_CANONICAL_JSON_V1', uncompressed_bytes=len(raw),
                uncompressed_sha256=hashlib.sha256(raw).hexdigest(),
                payload=base64.b64encode(compressed).decode('ascii'))


def _uncompressed_evidence(value):
    import proof_integer_codec as integer
    codec, size, payload = value['codec'], value['uncompressed_bytes'], value['payload']
    legacy = codec == 'GZIP6_CANONICAL_JSON_V1'
    need((legacy or codec == integer.CODEC) and type(size) is int and 0 < size <= 2**20 and
         isinstance(payload, (str, bytes)) and len(payload) <= 4*((integer.MAX_COMPRESSED_BYTES+2)//3),
         'DEFECT_RECORD_CODEC_OR_RESOURCE_LIMIT')
    try:
        compressed = base64.b64decode(payload, validate=True)
    except (ValueError, TypeError) as error:
        raise core.Rejected('DEFECT_RECORD_INVALID') from error
    need(0 < len(compressed) <= integer.MAX_COMPRESSED_BYTES, 'DEFECT_RECORD_CODEC_OR_RESOURCE_LIMIT')
    try:
        if legacy:
            with gzip.GzipFile(fileobj=io.BytesIO(compressed), mode='rb') as stream:
                raw = stream.read(2**20+1)
        else:
            raw = integer.decompress(compressed)
        need(len(raw) == size and hashlib.sha256(raw).hexdigest() == value['uncompressed_sha256'],
             'DEFECT_RECORD_LOSSLESS_IDENTITY')
        return raw
    except (OSError, EOFError, ValueError, TypeError) as error:
        raise core.Rejected('DEFECT_RECORD_INVALID') from error


def unpacked_evidence(value):
    import validated_matrix as matrices
    raw = _uncompressed_evidence(value)
    try:
        return matrices.decoded(json.loads(raw), I)
    except (ValueError, TypeError) as error:
        raise core.Rejected('DEFECT_RECORD_INVALID') from error


def compact_evidence(value):
    """保留原始数学证书的字节身份，只改变其存储表示。"""
    import proof_integer_codec as integer
    compressed = integer.compress(_uncompressed_evidence(value))
    return dict(value, codec=integer.CODEC, payload=base64.b64encode(compressed).decode('ascii'))


def point_enclosure(record, lo, hi):
    """由已核整段坐标导数界查询时刻集合，不把旋转坐标先折回物理轴箱。"""
    import validated_matrix as matrices
    data = unpacked_evidence(record['defect_evidence'])
    frame, proof = data['input_frame'], data['proof']
    lo, hi = F(lo), F(hi)
    need(0 <= lo <= hi <= F(proof['duration']), 'DEFECT_QUERY_OUTSIDE_PROVEN_SEGMENT')
    if lo == hi == 0: return physical_box(frame)
    if lo == hi == F(proof['duration']): return physical_box(proof['frame'])
    coordinates = proof['coordinate_proof']
    rhs = [v+g for v, g in zip(core.matrix(coordinates['coefficient'], coordinates['tube']),
                               coordinates['forcing'])]
    radius = [r+I(lo, hi)*d for r, d in zip(frame['coordinates'], rhs)]
    exponent = matrices.exp_pair(proof['j0'], I(lo, hi), I)
    physical = core.matrix(matmul(exponent['forward'], frame['basis']), radius)
    return [z+I(scale)*r for z, scale, r in zip(
        polynomial_value(proof['polynomial'], I(lo, hi)), STATE_SCALE, physical)]


def account_payloads(total, rows):
    """固定计算资源封口；越界不把新段误记为已保存的连续证明前缀。"""
    for row in rows:
        total += sum(len(row[key]['payload']) for key in PACKED_ROW_FIELDS if row.get(key))
    need(total <= PROOF_PAYLOAD_CAP, 'BLOCKED_PROOF_RESOURCE_CAP')
    return total


def hybrid_contact_segment(frame, control, physical, contact, motion, begin, duration, active_feet=(), saved=None,
                           *, tighten_recontact_bracket=False, zero_force_midpoint=False, affine_recontact=False,
                           fixed_force_midpoint=False):
    try:
        rows, final, active = contact_defect_segment(frame, control, physical, contact, motion,
                                                    begin, duration, active_feet, saved,
                                                    zero_force_midpoint=zero_force_midpoint,
                                                    fixed_force_midpoint=fixed_force_midpoint)
        records = []; seed = frame
        for row in rows:
            step = row['proof']
            records.append(dict(kind='CONTACT_VALIDATED_DEFECT', begin=I(row['begin']).exact(),
                end=I(row['end']).exact(), control=control, start=core.encoded(physical_box(seed)),
                endpoint=core.encoded(physical_box(step['frame'])), tube=core.encoded(step['physical_tube']),
                active_side_feet=row['active_feet'], active_feet_after=row['active_feet_after'],
                center_event=packed_evidence(row['center_event']) if row['center_event'] else None,
                defect_evidence=packed_evidence(dict(input_frame=seed, proof=step))))
            seed = step['frame']
        return records, final, F(begin)+F(duration), None, active
    except core.Rejected as error:
        if str(error) != 'NONLIPSCHITZ_GAP_ACTIVATION': raise
    if affine_recontact:
        import affine_contact_reference as affine
        return affine.mode_bridge(frame, control, physical, contact, motion, begin, duration, active_feet,
                                  tighten_recontact_bracket=tighten_recontact_bracket,
                                  fixed_force_midpoint=fixed_force_midpoint)
    # 仅原已隔离真实gap事件允许重装物理box；普通子段/控制hold一直保留frame。
    x = physical_box(frame)
    rows, endpoint, stop, event = core.contact_segment(x, control, physical, contact, motion,
        begin, duration, active_feet, root_target=INTERNAL_ROOT_TARGET, tighten_recontact_bracket=tighten_recontact_bracket)
    need(event is not None and rows[-1]['kind'] == 'CONTACT_MODE_EVENT_BRIDGE', 'ADDITIONAL_GAP_EVENT_NOT_ISOLATED')
    rows[-1]['coordinate_reset_only_for_isolated_physical_gap_event'] = True
    rows[-1]['input_coordinate_frame'] = packed_evidence(frame)
    return rows, enclose_physical_box(endpoint), stop, event, rows[-1]['active_feet_after']


def trajectory(packet, candidate=None, *, contact_refinement=None):
    """原全命令覆盖：解析自由段、逐足事件桥、持续缺陷坐标、完整无损矩阵证据。"""
    import validated_matrix as matrices
    result = dict(schema='observed_static_full_trajectory_proof_v1', method='VALIDATED_LINEAR_DEFECT_QR',
        case_identity=packet.get('case_identity'), packet_sha256=core.digest(packet),
        settings=dict(core.settings(), internal_root_target=str(INTERNAL_ROOT_TARGET), matrix_order=24,
                      maximum_center_splits=CENTER_SPLITS, maximum_root_iterations=ROOT_ITERATIONS,
                      nonsmooth_method='FN_GENERALIZED_JACOBIAN_AND_ISOLATED_GAP_EVENT',
                      coordinate_semantics='PHYSICAL_CENTER_PLUS_DIAG_SCALE_TIMES_B_TIMES_R',
                      coordinate_scale=list(map(str, STATE_SCALE)), maximum_raw_defect_record_bytes=2**20,
                      maximum_total_base64_payload_bytes=PROOF_PAYLOAD_CAP),
        segments=[], events=[], mode_events=[], full_model_trajectory_enclosure_proven=False,
        source_uncertainty_set_included=False, feedback_reexecution_proven=False,
        initial_set_semantics=packet.get('initial_set_semantics'))
    cursor = F(packet.get('origin', 0)); x = []; frame = None
    proven_cursor, proven_x, payload_bytes = cursor, [], 0
    saved = None
    if candidate is not None:
        need(contact_refinement is None, 'CONFLICTING_CONTACT_REFINEMENT')
        account_payloads(0, candidate['segments'])
        contact_refinement = candidate.get('contact_refinement')
        saved_records = {}
        for row in candidate['segments']:
            if row['kind'] == 'CONTACT_VALIDATED_DEFECT':
                key = tuple(row['begin'])+tuple(row['end'])
                need(key not in saved_records, 'DUPLICATED_DEFECT_SEGMENT')
                saved_records[key] = row['defect_evidence']
        def saved(begin, end):
            core.check_deadline()
            key = tuple(I(begin).exact())+tuple(I(end).exact())
            need(key in saved_records, 'SAVED_DEFECT_SEGMENT_NOT_FOUND')
            return unpacked_evidence(saved_records[key])['proof']
    try:
        core.check_deadline(); core.validate_packet(packet)
        refinement_ends = []
        midpoint_offset = midpoint_start = affine_start = None
        affine_bridges = 0
        if contact_refinement is not None:
            refinement_keys = {'end_offsets_s', 'maximum_step_s'}
            midpoint_key = 'zero_force_midpoint_start_offset_s'
            affine_key = 'affine_recontact_after_capture_s'
            midpoint_keys = refinement_keys | {midpoint_key}
            need(type(contact_refinement) is dict and set(contact_refinement) in
                 (refinement_keys, midpoint_keys, midpoint_keys | {affine_key}),
                 'INVALID_CONTACT_REFINEMENT')
            offsets = contact_refinement['end_offsets_s']
            need(type(offsets) is list and 0 < len(offsets) <= core.MAX_STEPS, 'INVALID_CONTACT_REFINEMENT')
            values = [*offsets, contact_refinement['maximum_step_s']]
            need(all(type(value) is str and all(part.isascii() and part.isdecimal() for part in value.split('/', 1))
                     for value in values), 'INVALID_CONTACT_REFINEMENT')
            try:
                *refined_offsets, refined_step = map(F, values)
            except (ValueError, ZeroDivisionError):
                raise core.Rejected('INVALID_CONTACT_REFINEMENT') from None
            need(0 < refined_step < core.MAX_STEP and refined_offsets[0] > 0 and
                 all(left < right for left, right in zip(refined_offsets, refined_offsets[1:])) and
                 values == list(map(str, [*refined_offsets, refined_step])), 'INVALID_CONTACT_REFINEMENT')
            if midpoint_key in contact_refinement:
                need(contact_refinement[midpoint_key] in offsets, 'INVALID_CONTACT_REFINEMENT')
                midpoint_offset = F(contact_refinement[midpoint_key])
            if affine_key in contact_refinement:
                need(contact_refinement[affine_key] == '2/5' and type(packet['capture']) in (int, float),
                     'INVALID_CONTACT_REFINEMENT')
                capture = F(packet['capture'])
                need(F(packet['origin']) <= capture < F(packet['end']), 'INVALID_AFFINE_RECONTACT_CAPTURE_CLOCK')
                # 对齐原实际命令的 binary64 时钟，从匹配的保持边界启用。
                affine_start = F(float(capture + F(contact_refinement[affine_key])))
                import affine_contact_reference as affine
                import proof_integer_codec as integer
                result['affine_contact_reader_sha256'] = hashlib.sha256(Path(affine.__file__).read_bytes()).hexdigest()
                result['proof_codec_reader_sha256'] = hashlib.sha256(Path(integer.__file__).read_bytes()).hexdigest()
                result['settings']['defect_record_codec'] = integer.CODEC
            result['contact_refinement'] = contact_refinement
            result['settings']['post_refinement_recontact_search'] = 'STRICT_QUARTER_POINTS'
        x = list(map(I, packet['initial'])); x[6:10] = core.normalize(x[6:10])
        proven_x = x
        result['normalized_initial_enclosure'] = core.encoded(x)
        contacted = packet.get('initial_contacted', False); active = []
        need(type(contacted) is bool, 'INVALID_INITIAL_CONTACT_HISTORY')
        if contacted: frame = enclose_physical_box(x)
        for index, hold in enumerate(packet['holds']):
            stop, control = F(hold['end']), hold['control']
            affine_recontact = affine_start is not None and F(hold['begin']) >= affine_start
            fixed_force_midpoint = 2 <= affine_bridges < 4
            macro_end = cursor
            while cursor < stop:
                core.check_deadline(); need(len(result['segments']) < core.MAX_STEPS, 'REGISTERED_SEGMENT_LIMIT')
                mode_event = None
                if not contacted:
                    h = min(stop-cursor, F(1, 20))
                    rows, x, event = core.free_segment(x, control, packet['physical'], packet['contact'],
                        packet['motion'], cursor, h, root_target=INTERNAL_ROOT_TARGET)
                    if event is None: cursor += h
                    else:
                        cursor = F(event['right_exact']); result['events'].append(event)
                        contacted = True; active = event['activated_feet']; frame = enclose_physical_box(x)
                        if contact_refinement is not None:
                            # 以独立重算的首触桥右端起算，细分不改变物理时钟或已施加命令。
                            refinement_ends = [cursor + offset for offset in refined_offsets]
                            need(refinement_ends[-1] <= F(packet['end']), 'FIRST_CONTACT_REFINEMENT_NOT_COVERED')
                            if midpoint_offset is not None:
                                midpoint_start = cursor + midpoint_offset
                else:
                    x = physical_box(frame)
                    rhs, modes = core.contact_rhs(x, control, packet['physical'], packet['contact'], packet['motion'])
                    constant = all(v.lo == v.hi for v in x) and all(v.lo == v.hi == 0 for v in rhs) and 'MIXED' not in modes
                    if constant:
                        rows, x, cursor, mode_event = core.contact_segment(x, control, packet['physical'], packet['contact'],
                            packet['motion'], cursor, stop-cursor, active, root_target=INTERNAL_ROOT_TARGET)
                        frame = enclose_physical_box(x); active = rows[-1]['active_feet_after']
                    else:
                        step = min(stop-cursor, core.MAX_STEP)
                        boundary = bisect_right(refinement_ends, cursor)
                        if boundary < len(refinement_ends):
                            step = min(step, refined_step, refinement_ends[boundary]-cursor)
                        if affine_recontact:
                            # 事件桥结束在根右端，保留原验证步剩余量及保持边界。
                            if cursor >= macro_end:
                                macro_end = cursor + step
                            step = min(step, macro_end-cursor)
                        rows, frame, cursor, mode_event, active = hybrid_contact_segment(frame, control,
                            packet['physical'], packet['contact'], packet['motion'], cursor,
                            step, active, saved,
                            tighten_recontact_bracket=bool(refinement_ends) and boundary == len(refinement_ends),
                            zero_force_midpoint=midpoint_start is not None and cursor >= midpoint_start,
                            affine_recontact=affine_recontact, fixed_force_midpoint=fixed_force_midpoint)
                        x = physical_box(frame)
                for row in rows:
                    row['hold_index'] = index
                    if affine_start is not None:
                        for key in PACKED_ROW_FIELDS:
                            if row.get(key) is not None:
                                row[key] = compact_evidence(row[key])
                payload_bytes = account_payloads(payload_bytes, rows)
                result['segments'].extend(rows)
                if mode_event is not None:
                    result['mode_events'].append(mode_event)
                    affine_bridges += int('shared_event_time_frame' in rows[-1])
                    fixed_force_midpoint |= affine_bridges == 2
                proven_cursor, proven_x = cursor, x
                need(len(result['segments']) <= core.MAX_STEPS, 'REGISTERED_SEGMENT_LIMIT')
                need(all(v.hi-v.lo <= core.MAX_WIDTH for v in x), 'REGISTERED_WIDTH_LIMIT')
        need(cursor == F(packet['end']), 'FULL_INTERVAL_NOT_COVERED')
        need(contact_refinement is None or refinement_ends, 'FIRST_CONTACT_REFINEMENT_NOT_COVERED')
        result.update(full_model_trajectory_enclosure_proven=True,
            reason='CONTINUOUS_FIXED_ACTUAL_COMMAND_POINT_INITIAL_MODEL_TRAJECTORY_INCLUDED')
    except (core.Rejected, KeyError, TypeError, ValueError) as error: result['reason'] = str(error)
    result.update(proven_through=I(proven_cursor).exact(), final_enclosure=core.encoded(proven_x),
        component_widths=[str(v.hi-v.lo) for v in proven_x], compressed_payload_base64_bytes=payload_bytes,
        reader_sha256=READER_SHA256,
        continuous_core_sha256=core.READER_SHA256, dyadic_arithmetic_sha256=core.DYADIC_SHA256,
        validated_matrix_sha256=hashlib.sha256(Path(matrices.__file__).read_bytes()).hexdigest(),
        independent_original_math_sha256=hashlib.sha256(Path(core.original.__file__).read_bytes()).hexdigest())
    result['proof_sha256'] = core.digest(result)
    return result


def verify_trajectory(packet, candidate):
    exact = trajectory(packet, candidate=candidate)
    core.require_same_proof(candidate, exact, 'DEFECT_TRAJECTORY_RECOMPUTATION_MISMATCH')
    return exact['full_model_trajectory_enclosure_proven']


def main():
    import proof_io
    parser = argparse.ArgumentParser()
    parser.add_argument('--packet', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = trajectory(proof_io.read_json(args.packet))
    stored = proof_io.write_json(args.output, result)
    print(json.dumps(dict(full_model_trajectory_enclosure_proven=result['full_model_trajectory_enclosure_proven'],
                         reason=result['reason'], segments=len(result['segments']), stored=stored)))


if __name__ == '__main__': main()
