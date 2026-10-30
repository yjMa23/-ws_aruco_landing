"""缺陷坐标的有向矩阵指数/逆/换框架；浮点数仅建议待认证的精确格点。"""
from fractions import Fraction as F
import math
import numpy as np


class MatrixRejected(ValueError):
    pass


def need(value, reason):
    if not value:
        raise MatrixRejected(reason)


def matrix(value, I, point=False):
    need(isinstance(value, (list, tuple)) and len(value) > 0, 'MATRIX_SHAPE')
    n = len(value)
    need(all(isinstance(row, (list, tuple)) and len(row) == n for row in value), 'MATRIX_SHAPE')
    out = [[x if isinstance(x, I) else I(x) for x in row] for row in value]
    if point:
        need(all(x.lo == x.hi for row in out for x in row), 'MATRIX_NOT_EXACT_POINT')
    return out


def identity(n, I):
    return [[I(int(j == k)) for k in range(n)] for j in range(n)]


def matmul(a, b, I):
    n = len(a)
    return [[sum((a[j][k]*b[k][q] for k in range(n)), I(0)) for q in range(n)] for j in range(n)]


def matvec(a, r, I):
    return [sum((v*x for v, x in zip(row, r)), I(0)) for row in a]


def norm_inf(a):
    return max(sum(max(abs(x.lo), abs(x.hi)) for x in row) for row in a)


def encoded(value):
    if hasattr(value, 'exact'):
        return value.exact()
    if isinstance(value, F):
        return str(value)
    if isinstance(value, (list, tuple)):
        return [encoded(x) for x in value]
    if isinstance(value, dict):
        return {k:encoded(x) for k, x in value.items()}
    return value


def decoded(value, I):
    if isinstance(value, list):
        if len(value) == 4 and all(isinstance(x, str) and x.startswith(('0x', '-0x')) for x in value):
            return I.read(value)
        return [decoded(x, I) for x in value]
    if isinstance(value, dict):
        return {k:decoded(x, I) for k, x in value.items()}
    return value


def exp_pair(J0, t, I):
    """固定24阶与严格范数几何尾，同时包含exp(±J0*t)，不调用浮点expm。"""
    a = matrix(J0, I, point=True)
    t = t if isinstance(t, I) else I(t)
    need(t.lo >= 0, 'MATRIX_NEGATIVE_TIME')
    radius = I(norm_inf(a))*t
    need(radius.hi < 1, 'MATRIX_EXP_NORM_DOMAIN')
    n = len(a)
    term = identity(n, I)
    forward, inverse = identity(n, I), identity(n, I)
    for k in range(1, 25):
        term = [[value*t/k for value in row] for row in matmul(term, a, I)]
        forward = [[forward[j][q]+term[j][q] for q in range(n)] for j in range(n)]
        inverse = [[inverse[j][q]+(-term[j][q] if k % 2 else term[j][q]) for q in range(n)] for j in range(n)]
    power = I(1)
    for _ in range(25):
        power = power*radius
    tail = power/math.factorial(25)/(I(1)-radius/26)
    error = I(-tail.hi, tail.hi)
    return dict(forward=[[x+error for x in row] for row in forward],
                inverse=[[x+error for x in row] for row in inverse],
                order=24, tail_bounds=dict(forward=I(0, tail.hi), inverse=I(0, tail.hi)),
                norm_product=radius)


def suggested_points(values, I):
    need(np.isfinite(values).all(), 'MATRIX_NONFINITE_PROPOSAL')
    # 候选严格定义为格点值；不假定binary64小数位都能在当前格点上精确表示。
    return [[I(I(float(value)).lo) for value in row] for row in values]


def checked_inverse(B, I, candidate=None):
    """由左残差范数<1证明精确方阵可逆，并用Neumann界包围完整逆。"""
    b = matrix(B, I, point=True)
    if candidate is None:
        try:
            proposal = np.linalg.inv(np.array([[float(x.lo) for x in row] for row in b]))
        except np.linalg.LinAlgError as error:
            raise MatrixRejected('MATRIX_SINGULAR_PROPOSAL') from error
        c = suggested_points(proposal, I)
    else:
        c = matrix(candidate, I, point=True)
        need(len(c) == len(b), 'MATRIX_INVERSE_SHAPE')
    product = matmul(c, b, I)
    residual = [[I(int(j == k))-product[j][k] for k in range(len(b))] for j in range(len(b))]
    q = I(norm_inf(residual))
    need(q.hi < 1, 'MATRIX_INVERSE_RESIDUAL_NOT_CONTRACTIVE')
    radius = q/(I(1)-q)*I(norm_inf(c))
    error = I(-radius.hi, radius.hi)
    return dict(inverse=[[x+error for x in row] for row in c],
                certificate=dict(candidate=c, left_residual=residual, residual_norm=q,
                                 inverse_error_radius=I(0, radius.hi)))


def reframe(A, r, I, frame=None, inverse_candidate=None):
    """认证新框架并直接变换原r，保留线性相关性；不先折成物理axis box。"""
    a = matrix(A, I)
    need(isinstance(r, (list, tuple)) and len(r) == len(a), 'MATRIX_COORDINATE_SHAPE')
    r = [x if isinstance(x, I) else I(x) for x in r]
    if frame is None:
        midpoint = np.array([[float((x.lo+x.hi)/2) for x in row] for row in a])
        need(np.isfinite(midpoint).all(), 'MATRIX_NONFINITE_PROPOSAL')
        try:
            q, _ = np.linalg.qr(midpoint)
        except np.linalg.LinAlgError as error:
            raise MatrixRejected('MATRIX_QR_PROPOSAL_FAILED') from error
        frame = suggested_points(q, I)
    else:
        frame = matrix(frame, I, point=True)
    need(len(frame) == len(a), 'MATRIX_FRAME_SHAPE')
    checked = checked_inverse(frame, I, candidate=inverse_candidate)
    transform = matmul(checked['inverse'], a, I)
    coordinates = matvec(transform, r, I)
    return dict(frame=frame, inverse_frame=checked['inverse'], coordinates=coordinates,
                certificate=dict(inverse=checked['certificate'], transform=transform,
                                 original_coordinates=r, correlation_preserved=True))


def verify_exp_pair(J0, t, candidate, I):
    need(encoded(exp_pair(J0, t, I)) == encoded(candidate), 'MATRIX_EXP_CERTIFICATE_MISMATCH')
    return True


def verify_reframe(A, r, candidate, I):
    # 已保存frame是任意待认证精确点；不再次依赖浮点QR给出相同建议。
    candidate = decoded(candidate, I)
    expected = reframe(A, r, I, frame=candidate['frame'],
                       inverse_candidate=candidate['certificate']['inverse']['candidate'])
    need(encoded(expected) == encoded(candidate), 'MATRIX_REFRAME_CERTIFICATE_MISMATCH')
    return True
