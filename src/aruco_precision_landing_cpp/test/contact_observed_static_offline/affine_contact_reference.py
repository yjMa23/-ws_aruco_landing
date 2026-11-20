"""用同一旧模式足隙关联单足再触的时间误差与端点坐标。"""
import validated_defect_reference as d
import validated_matrix as matrices

core, I, need = d.core, d.I, d.need


def _gap(values, physical, motion, foot):
    variables = [d.Dual(value, [I(int(j == k)) for k in range(len(values))])
                 for j, value in enumerate(values)]
    return core.geometry(variables, physical, motion)[2][foot][2]


def _old_extension(frame, control, model, modes, duration, tube, fixed_force_midpoint):
    core.check_deadline()
    need(len(modes) == 4 and all(mode in ('NONE', 'ZERO', 'POSITIVE') for mode in modes),
         'OLD_EXTENSION_REQUIRES_FIXED_MODES')
    polynomial = d.center_polynomial(frame['center'], control, *model, modes)
    center_tube = d.polynomial_value(polynomial, I(0, duration))
    residual, evidence = d.smooth_residual(polynomial, duration, control, *model, modes)
    domain = [core.hull(value, center) for value, center in zip(tube, center_tube)]
    _, derivative = d._extension_jacobian(domain, control, *model, modes)
    scales = d.STATE_SCALE
    jacobian = [[value*I(scales[k])/I(scales[j]) for k, value in enumerate(row)]
                for j, row in enumerate(derivative)]
    prepared = dict(duration=duration, physical_tube=tube, active_modes=modes, polynomial=polynomial,
        center_residual=evidence, scaled_delta=[value/I(scale) for value, scale in zip(residual, scales)],
        scaled_jacobian=jacobian, j0=[[d.midpoint(value) for value in row] for row in jacobian])
    return d.finish_contact_step(frame, prepared, zero_force_midpoint=True,
                                 fixed_force_midpoint=fixed_force_midpoint)


def _scaled_gap_gradient(frame, physical, motion, foot):
    domain = [core.hull(value, center) for value, center in zip(d.physical_box(frame), frame['center'])]
    gradient = _gap(domain, physical, motion, foot).derivatives
    return gradient, [value*I(scale) for value, scale in zip(gradient, d.STATE_SCALE)]


def _strict_bracket(step, control, model, modes, foot, begin, left, right, extend):
    physical, _, motion = model
    query_count = 0
    def query():
        nonlocal query_count
        core.check_deadline()
        query_count += 1
        need(query_count < d.ROOT_ITERATIONS, 'REGISTERED_ROOT_ITERATION_LIMIT')

    def axis_gap(time):
        query()
        return core.geometry(core.taylor_value(step, I(time)), physical, motion)[2][foot][2]

    need(axis_gap(left).lo > 0 and axis_gap(right).hi <= 0, 'COVER_STRICT_SIGNS')
    endpoints = []
    # 两轮搜索分别保留严格正、非正端点，未定区间始终留在两端之间。
    for find_positive in (True, False):
        lo, hi = left, right
        for _ in range(48):
            middle = (lo+hi)/2
            gap = axis_gap(middle)
            if (gap.lo > 0 if find_positive else gap.hi > 0):
                lo = middle
            else:
                hi = middle
        endpoints.append(lo if find_positive else hi)
    lo, hi = endpoints
    lo_gap, hi_gap = axis_gap(lo), axis_gap(hi)
    need(left <= lo < hi <= right and lo_gap.lo > 0 and hi_gap.hi <= 0, 'COVER_STRICT_SIGNS')

    def within_width(lo, hi):
        clock = I(begin+lo, begin+hi)
        return clock.hi-clock.lo <= core.EVENT_WIDTH

    method = 'LOCAL_ORIGINAL_TAYLOR_CERTIFIED_SIGNS'
    signs = None
    if not within_width(lo, hi):
        def affine_gap(time):
            query()
            proof = extend(time)
            affine = proof['frame']
            gradient, scaled = _scaled_gap_gradient(affine, physical, motion, foot)
            coefficients = [sum((value*row[k] for value, row in zip(scaled, affine['basis'])), I(0))
                            for k in range(len(scaled))]
            center = core.geometry(affine['center'], physical, motion)[2][foot][2]
            value = center+core.dot(coefficients, affine['coordinates'])
            return value, dict(old_extension=proof, central_gap=center, gap_gradient=gradient,
                               correlated_gap_coefficients=coefficients, sign=value, time=time)

        middle = (lo+hi)/2
        middle_gap, _ = affine_gap(middle)
        old_gradient = _gap(step['tube'], physical, motion, foot).derivatives
        old_rhs, _ = core.contact_rhs(step['tube'], control, *model, modes)
        rate = core.dot(old_gradient, old_rhs)
        need(rate.hi < 0, 'ROOT_OLD_TUBE_CLOSING_RATE_NOT_STRICT')
        proposal = I(middle)-middle_gap/rate
        lo, hi = max(left, proposal.lo-d.INTERNAL_ROOT_TARGET), min(right, proposal.hi+d.INTERNAL_ROOT_TARGET)
        need(left < lo < hi <= right and within_width(lo, hi), 'INHERITED_ROOT_EXCEEDS_ORIGINAL_ACCEPTANCE_WIDTH')
        lo_gap, left_sign = affine_gap(lo)
        hi_gap, right_sign = affine_gap(hi)
        need(lo_gap.lo > 0 and hi_gap.hi <= 0, 'AFFINE_ESTIMATE_NOT_STRICT_AT_PROPOSED_ENDPOINTS')
        signs = d.packed_evidence(dict(left=left_sign, right=right_sign))
        method = 'LOCAL_ORIGINAL_AFFINE_TAYLOR_STRICT_SIGNS'

    certificate = dict(method=method, cells=1, split_axis=None, positive_left=core.encoded([lo_gap]),
                       nonpositive_right=core.encoded([hi_gap]), query_count=query_count)
    if signs is not None:
        certificate['root_affine_endpoint_signs_sha256'] = signs['uncompressed_sha256']
    return lo, hi, certificate, signs


def _event_frame(old_proof, row, physical, motion, foot):
    old = old_proof['frame']
    event_state = core.decoded(row['event']['state'])
    old_rhs = core.decoded(row['old_rhs'])
    rhs_difference = core.decoded(row['fixed_endpoint_defect'])
    # 同一旧延拓的间隙等于平均间隙速度乘根后时长，避免再引入独立的时间坐标误差。
    mean_rate = core.dot(_gap(event_state, physical, motion, foot).derivatives, old_rhs)
    need(mean_rate.hi < 0, 'OLD_GAP_TIME_DERIVATIVE_NOT_STRICT')
    factor = [(value/I(scale))/mean_rate for value, scale in zip(rhs_difference, d.STATE_SCALE)]

    gap_gradient, scaled = _scaled_gap_gradient(old, physical, motion, foot)
    gap_center = core.geometry(old['center'], physical, motion)[2][foot][2]
    mapped = [[I(int(j == k))+gradient*drift for k, gradient in enumerate(scaled)]
              for j, drift in enumerate(factor)]
    linear_terms = d.matmul(mapped, old['basis'])
    proposed = [[d.midpoint(value) for value in axis] for axis in linear_terms]
    try:
        changed = matrices.reframe(linear_terms, old['coordinates'], I, frame=proposed)
    except matrices.MatrixRejected as error:
        raise core.Rejected(str(error)) from error

    shifted = [center+I(scale)*drift*gap_center for center, scale, drift in zip(old['center'], d.STATE_SCALE, factor)]
    center = [d.midpoint(value) for value in shifted]
    residual = [(value-mid)/I(scale) for value, mid, scale in zip(shifted, center, d.STATE_SCALE)]
    rounding = core.matrix(changed['inverse_frame'], residual)
    result = dict(center=center, basis=changed['frame'],
                  coordinates=[value+error for value, error in zip(changed['coordinates'], rounding)])
    return result, dict(old_fixed_extension=old_proof, averaged_rhs_difference=rhs_difference,
        directed_old_gap_time_rate=mean_rate, foot=foot, gap_state_gradient=gap_gradient, scaled_drift_per_gap=factor,
        gap_at_center=gap_center, mapped_linear_terms=linear_terms, reframe=changed,
        center_residual_scaled=residual, result_frame=result)


def mode_bridge(frame, control, physical, contact, motion, begin, duration, active_feet,
                *, tighten_recontact_bracket=False, fixed_force_midpoint=False):
    """复算原物理事件桥，并以已证单足再触关系传递后继坐标。"""
    model = physical, contact, motion
    begin = core.fraction(begin)
    captured = None

    def bound(step, modes, crossing, left, right):
        nonlocal captured
        need(captured is None and len(crossing) == 1 and modes[crossing[0]] == 'NONE',
             'AFFINE_BRIDGE_SINGLE_INACTIVE_FOOT_REQUIRED')
        foot, = crossing

        def extend(time):
            return _old_extension(frame, control, model, modes, time, step['tube'], fixed_force_midpoint)

        lo, hi, certificate, signs = _strict_bracket(step, control, model, modes, foot, begin, left, right, extend)
        captured = foot, lo, hi, extend, signs
        return lo, hi, certificate

    rows, endpoint, stop, event = core.contact_segment(d.physical_box(frame), control, *model,
        begin, duration, active_feet, root_target=d.INTERNAL_ROOT_TARGET,
        tighten_recontact_bracket=tighten_recontact_bracket, root_bracket=bound)
    need(event is not None and rows[-1]['kind'] == 'CONTACT_MODE_EVENT_BRIDGE', 'ADDITIONAL_GAP_EVENT_NOT_ISOLATED')
    row = rows[-1]
    row.update(coordinate_reset_only_for_isolated_physical_gap_event=True,
               input_coordinate_frame=d.packed_evidence(frame))
    if captured is None:
        return rows, d.enclose_physical_box(endpoint), stop, event, row['active_feet_after']

    foot, lo, hi, extend, signs = captured
    need(event['feet'] == event['activated_feet'] == [foot] and stop == begin+hi and
         event['time'] == I(begin+lo, begin+hi).exact(), 'AFFINE_BRIDGE_ORIGINAL_EVENT_MISMATCH')
    successor, proof = _event_frame(extend(hi), row, physical, motion, foot)
    row.update(axis_aligned_endpoint=row['endpoint'], endpoint=core.encoded(d.physical_box(successor)),
               shared_event_time_frame=d.packed_evidence(proof))
    if signs is not None:
        row['root_affine_endpoint_signs'] = signs
        if len(rows) > 1:
            rows[-2]['root_affine_endpoint_signs_sha256'] = signs['uncompressed_sha256']
    return rows, successor, stop, event, row['active_feet_after']
