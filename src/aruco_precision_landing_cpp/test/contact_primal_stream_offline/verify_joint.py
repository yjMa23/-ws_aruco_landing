"""Independent full-row Fraction checks for joint phase/support evidence.

No producer, phase, stream implementation, LP solver, GT or numeric-primal lower
oracle is imported. Independent lower witnesses are evaluation-side inputs.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
import lzma
import math
from pathlib import Path
import struct
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(HERE.parent/'contact_direction_support_offline'))
from verify_direction import matrix, matrix_sha256, feasible_lower, file_sha256, require

TAUS = (.13, .135, .14, .145, .15, .155, .16)
SELECTED = (0, 1, 78, 96, 107, 268)
MODELS_SHA = 'ee4cd459c6f692b8b72c403dd23d30aabe3b877bf3c57886d3bb4ef123b61da8'
CURRENT_SHA = '7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971'
PROTOCOL_SHA = '04696b72eb9bca57f0fafe4d452bc7f0c809cebfa54c4057a7a3a23aa5f61f60'


def finite(value):
    require(type(value) in (int, float) and math.isfinite(value), 'NONFINITE_OR_NONNUMERIC')
    return F(value)


def integer(value, minimum=0, maximum=2**63-1):
    require(type(value) is int and minimum <= value <= maximum, 'INTEGER_TYPE_OR_RANGE')
    return value


def bits_equal(a, b):
    return len(a) == len(b) and all(struct.pack('<d', float(finite(x))) == struct.pack('<d', float(finite(y))) for x, y in zip(a, b))


def vector(value, length=None):
    require(isinstance(value, list) and (length is None or len(value) == length), 'VECTOR_SHAPE')
    return list(map(finite, value))


def records(path):
    with (lzma.open(path, 'rb') if path.suffix == '.xz' else path.open('rb')) as source:
        for number, line in enumerate(source, 1):
            require(line.endswith(b'\n'), 'UNTERMINATED_INPUT_RECORD')
            literal = line[:-1]
            yield number, hashlib.sha256(literal).hexdigest(), json.loads(literal)


def augmented(problem):
    rows, bounds = matrix(problem)
    n = problem['columns']
    for j in range(n):
        for sign in (1, -1):
            rows.append([F(sign if k == j else 0) for k in range(n)])
            bounds.append(F(1))
    return rows, bounds


def indexed_weights(problem, ids, weights):
    rows, bounds = augmented(problem)
    require(isinstance(ids, list) and len(ids) == len(weights), 'CERTIFICATE_SHAPE')
    ids = [integer(i, 0, len(rows)-1) for i in ids]
    require(len(set(ids)) == len(ids), 'DUPLICATE_CERTIFICATE_ROW')
    weights = vector(weights)
    require(all(w >= 0 for w in weights), 'NEGATIVE_SELECTED_MULTIPLIER')
    return ids, weights, [rows[i] for i in ids], [bounds[i] for i in ids]


def numeric_feasible(problem, point):
    n = problem['columns']
    vector(point, n)
    maximum = 0.
    for i, b in enumerate(problem['b']):
        value = -float(b)
        for j in range(n):
            value += float(problem['a'][i*n+j])*float(point[j])
        require(math.isfinite(value), 'NUMERIC_ROW_NONFINITE')
        maximum = max(maximum, value)
    box = max([0.]+[abs(float(x))-1. for x in point])
    require(maximum <= 1e-9 and box <= 1e-9, 'FULL_NUMERIC_ROW_OR_BOX_VIOLATION')
    return maximum, box


def exact_feasible(problem, point):
    point = [F(v) if isinstance(v, str) else finite(v) for v in point]
    require(len(point) == problem['columns'], 'EXACT_POINT_SHAPE')
    return feasible_lower(problem, [0]*problem['columns'], point)


def backend(raw, n, m, phase=False, require_success=True):
    require(isinstance(raw, dict), 'MISSING_RAW_BACKEND')
    integer(raw['status'], -1000, 1000)
    integer(raw['iterations'], 0, 100)
    require(type(raw['valid']) is bool, 'BACKEND_VALID_TYPE')
    if require_success:
        require(raw['valid'] and raw['status'] == 0, 'FAILED_ACCEPTED_BACKEND')
        vector(raw['primal'], n+int(phase))
        values = vector(raw['dual'], m)
        require(all(v >= 0 for v in values), 'NEGATIVE_RAW_BACKEND_MULTIPLIER')
    for name in ('prepare_s', 'solve_s', 'certify_s', 'total_s'):
        if name in raw:
            require(finite(raw[name]) >= 0, 'NEGATIVE_BACKEND_TIMING')
    return raw


def attempts(support, problem):
    n, m = problem['columns'], len(problem['b'])
    discovery = support['discovery']
    integer(discovery['stop'], 0, 4)
    integer(discovery['pivots'], 0, 100)
    integer(discovery['initial'], -1, 3)
    for flag in (discovery['backend_attempted'], support['guard_backend_attempted']):
        require(type(flag) is bool, 'BACKEND_ATTEMPT_FLAG')
    require(int(discovery['backend_attempted'])+int(support['guard_backend_attempted']) <= 1, 'SECOND_BACKEND_FALLBACK')
    for attempted, raw in [(discovery['backend_attempted'], discovery['backend']), (support['guard_backend_attempted'], support['guard_backend'])]:
        require(attempted == (raw is not None), 'BACKEND_FLAG_RAW_MISMATCH')
        if attempted:
            backend(raw, n, m, require_success=False)
    raw_rows = support['raw_rows']
    require(isinstance(raw_rows, list), 'RAW_BASIS_ROW_SHAPE')
    require(len(set(integer(i, 0, m+2*n-1) for i in raw_rows)) == len(raw_rows), 'RAW_BASIS_ROW_ID')
    require(isinstance(support['raw_lambda'], list) and len(support['raw_lambda']) in (0, len(raw_rows)), 'RAW_LAMBDA_SHAPE')
    for name, sizes in [('raw_lambda', (0, len(raw_rows))), ('raw_primal', (0, n))]:
        values = support[name]
        require(isinstance(values, list) and len(values) in sizes, 'RAW_BASIS_DIAGNOSTIC_SHAPE')
        require(all((type(v) in (int, float) and math.isfinite(v)) or v in ('NaN', '+Infinity', '-Infinity') for v in values), 'RAW_BASIS_DIAGNOSTIC_VALUE')
    for name in ('basis_s', 'scan_s', 'pivot_s', 'certify_s', 'total_s'):
        require(finite(discovery[name]) >= 0, 'NEGATIVE_DISCOVERY_TIMING')


def check_support(problem, query, support, exact_lower_point=None):
    matrix(problem)
    n, m = problem['columns'], len(problem['b'])
    q = vector(query['q'], n)
    require(support['query_id'] == query['id'] and type(support['query_id']) is int, 'QUERY_IDENTITY')
    require(bits_equal(support['q'], query['q']), 'QUERY_DIRECTION_CHANGED')
    require(type(support['valid']) is bool and isinstance(support['reason'], str), 'SUPPORT_STATUS_TYPE')
    require(finite(support['total_s']) >= 0, 'NEGATIVE_SUPPORT_TIMING')
    require(not support.get('timed_out', False), 'TIMED_OUT_RESULT')
    attempts(support, problem)
    source = support['accepted_source']
    require(source in ('DISCOVERY_BASIS', 'DISCOVERY_BACKEND', 'GUARD_BACKEND', 'ZERO_DIRECTION', 'NONE'), 'UNKNOWN_ACCEPTANCE_SOURCE')
    if not support['valid']:
        require(source == 'NONE' and support['bound'] is None, 'FAILED_RESULT_HAS_BOUND')
        return dict(pass_math=False, reason=support['reason'], accepted_source='NONE')
    require(source != 'NONE', 'VALID_RESULT_WITHOUT_SOURCE')
    ids, weights, rows, bounds = indexed_weights(problem, support['rows'], support['weights'])
    if source == 'DISCOVERY_BASIS':
        require(support['discovery']['stop'] == 1, 'BASIS_WITHOUT_NUMERIC_OPTIMUM')
        require(support['rows'] == support['raw_rows'] and bits_equal(support['weights'], support['raw_lambda']), 'RAW_BASIS_MULTIPLIER_CHANGED_OR_CLIPPED')
        require(len(ids) == n, 'BASIS_SIZE')
        require(bits_equal(support['primal'], support['raw_primal']), 'FRESH_BASIS_PRIMAL_CHANGED')
    elif source in ('DISCOVERY_BACKEND', 'GUARD_BACKEND'):
        raw = support['discovery']['backend'] if source == 'DISCOVERY_BACKEND' else support['guard_backend']
        backend(raw, n, m)
        dense = [F(0)]*m
        for i, w in zip(ids, weights):
            require(i < m or w == 0, 'INVENTED_IMPLICIT_BOX_BACKEND_WEIGHT')
            if i < m:
                dense[i] = w
        require(dense == list(map(finite, raw['dual'])), 'BACKEND_MULTIPLIER_MAPPING_CHANGED')
        require(bits_equal(support['primal'], raw['primal']), 'BACKEND_PRIMAL_CHANGED')
    else:
        require(all(v == 0 for v in q) and all(v == 0 for v in weights), 'FALSE_ZERO_DIRECTION')
        require(not support['discovery']['backend_attempted'] and not support['guard_backend_attempted'], 'ZERO_DIRECTION_CALLED_BACKEND')
    if source == 'ZERO_DIRECTION':
        require(support['primal'] == [] or len(support['primal']) == n, 'ZERO_PRIMAL_SHAPE')
        maximum = box = None
    else:
        maximum, box = numeric_feasible(problem, support['primal'])
    upper = finite(support['bound'])
    rhs = sum((b*w for b, w in zip(bounds, weights)), F(0))
    residual = [q[j]-sum((a[j]*w for a, w in zip(rows, weights)), F(0)) for j in range(n)]
    exact_upper = rhs+sum(map(abs, residual), F(0))
    require(upper >= exact_upper, 'UNDERBOUND_EXACT_CERTIFICATE')
    result = dict(pass_math=False, certificate_pass=True, accepted_source=source, upper_exact=str(upper), certificate_exact=str(exact_upper), rhs_exact=str(rhs), residual_exact=list(map(str, residual)), numeric_max_violation=maximum, numeric_box_violation=box, numeric_primal_not_used_as_lower=True, lower_pending=exact_lower_point is None)
    if exact_lower_point is not None:
        exact_feasible(problem, exact_lower_point)
        point = [F(v) if isinstance(v, str) else finite(v) for v in exact_lower_point]
        lower = sum((a*x for a, x in zip(q, point)), F(0))
        require(upper >= lower, 'LOWER_EXCEEDS_UPPER')
        gap, tolerance = upper-lower, F(1e-7)*max(F(1), abs(lower))
        result.update(lower_exact=str(lower), lower_point_exact=list(map(str, point)), gap_exact=str(gap), tolerance_exact=str(tolerance), pass_math=gap <= tolerance, reason='PASS' if gap <= tolerance else 'TIGHTNESS_GAP')
    else:
        result['reason'] = 'INDEPENDENT_LOWER_PENDING'
    return result


def check_phase(problem, phase):
    rows, bounds = matrix(problem)
    n, m = problem['columns'], len(bounds)
    state = integer(phase['state'], -1, 1)
    require(type(phase['ls_certified']) is bool and isinstance(phase['reason'], str), 'PHASE_STATUS_TYPE')
    require(finite(phase['total_s']) >= 0, 'NEGATIVE_PHASE_TIMING')
    for flag, value in [(phase['backend_attempted'], phase['backend']), (phase['retry_attempted'], phase['retry'])]:
        require(type(flag) is bool and flag == (value is not None), 'PHASE_ATTEMPT_FLAG')
    require(not phase['retry_attempted'] or phase['backend_attempted'], 'PHASE_RETRY_WITHOUT_BACKEND')
    if phase['backend_attempted']:
        backend(phase['backend'], n, m, phase=True, require_success=False)
        require(phase['retry_attempted'] == (phase['backend']['valid'] is False), 'ORIGINAL_PHASE_RETRY_POLICY')
    retry = phase['retry']
    if retry is not None:
        backend(retry['raw'], n, m, phase=True, require_success=False)
        require(finite(retry['objective_scale']) == 1 and finite(retry['whole_s']) >= 0, 'PHASE_RETRY_SCALE')
        scales = vector(retry['row_scales'], m)
        require(all(v > 0 and math.frexp(float(v))[0] == .5 for v in scales), 'PHASE_RETRY_ROW_SCALE')
    candidate = phase['candidate']
    require(isinstance(candidate['point'], list) and len(candidate['point']) in (0, n), 'CANDIDATE_POINT_SHAPE')
    vector(candidate['point'])
    integer(candidate['rank'], 0, 4 if n == 7 else 2)
    require(finite(candidate['total_s']) >= 0, 'NEGATIVE_CANDIDATE_TIMING')
    if state == 1:
        exact_feasible(problem, phase['point'])
        require(phase['weights'] == [] and phase['bound'] is None, 'NONEMPTY_FABRICATED_PHASE_BOUND')
        if phase['ls_certified']:
            require(len(candidate['point']) == n and not phase['backend_attempted'] and bits_equal(phase['point'], candidate['point']), 'FALSE_LS_DIRECT_CERTIFICATE')
        else:
            sources = []
            if phase['backend'] is not None:
                sources.append(('BACKEND', phase['backend']))
            if retry is not None:
                sources.append(('RETRY', retry['raw']))
            matched = [(name, raw) for name, raw in sources if len(raw.get('primal', [])) == n+1 and all(type(v) in (int, float) and math.isfinite(v) for v in raw['primal'][:n]) and bits_equal(phase['point'], raw['primal'][:n])]
            require(matched, 'NONEMPTY_POINT_WITHOUT_ACTUAL_SOURCE')
            if all(raw['status'] != 0 or raw['valid'] is not True for _, raw in matched):
                require('FAILED' in phase['reason'], 'FAILED_PHASE_POINT_MISLABELLED_SUCCESS')
        return dict(pass_math=True, state='CERTIFIED_NONEMPTY', ls_direct=phase['ls_certified'], point_exact=[str(finite(v)) for v in phase['point']])
    require(not phase['ls_certified'] and phase['point'] == [], 'INVALID_NONEMPTY_PHASE_FLAGS')
    if state == 0:
        require(phase['bound'] is None and phase['weights'] == [], 'UNKNOWN_PHASE_HAS_BOUND')
        return dict(pass_math=False, state='UNKNOWN', reason=phase['reason'])
    weights = vector(phase['weights'], m)
    require(all(w >= 0 for w in weights) and sum(weights) > 0, 'NEGATIVE_OR_ZERO_FARKAS')
    candidates = []
    if phase['backend'] is not None:
        raw = phase['backend']
        if raw['valid'] is True and raw['status'] == 0:
            candidate_weights = vector(raw['dual'], m)
            require(all(v >= 0 for v in candidate_weights), 'NEGATIVE_RAW_PHASE_DUAL')
            candidates.append(candidate_weights)
    if retry is not None and retry['raw']['valid'] is True and retry['raw']['status'] == 0:
        raw_weights = vector(retry['raw']['dual'], m)
        require(all(v >= 0 for v in raw_weights), 'CLIPPED_NEGATIVE_RETRY_DUAL')
        candidates.append([finite(float(v)*float(scale)) for v, scale in zip(raw_weights, scales)])
    require(weights in candidates, 'FARKAS_NOT_FROM_UNCLIPPED_ACTUAL_RAW')
    rhs = sum((b*w for b, w in zip(bounds, weights)), F(0))
    residual = [sum((a[j]*w for a, w in zip(rows, weights)), F(0)) for j in range(n)]
    exact_bound = (-rhs-sum(map(abs, residual), F(0)))/sum(weights)
    bound = finite(phase['bound'])
    require(F(1e-10) < bound <= exact_bound, 'INVALID_FARKAS_LOWER_BOUND')
    return dict(pass_math=True, state='CERTIFIED_EMPTY', bound_exact=str(bound), certificate_exact=str(exact_bound))


def query_order():
    return [(kind, derivative, sign, tau) for sign in (1, -1)
            for kind, derivative, tau in [('current', 0, 0.)]+[('future', 0, tau) for tau in TAUS]+[('current', 1, 0.), ('current', 2, 0.)]]


def load_193_artifacts():
    """Bind actual old full193 matrices/current/future q, not prepared-input hashes."""
    parent = ROOT/'build/contact_direction_matched_support_20261023'
    models_path = parent/'models.jsonl.xz'
    current_path = ROOT/'build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz'
    sources = {models_path: MODELS_SHA, current_path: CURRENT_SHA,
               ROOT/'build/contact_direct_future_support_20261023/direction_native.jsonl.xz': 'a22474760ddd99c3fb069ccec56935b6d6bada33f003cca4840e926a823da046',
               ROOT/'build/contact_endpoint_curvature_envelope_20261023/direction_native.jsonl.xz': '692586b690c4b3874de950ca753a8b75003aa8c782b34f6ff60b54fcadd0facc'}
    for path, expected in sources.items():
        require(file_sha256(path) == expected, 'ORIGINAL_ARTIFACT_SHA_CHANGED: '+str(path))
    models, directions, proof_sources = {}, {}, {}
    for _, _, record in records(models_path):
        if record['record'] == 'model':
            models[record['index']] = record
            require(matrix_sha256(record['problem']) == record['matrix_sha256'], 'OLD_COMPLETE_MODEL_SHA')
    require(len(models) == 275, 'ORIGINAL_FULL_MODEL_COUNT')
    bykey = {tuple(m['key']): m for m in models.values()}
    for line, digest, record in records(current_path):
        if record['record'] != 'current_query_proof' or record['frame_id'] != 193:
            continue
        key = tuple(record[k] for k in ('episode', 'axis', 'axis_generation', 'leaf'))
        model = bykey[key]
        require(record['rhs_revision'] == model['rhs_revision'] and record['spec'] == model['spec'] and record['samples'] == 171, 'OLD_CURRENT_VERSION_LINK')
        require(record['query_time'] == record['time'] == record['observed_clock'] == 1009.65, 'OLD_CURRENT_CLOCK_LINK')
        proof_sources[model['index']] = (line, digest)
        for support in record['supports']:
            require(support['tau'] == 0., 'OLD_CURRENT_TAU')
            directions[model['index'], 'current', support['derivative'], support['sign'], 0.] = support['q']
    for path in list(sources)[2:]:
        for _, _, record in records(path):
            request, output = record['input'], record['output']
            model = models[request['model']['index']]
            require(request['model']['key'] == model['key'] and request['model']['rhs_revision'] == model['rhs_revision'] and request['context']['spec'] == model['spec'], 'OLD_FUTURE_VERSION_LINK')
            require(request['origin'] == request['current_time'] == request['curve']['reference'] == 1009.65, 'OLD_FUTURE_CLOCK_LINK')
            tag = (model['index'], 'future', 0, request['sign'], request['tau'])
            require(tag not in directions, 'DUPLICATE_ORIGINAL_FUTURE_Q')
            directions[tag] = output['q']
    require(len(proof_sources) == 275 and len(directions) == 275*20, 'ORIGINAL_20_DIRECTION_COVERAGE')
    return dict(models=models, directions=directions, proof_sources=proof_sources,
                inputs_sha256={str(p): value for p, value in sources.items()})


def qualify_193_case(case, artifacts, screen_axis=None):
    require(case['record'] == 'joint_case' and case['kind'] == 'state_193', 'NOT_STATE193_CASE')
    index = integer(case['model_index'], 0, 274)
    if screen_axis is not None:
        require(index == SELECTED[integer(screen_axis, 0, 5)], 'SCREEN_MODEL_ORDER')
    model = artifacts['models'][index]
    require(case['key'] == model['key'] and all(type(v) is int for v in case['key']), 'ORIGINAL_MODEL_KEY')
    require(integer(case['frame_id']) == 193 and integer(case['samples']) == 171 and integer(case['rhs_revision']) == model['rhs_revision'], 'ORIGINAL_MODEL_VERSION')
    require(case['problem'] == model['problem'] and case['matrix_sha256'] == model['matrix_sha256'] == matrix_sha256(case['problem']), 'ORIGINAL_COMPLETE_MATRIX_CHANGED')
    require(case.get('candidate') is None, 'STATE_CASE_CONTAINS_DISCOVERY_CANDIDATE')
    require(case['spec'] == model['spec'], 'ORIGINAL_COORDINATE_SPEC_CHANGED')
    require(integer(case['row_count'], 0, 2048) == len(model['problem']['b']), 'ORIGINAL_ROW_COUNT')
    for name in ('origin', 'current_time'):
        require(finite(case[name]) == F(1009.65), 'STALE_OR_WRONG_CURRENT_REFERENCE')
    require(finite(case['model_reference']) == finite(model['spec']['reference']), 'WRONG_MODEL_REFERENCE')
    line, digest = artifacts['proof_sources'][index]
    require(integer(case['provenance']['source_line'], 1) == line and case['provenance']['source_literal_sha256'] == digest, 'ORIGINAL_CURRENT_LITERAL_PROVENANCE')
    require(len(case['queries']) == 20, 'MISSING_20_QUERIES')
    require(len(set(integer(q['id']) for q in case['queries'])) == 20, 'DUPLICATE_QUERY_ID')
    for query_id, (query, expected) in enumerate(zip(case['queries'], query_order())):
        require(integer(query['id']) == query_id, 'QUERY_ID_ORDER')
        context = query['context']
        finite(context['tau'])
        require((context['kind'], context['derivative'], context['sign'], context['tau']) == expected and all(type(context[k]) is int for k in ('derivative', 'sign')), 'QUERY_ORDER_OR_CLOCK_CHANGED')
        reference = artifacts['directions'][(index, *expected)]
        require(bits_equal(query['q'], reference), 'ORIGINAL_PHYSICAL_Q_CHANGED')
    return dict(original_model_index=index, original_matrix_sha256=model['matrix_sha256'], original_20_query_identity_pass=True)


def check_case_result(case, case_sha256, result, lower_witnesses, artifacts=None, screen_axis=None):
    require(result['record'] == 'joint_result' and result['id'] == case['id'] and type(result['id']) is int, 'RESULT_CASE_ID')
    require(result['mode'] in ('joint', 'control') and result['case_sha256'] == case_sha256, 'CASE_LITERAL_SHA_OR_MODE')
    for name in ('matrix_sha256', 'key', 'kind', 'frame_id', 'samples', 'rhs_revision'):
        require(result[name] == case[name], 'RESULT_MODEL_VERSION_IDENTITY')
    require(result['matrix_sha256'] == matrix_sha256(case['problem']), 'RESULT_ACTUAL_MATRIX_SHA')
    check_scope(result)
    require(result['rows_namespace'] == 'full_then_implicit_box', 'WRONG_ROW_NAMESPACE')
    for name in ('math_s', 'parse_s', 'validation_s'):
        require(finite(result[name]) >= 0, 'NEGATIVE_CASE_TIMING')
    identity = qualify_193_case(case, artifacts, screen_axis) if case['kind'] == 'state_193' and artifacts is not None else None
    phase = result['phase']
    require((phase is not None) == case['kind'].startswith('bootstrap_'), 'PHASE_CASE_COVERAGE')
    phase_report = check_phase(case['problem'], phase) if phase is not None else None
    require(len(result['supports']) == len(case['queries']), 'SUPPORT_QUERY_COVERAGE')
    reports = []
    for query, support in zip(case['queries'], result['supports']):
        try:
            lower = lower_witnesses.get((case['id'], query['id']))
            point = None
            if lower is not None:
                require(lower['matrix_sha256'] == case['matrix_sha256'] and bits_equal(lower['q'], query['q']), 'LOWER_WITNESS_IDENTITY')
                require(lower['source']['kind'] in ('FROZEN_CERTIFIED_WITNESS', 'INDEPENDENT_HIGHS_FULL_PROBLEM'), 'PRODUCER_PRIMAL_IS_NOT_INDEPENDENT_LOWER')
                require(all(isinstance(x, str) for x in lower['point_exact']), 'LOWER_POINT_MUST_BE_EXACT_RATIONAL')
                point = lower['point_exact']
            report = check_support(case['problem'], query, support, point)
            if lower is not None and 'lower_exact' in lower:
                require(report.get('lower_exact') == str(F(lower['lower_exact'])), 'LOWER_VALUE_CHANGED')
        except (ValueError, KeyError, TypeError, AssertionError, OverflowError) as error:
            report = dict(pass_math=False, certificate_pass=False, reason=str(error), error_type=type(error).__name__)
        report.update(case_id=case['id'], query_id=query['id'])
        reports.append(report)
    return dict(case_id=case['id'], identity=identity, phase=phase_report, supports=reports,
                pass_math=(phase_report is None or phase_report['pass_math']) and all(p['pass_math'] for p in reports))


def check_scope(record):
    require(type(record['H_s']) is int and record['H_s'] == 0 and record['adoptable'] is False,
            'UNQUALIFIED_SOURCE_OR_ADOPTION_CLAIM')
    for name in ('source_gate_pass', 'full_offline_goal_pass'):
        require(record[name] is False, 'UNQUALIFIED_SOURCE_CLAIM')


def load_lowers(path):
    if path is None:
        return {}
    data = json.loads(path.read_text())
    require(isinstance(data, dict) and isinstance(data['witnesses'], list), 'LOWER_FILE_SCHEMA')
    out = {}
    for witness in data['witnesses']:
        key = integer(witness['case_id']), integer(witness['query_id'])
        require(key not in out, 'DUPLICATE_LOWER_WITNESS')
        out[key] = witness
    return out


def check_screen(input_records, raw_records, lower_witnesses, artifacts):
    """Check the frozen six cases; full battery qualification is a separate gate."""
    require(len(input_records) == 7, 'SCREEN_INPUT_COVERAGE')
    cases = input_records[:-1]
    preparation = input_records[-1][2]
    require(preparation['record'] == 'battery_preparation_summary', 'MISSING_INPUT_SUMMARY')
    for name, value in [('cases', 6), ('queries', 120), ('phase_cases', 0)]:
        require(integer(preparation[name]) == value, 'INPUT_SUMMARY_COUNTS')
    for index, (_, _, case) in enumerate(cases):
        require(integer(case['id']) == index, 'CASE_INPUT_ORDER')
        qualify_193_case(case, artifacts, index)
    expected_lowers = {(case['id'], q['id']) for _, _, case in cases for q in case['queries']}
    require(set(lower_witnesses) <= expected_lowers, 'EXTRANEOUS_LOWER_WITNESS')
    require(len(raw_records) == 13, 'SCREEN_OUTPUT_COVERAGE_OR_REJECTION_PREFIX')
    reports, math_times, valid = [], [], 0
    mode = raw_records[0][2]['mode']
    require(mode in ('joint', 'control'), 'UNKNOWN_MODE')
    for index, (_, digest, case) in enumerate(cases):
        result, timing = raw_records[2*index][2], raw_records[2*index+1][2]
        require(result['mode'] == mode, 'MODE_CHANGED_DURING_RUN')
        try:
            report = check_case_result(case, digest, result, lower_witnesses, artifacts, index)
        except (ValueError, KeyError, TypeError, AssertionError, OverflowError) as error:
            report = dict(case_id=index, pass_math=False, reason=str(error), error_type=type(error).__name__)
        reports.append(report)
        require(timing['record'] == 'joint_case_timing' and integer(timing['id']) == index, 'CASE_TIMING_COVERAGE_OR_ORDER')
        require(type(timing['H_s']) is int and timing['H_s'] == 0 and timing['adoptable'] is False, 'TIMING_SCOPE_CLAIM')
        elapsed = finite(timing['case_through_result_flush_s'])
        for name in ('math_s', 'parse_s', 'validation_s'):
            require(0 <= finite(result[name]) <= elapsed, 'CASE_TIMING_INVALID')
        math_times.append(result['math_s'])
        valid += sum(s['valid'] is True for s in result['supports'])
    summary = raw_records[-1][2]
    require(summary['record'] == 'joint_summary' and summary['mode'] == mode and summary['scope'] == 'screen', 'SUMMARY_RECORD_MODE_SCOPE')
    check_scope(summary)
    for name, expected in [('cases', 6), ('queries', 120), ('phase_cases', 0), ('accepted_supports', valid),
                           ('phase_nonempty', 0), ('phase_empty', 0), ('phase_unknown', 0), ('ls_certified', 0)]:
        require(integer(summary[name]) == expected, 'SUMMARY_COUNT_MISMATCH: '+name)
    require(finite(summary['cold100_math_s']) == 0 and bits_equal([summary['frame193_math_s']], [sum(math_times)]), 'SUMMARY_MATH_CLOCK_MISMATCH')
    require(finite(summary['process_through_before_summary_s']) >= finite(summary['frame193_math_s']), 'PROCESS_CLOCK_TOO_SHORT')
    checks = [p for case in reports for p in case.get('supports', [])]
    return dict(scope='screen', mode=mode, cases=reports, cases_checked=len(reports), queries_checked=len(checks),
                certificate_pass=sum(p.get('certificate_pass', False) for p in checks),
                lower_pending=sum(p.get('lower_pending', False) for p in checks),
                tightness_pass=sum(p.get('pass_math', False) for p in checks),
                pass_math=all(case['pass_math'] for case in reports), summary=summary,
                H_s=0, source_gate_pass=False, full_offline_goal_pass=False, adoptable=False,
                no_LP_executed_by_reader=True, producer_primal_used_as_lower=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', type=Path, required=True)
    parser.add_argument('--raw', type=Path, required=True)
    parser.add_argument('--lower-witnesses', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    inputs = {'cases': args.inputs, 'raw': args.raw,
              'protocol': ROOT/'build/contact_primal_stream_20261023/protocol_before_implementation.json',
              'reader': Path(__file__).resolve(), 'fraction_math_reader': Path(sys.modules['verify_direction'].__file__).resolve()}
    if args.lower_witnesses is not None:
        inputs['lower_witnesses'] = args.lower_witnesses
    report = dict(pass_math=False, H_s=0, source_gate_pass=False, full_offline_goal_pass=False, adoptable=False)
    before = {}
    try:
        before = {name: file_sha256(path) for name, path in inputs.items()}
        require(before['protocol'] == PROTOCOL_SHA, 'FROZEN_PROTOCOL_SHA_CHANGED')
        artifacts = load_193_artifacts()
        report = check_screen(list(records(args.inputs)), list(records(args.raw)), load_lowers(args.lower_witnesses), artifacts)
        report['original_artifacts_sha256'] = artifacts['inputs_sha256']
    except (ValueError, KeyError, TypeError, AssertionError, OverflowError, OSError) as error:
        report.update(pass_math=False, reason=str(error), error_type=type(error).__name__)
    after = {name: file_sha256(path) for name, path in inputs.items() if path.exists()}
    report['input_sha256_before'], report['input_sha256_after'] = before, after
    report['inputs_unchanged'] = before == after
    report['pass_math'] = report['pass_math'] and report['inputs_unchanged']
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    return 0 if report['pass_math'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
