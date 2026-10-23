"""Independent fixed-six working-row certificates; no producer or solver imports."""
import argparse
import collections
from fractions import Fraction as F
import hashlib
import json
import lzma
import math
from pathlib import Path
import struct
import time

ROOT = Path(__file__).resolve().parents[4]
PARENT = ROOT/'build/contact_direction_matched_support_20261023'
POINT = ROOT/'build/contact_direct_future_support_20261023'
OLD = ROOT/'build/contact_bernstein_development_probe_20261019'
PROTOCOL_SHA = 'a59af7828e63ac07c34615ae54c23805045880b51f81daa4b8465d1a956669f9'
MODELS = [0, 1, 78, 96, 107, 268]
QUERIES = [550, 552, 706, 742, 764, 1086]
REVISIONS = [0, 0, 59, 0, 72, 21]
KEYS = [[0, 0, 0, 0], [0, 1, 0, 0], [0, 2, 0, 157], [0, 3, 0, 0], [0, 4, 0, 27], [0, 5, 0, 166]]
INPUT_FIELDS = set('id matrix key frame_id rhs_revision observed_clock query_time time spec matrix_sha256 problem seed_rows q context original_query_id origin current_time curve direction controls objective_pad additive seed_receipt'.split())
CURRENT_FIELDS = set('id key frame_id rhs_revision observed_clock query_time time spec initial_rows initial_samples samples interval supports'.split())
SUPPORT_FIELDS = {'derivative', 'sign', 'tau', 'rows'}
TOLERANCE = F(1e-9)


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as source:
        for chunk in iter(lambda: source.read(1048576), b''):
            value.update(chunk)
    return value.hexdigest()


def pairs(items):
    out = {}
    for key, value in items:
        require(key not in out, 'duplicate JSON field: '+key)
        out[key] = value
    return out


def parse(value):
    return json.loads(value, object_pairs_hook=pairs,
                      parse_constant=lambda x: require(False, 'nonfinite JSON '+x))


def opened(path):
    return lzma.open(path, 'rb') if str(path).endswith('.xz') else Path(path).open('rb')


def load(path):
    with opened(path) as source:
        return parse(source.read())


def records(path):
    with opened(path) as source:
        for line in source:
            require(line.endswith(b'\n'), 'incomplete JSONL record')
            yield parse(line)


def integer(value, label):
    require(type(value) is int and value >= 0, 'invalid integer '+label)
    return value


def finite(value):
    require(type(value) in (int, float) and math.isfinite(value), 'nonfinite/nonnumeric value')
    return F(value)


def duration(value):
    require(finite(value) >= 0, 'negative duration')


def exact(a, b):
    require(type(a) is type(b), 'literal JSON type differs')
    if isinstance(a, dict):
        require(set(a) == set(b), 'literal JSON fields differ')
        for key in a:
            exact(a[key], b[key])
    elif isinstance(a, list):
        require(len(a) == len(b), 'literal JSON list size differs')
        for x, y in zip(a, b):
            exact(x, y)
    elif isinstance(a, float):
        finite(a); finite(b)
        require(struct.pack('<d', a) == struct.pack('<d', b), 'binary64 value differs')
    else:
        require(a == b, 'literal JSON value differs')


def matrix(problem):
    require(set(problem) == {'columns', 'a', 'b'}, 'unknown/incomplete complete matrix')
    n = integer(problem['columns'], 'columns')
    require(n in (2, 7) and len(problem['a']) == n*len(problem['b']) and 0 < len(problem['b']) <= 2048,
            'invalid complete matrix shape')
    a, b = list(map(finite, problem['a'])), list(map(finite, problem['b']))
    return [a[i*n:(i+1)*n] for i in range(len(b))], b


def matrix_sha(problem):
    matrix(problem)
    return hashlib.sha256(b''.join(struct.pack('<d', v) for v in problem['a']+problem['b'])).hexdigest()


def lower(problem, q, proof):
    """Recheck the old rational witness, never trust its PASS or scalar lower."""
    a, b = matrix(problem)
    point = [F(x) for x in proof['lower_point_exact']]
    q = list(map(finite, q))
    require(len(point) == len(q) == problem['columns'], 'lower witness shape differs')
    require(all(abs(x) <= 1 for x in point), 'exact lower outside unitbox')
    slacks = [rhs-sum((c*x for c, x in zip(row, point)), F(0)) for row, rhs in zip(a, b)]
    require(min(slacks) >= 0, 'exact lower violates full physical row')
    value = sum((c*x for c, x in zip(q, point)), F(0))
    require(value == F(proof['lower_exact']), 'old lower scalar disagrees with rechecked witness')
    return value, min(slacks)


def support(problem, q, weights):
    a, b = matrix(problem)
    require(len(weights) == len(b) and len(q) == problem['columns'], 'mapped support shape differs')
    weights, q = list(map(finite, weights)), list(map(finite, q))
    require(all(w >= 0 for w in weights), 'negative raw/mapped multiplier')
    rhs = sum((v*w for v, w in zip(b, weights)), F(0))
    residual = [v-sum((row[j]*w for row, w in zip(a, weights)), F(0)) for j, v in enumerate(q)]
    return rhs+sum(map(abs, residual), F(0)), rhs, residual


def seed_rows(problem, provenance):
    n, m = problem['columns'], len(problem['b'])
    if n == 2:
        require(m == 346 and provenance['initial_rows'] == 186, 'affine complete row layout differs')
        base = list(range(186, 190))+[344, 345]
    else:
        require(n == 7 and m == 384 and provenance['initial_rows'] == 214, 'harmonic complete row layout differs')
        base = list(range(12))+list(range(198, 228))+[382, 383]
    require(len(provenance['supports']) == 6, 'missing current-six seed support')
    seen, used = set(), set(base)
    for item in provenance['supports']:
        require(set(item) == SUPPORT_FIELDS and type(item['derivative']) is int and item['derivative'] in (0, 1, 2)
                and type(item['sign']) is int and item['sign'] in (-1, 1) and finite(item['tau']) == 0,
                'current seed is not a fixed current-six query')
        identity = item['derivative'], item['sign']
        require(identity not in seen, 'duplicated current-six support')
        seen.add(identity)
        require(isinstance(item['rows'], list) and len(item['rows']) == len(set(item['rows'])), 'duplicated seed row ID')
        for row in item['rows']:
            require(type(row) is int and 0 <= row < m, 'invalid seed row ID')
            used.add(row)
    return sorted(used), base, sorted(used-set(base))


def check_input(value, current, model, reference, axis):
    require(set(value) == INPUT_FIELDS and set(current) == CURRENT_FIELDS, 'unknown/oracle/missing input field')
    for key in ('id', 'matrix', 'frame_id', 'rhs_revision', 'original_query_id'):
        integer(value[key], key)
    for key in ('id', 'frame_id', 'rhs_revision', 'initial_rows', 'initial_samples', 'samples'):
        integer(current[key], 'current '+key)
    exact(value['key'], model['key']); exact(current['key'], model['key'])
    require(value['id'] == current['id'] == axis and type(value['id']) is int, 'unordered fixed-six input')
    require(value['matrix'] == model['index'] == MODELS[axis]
            and value['key'] == model['key'] == current['key'] == KEYS[axis]
            and value['rhs_revision'] == model['rhs_revision'] == current['rhs_revision'] == REVISIONS[axis],
            'stale/foreign model key or RHS version')
    require(value['frame_id'] == current['frame_id'] == model['frame_id'] == 193, 'foreign observation frame')
    for key in ('origin', 'current_time', 'observed_clock', 'query_time', 'time'):
        require(finite(value[key]) == F(1009.65), 'stale/noncausal input clock')
    for key in ('observed_clock', 'query_time', 'time'):
        exact(value[key], current[key])
    exact(value['problem'], model['problem'])
    exact(value['spec'], model['spec']); exact(current['spec'], model['spec'])
    require(value['matrix_sha256'] == model['matrix_sha256'] == matrix_sha(value['problem']), 'complete matrix SHA differs')
    require(current['samples'] == model['samples'] == 171 and current['initial_samples'] == model['initial_samples'] == 93
            and current['initial_rows'] == model['initial_rows'], 'physical observation/row layout differs')
    exact(current['interval'], model['interval'])
    require(value['original_query_id'] == reference['id'] == QUERIES[axis], 'selected original query differs')
    for key in ('q', 'context', 'curve', 'direction', 'controls', 'objective_pad', 'additive'):
        exact(value[key], reference[key])
    require(value['curve']['kind'] == 'current_state_taylor' and finite(value['curve']['reference']) == F(1009.65),
            'stale/changed quadratic reference')
    require(value['context'] == dict(leaf=MODELS[axis], axis=axis, derivative=0, sign=1, tau_index=1, tau=.16), 'foreign query clock/direction')
    expected, base, _ = seed_rows(value['problem'], current)
    exact(value['seed_rows'], expected)
    return expected, base


def frozen_inputs(run):
    """Bind all 275 versions, independently reselect six, and strip old solves."""
    protocol_path = run/'protocol_before_implementation.json'
    require(sha(protocol_path) == PROTOCOL_SHA, 'frozen working-row protocol differs')
    protocol = load(protocol_path)
    require(protocol['model_indices'] == MODELS and protocol['original_query_ids'] == QUERIES
            and protocol['old_coefficient_rows_used'] is False and protocol['oracle_lower_not_in_producer'] is True,
            'frozen six/strict-current rule differs')
    for name, digest in protocol['contract_sha256'].items():
        require(sha(ROOT/name) == digest, 'working-row contract differs: '+name)
    require(sha(POINT/'protocol_before_implementation.json') == '79d65718bf5c6abaa8e05b11e74d71f2377660c7e7ae13c81fa11fd7fe047f15',
            'qualified point protocol differs')
    old_protocol = load(POINT/'protocol_before_implementation.json')
    for name, digest in old_protocol['inputs_sha256'].items():
        require(sha(ROOT/name) == digest, 'qualified complete physical input differs: '+name)
    require(load(PARENT/'independent_physical_rows_report.json')['pass_complete_physical_rows'] is True,
            'complete physical constraints qualification missing')
    require(sha(POINT/'independent_report.json') == '39263dfd2cf2899ce262844647a2e01fa2b6d68f1df2247375f253506edd27fe',
            'qualified point proof report differs')
    report = load(POINT/'independent_report.json')
    require(report['pass_math'] is True and report['queries'] == 1100 and len(report['support_proofs']) == 1100,
            'qualified point proof incomplete')
    for name, digest in report['inputs_sha256'].items():
        require(sha(POINT/name) == digest, 'qualified point source differs: '+name)
    all_models = [v for v in records(PARENT/'models.jsonl.xz') if v['record'] == 'model']
    matrices, contexts = load(PARENT/'matrices.json.xz'), load(OLD/'leaf_contexts.json.xz')
    snapshot = load(PARENT/'snapshot.json.xz')
    require(len(all_models) == len(matrices) == len(contexts) == 275, 'missing/extra complete model')
    models, seen = {}, set()
    for i, (model, stored, context) in enumerate(zip(all_models, matrices, contexts)):
        key = [context[k] for k in ('episode', 'axis', 'generation', 'leaf')]
        require(model['index'] == stored['index'] == context['index'] == i and tuple(key) not in seen,
                'duplicate/unordered complete model')
        seen.add(tuple(key))
        require(model['key'] == stored['key'] == key and model['rhs_revision'] == stored['rhs_revision'] == context['rhs_revision']
                and model['frame_id'] == 193 and model['samples'] == 171 and model['initial_samples'] == 93,
                'full 275 key/history/RHS identity differs')
        exact(model['spec'], context['spec'])
        exact(model['problem'], {k: stored[k] for k in ('columns', 'a', 'b')})
        require(model['matrix_sha256'] == stored['matrix_sha256'] == matrix_sha(model['problem']), 'full 275 A/b SHA differs')
        require(context['current_time'] == snapshot['origin'] == snapshot['axes'][key[1]]['current_time'] == 1009.65,
                'full current observation clock differs')
        exact(context['mean_pva'], snapshot['axes'][key[1]]['curve']['mean_pva'])
        models[i] = model
    require(collections.Counter(m['key'][1] for m in all_models) == {0: 1, 1: 1, 2: 94, 3: 1, 4: 89, 5: 89},
            'original complete leaf partition differs')
    selected = [[] for _ in range(6)]
    for i, proof in enumerate(report['support_proofs']):
        require(type(proof['id']) is int and proof['id'] == i, 'old support proof order differs')
        c = proof['context']
        leaf, sign, ti = (i % 550)//2, 1 if i % 2 == 0 else -1, i//550
        require(c == dict(leaf=leaf, axis=models[leaf]['key'][1], derivative=0, sign=sign,
                          tau_index=ti, tau=(.15, .16)[ti]), 'old proof query identity differs')
        if ti == 1 and sign == 1:
            selected[c['axis']].append((-F(proof['gap_exact']), tuple(models[leaf]['key']), i, leaf))
    chosen = [min(items) for items in selected]
    require([v[2] for v in chosen] == QUERIES and [v[3] for v in chosen] == MODELS, 'six maximum-old-gap selection differs')
    references = {}
    for value in records(POINT/'support_raw.jsonl.xz'):
        if value['id'] in QUERIES:
            references[value['id']] = value
    native = {}
    point_requests = list(records(POINT/'direction_requests.jsonl.xz'))
    native_records = list(records(POINT/'direction_native.jsonl.xz'))
    require(len(point_requests) == len(native_records) == 1100 and len(references) == 6, 'point input/output count differs')
    for request, value in zip(point_requests, native_records):
        exact(request, value['input'])
        if request['id'] in QUERIES:
            native[request['id']] = value
    inputs, current = list(records(run/'inputs/screen.jsonl')), list(records(run/'inputs/current_rows.jsonl'))
    require(len(inputs) == len(current) == 6, 'fixed-six input/provenance count differs')
    raw_path = ROOT/'build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz'
    require(sha(raw_path) == '7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971', 'original causal current proof stream differs')
    sources = {}
    wanted = {tuple(key): axis for axis, key in enumerate(KEYS)}
    with opened(raw_path) as source:
        for line_number, literal in enumerate(source, 1):
            if b'"current_query_proof"' not in literal:
                continue
            event = parse(literal)
            key = tuple(event[k] for k in ('episode', 'axis', 'axis_generation', 'leaf'))
            if event['frame_id'] == 193 and key in wanted:
                axis = wanted[key]
                require(axis not in sources, 'duplicate original current proof')
                stripped = {k: event[k] for k in CURRENT_FIELDS-{'id', 'key', 'supports'}}
                stripped.update(id=axis, key=list(key), supports=[{k: v[k] for k in SUPPORT_FIELDS} for v in event['supports']])
                exact(stripped, current[axis])
                sources[axis] = (line_number, hashlib.sha256(literal).hexdigest())
    require(len(sources) == 6, 'missing final-version current proof')
    proofs = []
    for axis, value in enumerate(inputs):
        reference = references[QUERIES[axis]]
        exact(reference['direction'], native[QUERIES[axis]]['output'])
        exact(reference['q'], native[QUERIES[axis]]['output']['q'])
        expected_rows, base = check_input(value, current[axis], models[MODELS[axis]], reference, axis)
        seed = value['seed_receipt']
        expected_seed = dict(source_record='current_query_proof', source_path=str(raw_path.relative_to(ROOT)),
            source_line=sources[axis][0], source_literal_sha256=sources[axis][1], base_rows=base,
            current_support_rows=sorted({r for s in current[axis]['supports'] for r in s['rows']}), provenance_id=axis)
        exact(seed, expected_seed)
        proof = report['support_proofs'][QUERIES[axis]]
        lo, slack = lower(value['problem'], value['q'], proof)
        proofs.append(dict(lower_exact=str(lo), minimum_full_row_slack_exact=str(slack),
                           lower_point_exact=proof['lower_point_exact'], seed_rows=expected_rows))
    receipt = load(run/'prepare_receipt.json')
    require(receipt['protocol_sha256'] == PROTOCOL_SHA and receipt['old_coefficient_rows_used'] is False
            and receipt['old_numerical_solve_fields_in_producer'] is False, 'input preparation scope differs')
    for name, metadata in receipt['files'].items():
        require(sha(run/name) == metadata['sha256'] and (run/name).stat().st_size == metadata['bytes'], 'prepared input receipt differs')
    return inputs, proofs, dict(complete_models=275, selected_model_indices=MODELS, original_query_ids=QUERIES,
        current_rows_only=True, oracle_points_supplied_to_producer=False, new_protocol_sha256=PROTOCOL_SHA,
        input_sha256=sha(run/'inputs/screen.jsonl'), current_rows_sha256=sha(run/'inputs/current_rows.jsonl'))


def real(value):
    if type(value) in (int, float):
        return float(value)
    require(value in ('NaN', '+Infinity', '-Infinity'), 'invalid raw numerical token')
    return {'NaN': math.nan, '+Infinity': math.inf, '-Infinity': -math.inf}[value]


def exported(value):
    return value if math.isfinite(value) else ('NaN' if math.isnan(value) else '+Infinity' if value > 0 else '-Infinity')


def runtime_expected(problem, q, rows, raw):
    """Reproduce only the documented binary64 screening path, never a lower."""
    fields = {'valid', 'status', 'iterations', 'primal', 'dual', 'certified_bound',
              'prepare_s', 'solve_s', 'certify_s', 'total_s'}
    require(set(raw) == fields and type(raw['valid']) is bool and type(raw['status']) is int
            and type(raw['iterations']) is int and isinstance(raw['primal'], list)
            and isinstance(raw['dual'], list), 'unknown/invalid raw backend schema')
    for key in ('prepare_s', 'solve_s', 'certify_s', 'total_s'):
        duration(raw[key])
    primal, dual = [real(x) for x in raw['primal']], [real(x) for x in raw['dual']]
    bound = real(raw['certified_bound'])
    n, m = problem['columns'], len(problem['b'])
    out = dict(pass_=False, reason='', numeric_checked=False, raw_nonnegative=False,
        max_full_violation=None, max_box_violation=None, numeric_objective=None,
        mapped_dual=None, bound=None)
    if len(dual) == len(rows):
        mapped = [0.]*m
        for row, weight in zip(rows, raw['dual']):
            mapped[row] = weight
        out['mapped_dual'] = mapped
    if len(primal) == n and all(map(math.isfinite, primal)):
        full_violation, box_violation, objective = 0., 0., 0.
        for i, b in enumerate(problem['b']):
            value = -b
            for j in range(n):
                value += problem['a'][i*n+j]*primal[j]
            if not math.isfinite(value):
                full_violation = value
                break
            full_violation = max(full_violation, value)
        for j in range(n):
            box_violation = max(box_violation, abs(primal[j])-1.)
            objective += q[j]*primal[j]
        out.update(numeric_checked=True, max_full_violation=exported(full_violation),
                   max_box_violation=exported(box_violation), numeric_objective=exported(objective))
    out['raw_nonnegative'] = len(dual) == len(rows) and all(map(math.isfinite, dual)) and all(w >= 0 for w in dual)
    reason = None
    if raw['status'] != 0:
        reason = 'SOLVER_STATUS'
    elif len(primal) != n or len(dual) != len(rows):
        reason = 'SOLVER_SHAPE'
    elif not all(map(math.isfinite, primal+dual)):
        reason = 'SOLVER_NONFINITE'
    else:
        if not out['raw_nonnegative']:
            reason = 'NEGATIVE_RAW_DUAL'
        elif not raw['valid'] or not math.isfinite(bound) or not 0 <= raw['iterations'] <= 100:
            reason = 'SOLVER_INVALID'
        elif any(type(out[k]) not in (int, float) for k in ('max_full_violation', 'max_box_violation', 'numeric_objective')):
            reason = 'NUMERIC_NONFINITE'
        elif out['max_full_violation'] > 1e-9:
            reason = 'FULL_ROW_VIOLATION'
        elif out['max_box_violation'] > 1e-9:
            reason = 'UNITBOX_VIOLATION'
    out['pass_'] = reason is None
    out['reason'] = reason or 'ACCEPTED'
    out['pass'] = out.pop('pass_')
    return out


def containment(total, parts):
    values = [float(finite(v)) for v in [total]+parts]
    require(all(v >= 0 for v in values), 'negative timing phase')
    rounding = sum((F(math.ulp(v)) for v in values), F(0))
    require(sum(map(F, values[1:]), F(0)) <= F(values[0])+rounding, 'timing phases exceed enclosing wall')


def check_attempt(attempt, value, kind):
    require(set(attempt) == {'kind', 'problem_rows', 'raw', 'exception', 'runtime', 'stage_s'}
            and attempt['kind'] == kind, 'unknown/reordered/extra solver attempt')
    rows = value['seed_rows'] if kind == 'subset' else list(range(len(value['problem']['b'])))
    exact(attempt['problem_rows'], rows)
    runtime = attempt['runtime']
    require(set(runtime) == {'pass', 'reason', 'numeric_checked', 'raw_nonnegative', 'max_full_violation',
        'max_box_violation', 'numeric_objective', 'mapped_dual', 'bound'}, 'unknown runtime inspection field')
    stages = attempt['stage_s']
    require(set(stages) == {'build', 'solver_call', 'full_check_certificate', 'total'}, 'unknown attempt timing field')
    containment(stages['total'], [stages[k] for k in ('build', 'solver_call', 'full_check_certificate')])
    if attempt['exception'] is not None:
        require(isinstance(attempt['exception'], str) and attempt['exception']
                and (attempt['raw'] is None or isinstance(attempt['raw'], dict)), 'invalid retained exception attempt')
        expected = dict(pass_=False, reason='SOLVER_EXCEPTION', numeric_checked=False,
            raw_nonnegative=False, max_full_violation=None, max_box_violation=None,
            numeric_objective=None, mapped_dual=None, bound=None)
        expected['pass'] = expected.pop('pass_')
    else:
        require(isinstance(attempt['raw'], dict), 'missing original raw backend result')
        expected = runtime_expected(value['problem'], value['q'], rows, attempt['raw'])
    for key in expected:
        if key != 'bound':
            exact(runtime[key], expected[key])
    accepted = runtime['reason'] == 'ACCEPTED'
    if accepted:
        require(runtime['pass'] is True and expected['raw_nonnegative'] is True, 'raw status/negative dual was admitted')
        bound, rhs, residual = support(value['problem'], value['q'], runtime['mapped_dual'])
        require(finite(runtime['bound']) >= bound and finite(attempt['raw']['certified_bound']) >= bound,
                'support upper underbounds exact full-row residual certificate')
        return dict(accepted=True, bound=runtime['bound'], certificate_exact=str(bound), rhs_exact=str(rhs),
            residual_exact=list(map(str, residual)), residual_l1_exact=str(sum(map(abs, residual), F(0))))
    require(runtime['pass'] is False and runtime['bound'] is None, 'failed attempt has consumable bound')
    return dict(accepted=False, reason=runtime['reason'])


def check_result(result, value, old_proof, mode):
    fields = {'attempts', 'selected_attempt', 'valid', 'bound', 'mapped_dual', 'primal', 'fallback_used',
        'record', 'id', 'mode', 'input', 'seed_rows', 'upper', 'H_s', 'source_gate_pass', 'full_offline_goal_pass', 'adoptable'}
    require(set(result) == fields and result['record'] == 'working_row_result' and result['mode'] == mode,
            'unknown result schema/mode')
    exact(result['input'], value); exact(result['id'], value['id']); exact(result['seed_rows'], value['seed_rows'])
    require(result['H_s'] == 0 and result['source_gate_pass'] is False and result['full_offline_goal_pass'] is False
            and result['adoptable'] is False, 'screen result overclaims source/adoption qualification')
    attempts = result['attempts']
    require(isinstance(attempts, list) and 1 <= len(attempts) <= (2 if mode == 'work' else 1), 'invalid solver/fallback attempt count')
    inspected = [check_attempt(attempt, value, 'subset' if mode == 'work' and i == 0 else 'fallback' if mode == 'work' else 'full')
                 for i, attempt in enumerate(attempts)]
    if mode == 'work':
        require(len(attempts) == (1 if inspected[0]['accepted'] else 2), 'missing fallback or fallback after runtime acceptance')
    require(result['fallback_used'] is (len(attempts) == 2), 'fallback flag differs from actual attempts')
    selected = next((i for i, proof in enumerate(inspected) if proof['accepted']), None)
    exact(result['selected_attempt'], selected)
    require(result['valid'] is (selected is not None), 'final valid flag differs from original attempts')
    if selected is None:
        require(all(result[k] is None for k in ('bound', 'mapped_dual', 'primal', 'upper')), 'failed query exposes a consumable result')
        return dict(id=value['id'], pass_math=False, reason='NO_RUNTIME_ACCEPTED_ATTEMPT', attempts=inspected)
    chosen = attempts[selected]
    for key in ('bound', 'mapped_dual'):
        exact(result[key], chosen['runtime'][key])
    exact(result['primal'], chosen['raw']['primal'])
    upper = finite(result['bound'])
    require(finite(result['upper']) >= upper+finite(value['additive'][1]), 'physical padded upper underbound')
    lo = F(old_proof['lower_exact'])
    gap = upper-lo
    require(gap >= 0, 'support upper contradicts rechecked exact lower')
    tolerance = F(1e-7)*max(F(1), abs(lo))
    return dict(id=value['id'], pass_math=gap <= tolerance, reason='PASS' if gap <= tolerance else 'TIGHTNESS_GAP',
        subset_only_pass=mode == 'work' and selected == 0, fallback_used=result['fallback_used'],
        lower_exact=str(lo), upper_exact=str(upper), gap_exact=str(gap), tolerance_exact=str(tolerance),
        numeric_primal_is_not_certified_lower=True, attempts=inspected)


def check_raw(path, inputs, lower_proofs, mode):
    source = list(records(path))
    require(len(source) == 13, 'missing/extra fixed-six result/timing/summary record')
    proofs, timings = [], []
    for i, value in enumerate(inputs):
        result, timing = source[2*i:2*i+2]
        proofs.append(check_result(result, value, lower_proofs[i], mode))
        fields = {'record', 'id', 'parse_s', 'validation_s', 'query_solve_s', 'result_encode_s',
            'result_write_flush_s', 'query_through_result_flush_s', 'deadline_s', 'over_deadline', 'adoptable', 'H_s'}
        require(set(timing) == fields and timing['record'] == 'working_row_timing'
                and type(timing['id']) is int and timing['id'] == i, 'unknown/unordered timing record')
        containment(timing['query_through_result_flush_s'], [timing[k] for k in ('parse_s', 'validation_s', 'query_solve_s', 'result_encode_s', 'result_write_flush_s')])
        containment(timing['query_solve_s'], [a['stage_s']['total'] for a in result['attempts']])
        require(finite(timing['deadline_s']) == F(.05) and timing['over_deadline'] is (timing['query_through_result_flush_s'] > .05)
                and timing['adoptable'] is False and timing['H_s'] == 0, 'timing deadline/adoption scope differs')
        timings.append(timing)
    summary = source[-1]
    accepted = sum(item['valid'] for item in source[0:12:2])
    fallbacks = sum(item['fallback_used'] for item in source[0:12:2])
    fields = {'record', 'mode', 'queries', 'accepted', 'fallbacks', 'all_valid', 'process_through_before_summary_s',
        'outer_wall_is_complete_cost', 'H_s', 'source_gate_pass', 'full_offline_goal_pass', 'adoptable'}
    require(set(summary) == fields and summary['record'] == 'working_row_summary' and summary['mode'] == mode
            and type(summary['queries']) is int and summary['queries'] == 6 and type(summary['accepted']) is int
            and summary['accepted'] == accepted and type(summary['fallbacks']) is int and summary['fallbacks'] == fallbacks
            and summary['all_valid'] is (accepted == 6) and summary['outer_wall_is_complete_cost'] is True,
            'fixed-six summary differs')
    require(summary['H_s'] == 0 and summary['source_gate_pass'] is False and summary['full_offline_goal_pass'] is False
            and summary['adoptable'] is False, 'summary overclaims source/adoption scope')
    containment(summary['process_through_before_summary_s'], [t['query_through_result_flush_s'] for t in timings])
    return dict(pass_math=all(p['pass_math'] for p in proofs), queries=6, accepted=accepted, fallbacks=fallbacks,
        subset_only_passes=sum(p.get('subset_only_pass', False) for p in proofs), proofs=proofs, timings=timings,
        process_through_before_summary_s=summary['process_through_before_summary_s'], raw_sha256=sha(path))


def check_outer(run, raw, report, mode, path):
    value = load(path)
    fields = {'mode', 'argv', 'exit_code', 'failure', 'start_monotonic_ns', 'end_monotonic_ns', 'outer_wall_ns',
        'binary_sha256', 'input_sha256', 'raw_path', 'raw_sha256', 'stderr_path', 'stderr_sha256', 'runner_sha256',
        'environment', 'scope', 'excluded', 'H_s', 'source_gate_pass', 'full_offline_goal_pass'}
    require(set(value) == fields, 'unknown/missing complete outer receipt field')
    protocol = load(run/'protocol_before_execution.json')
    require(value['mode'] == mode and value['argv'] == [protocol['binary'], '--'+mode]
            and value['binary_sha256'] == protocol['binary_sha256'] == sha(Path(protocol['binary']))
            and value['input_sha256'] == protocol['input_sha256'] == sha(run/'inputs/screen.jsonl')
            and Path(protocol['input']).resolve() == (run/'inputs/screen.jsonl').resolve(), 'outer executable/input provenance differs')
    require(value['failure'] is None and type(value['exit_code']) is int
            and value['exit_code'] == (0 if report['accepted'] == 6 else 1), 'source failure/timeout or exit differs')
    start, end, wall = [integer(value[k], k) for k in ('start_monotonic_ns', 'end_monotonic_ns', 'outer_wall_ns')]
    require(end-start == wall and wall > 0, 'outer clock accounting differs')
    require(F(wall, 10**9) >= finite(report['process_through_before_summary_s']), 'outer wall omits native processing')
    require(Path(value['raw_path']).resolve() == Path(raw).resolve() and value['raw_sha256'] == sha(raw)
            and Path(value['stderr_path']).resolve() == Path(raw).with_name('native_stderr.txt').resolve()
            and value['stderr_sha256'] == sha(value['stderr_path']), 'complete raw/stderr binding differs')
    require(value['runner_sha256'] == sha(Path(__file__).with_name('run_screen.py'))
            and value['environment'] == protocol['environment'], 'complete runner/environment differs')
    require(value['scope'] == 'protocol/read/hash/input/open/spawn/all6/native proofs/output flush/close/fsync/child exit'
            and value['excluded'] == ['receipt and post-run provenance hashing', 'static input preparation',
                'causal source initialization/update/reacquisition', 'remaining3850/source/control/plant'], 'complete timing scope differs')
    require(value['H_s'] == 0 and value['source_gate_pass'] is False and value['full_offline_goal_pass'] is False,
            'outer cost receipt overclaims qualification')
    return value


def check_cost_pairs(run, path, inputs, lower_proofs, first_report, first_outer):
    require(first_report['pass_math'] is True, 'cost pairs forbidden after first-work mathematical failure')
    manifest = load(path)
    require(set(manifest) == {'pairs'} and isinstance(manifest['pairs'], list) and len(manifest['pairs']) == 3,
            'cost screen requires exactly three frozen pairs')
    order = (('full', 'work'), ('work', 'full'), ('full', 'work'))
    reports, previous_end, seen = [], first_outer['end_monotonic_ns'], set()
    for pair, modes in zip(manifest['pairs'], order):
        require(isinstance(pair, list) and len(pair) == 2, 'missing fixed cost pair member')
        members = {}
        for item, mode in zip(pair, modes):
            require(set(item) == {'mode', 'raw', 'receipt'} and item['mode'] == mode, 'fixed cold pair order differs')
            raw = Path(item['raw']).resolve()
            require(raw not in seen, 'cost sample repeated/reused across fixed pairs')
            seen.add(raw)
            report = check_raw(raw, inputs, lower_proofs, mode)
            require(report['pass_math'] is True, 'paired sample fails mathematical gate')
            receipt = check_outer(run, raw, report, mode, Path(item['receipt']))
            require(receipt['start_monotonic_ns'] >= previous_end, 'cold paired processes overlap or precede first mathematical run')
            previous_end = receipt['end_monotonic_ns']
            members[mode] = dict(raw=str(raw), receipt=receipt, math=report)
        full, work = [members[k]['receipt']['outer_wall_ns'] for k in ('full', 'work')]
        reports.append(dict(pass_cost=F(work) <= F(4, 5)*full, complete_work_over_full_exact=str(F(work, full)), members=members))
    return dict(pass_cost=all(v['pass_cost'] for v in reports), pairs=reports, ratio_limit_exact='4/5',
                all_fallback_cost_included=True, no_cost_samples_discarded=True)


def verify(run, raw, cost_pairs=None):
    start = time.monotonic()
    inputs, lower_proofs, identity = frozen_inputs(run)
    first = check_raw(raw, inputs, lower_proofs, 'work')
    outer = check_outer(run, raw, first, 'work', raw.with_name('outer_receipt.json'))
    costs = check_cost_pairs(run, cost_pairs, inputs, lower_proofs, first, outer) if cost_pairs else None
    return dict(pass_math=first['pass_math'], pass_screen=first['pass_math'] and costs is not None and costs['pass_cost'],
        first_work=first, first_work_outer=outer, identity=identity, costs=costs,
        stop_without_cost_pairs_or_3850=not first['pass_math'], cost_gate_pending=first['pass_math'] and costs is None,
        no_new_LP_or_GT_execution=True, oracle_lower_only_in_independent_evaluation=True,
        old_160ms_window_not_requalified_here=True, H_s=0, source_gate_pass=False,
        actual_adoption_or_contact_qualified=False, full_offline_goal_pass=False,
        independent_wall_s=time.monotonic()-start)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', required=True, type=Path)
    parser.add_argument('--raw', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--cost-pairs', type=Path)
    args = parser.parse_args()
    try:
        report = verify(args.run.resolve(), args.raw.resolve(), args.cost_pairs)
    except (ValueError, KeyError, TypeError, IndexError, OverflowError, AssertionError, OSError) as error:
        report = dict(pass_math=False, pass_screen=False, reason=str(error), error_type=type(error).__name__,
            stop_without_cost_pairs_or_3850=True, H_s=0, source_gate_pass=False, full_offline_goal_pass=False)
    with args.output.open('x') as target:
        json.dump(report, target, indent=2, allow_nan=False)
        target.write('\n')
    print(json.dumps({k: report[k] for k in ('pass_math', 'pass_screen', 'source_gate_pass', 'full_offline_goal_pass')}), flush=True)
    raise SystemExit(0 if report['pass_math'] and (args.cost_pairs is None or report['pass_screen']) else 1)


if __name__ == '__main__':
    main()
