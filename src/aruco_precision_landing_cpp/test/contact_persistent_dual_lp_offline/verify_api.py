"""Independent exact/nextafter reader for the fixed pure-synthetic LP API probe.

Uses only the standard library, original hard-coded analytic examples and raw
public API outputs. Numeric cost readback is diagnostic; original A/b/q and all
certificates remain authoritative. It never invokes a solver.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import struct
import os
from collections import Counter


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def number(value):
    require(type(value) in (int, float) and math.isfinite(value), 'FINITE_NUMBER')
    return float(value)


def integer(value, minimum=0):
    require(type(value) is int and value >= minimum, 'INTEGER')
    return value


def fraction(value):
    return F(number(value))


def bits(value):
    return struct.pack('<d', number(value))


def same_number(actual, expected, reason):
    require(bits(actual) == bits(expected), reason)


def point(value):
    value = number(value)
    return (value, value)


def interval(lo, hi):
    lo, hi = number(lo), number(hi)
    require(lo <= hi, 'INTERVAL_ORDER')
    return (lo, hi)


def add(a, b):
    return interval(math.nextafter(a[0]+b[0], -math.inf), math.nextafter(a[1]+b[1], math.inf))


def sub(a, b):
    return interval(math.nextafter(a[0]-b[1], -math.inf), math.nextafter(a[1]-b[0], math.inf))


def neg(a):
    return (-a[1], -a[0])


def mul(a, b):
    values = [a[0]*b[0], a[0]*b[1], a[1]*b[0], a[1]*b[1]]
    return interval(math.nextafter(min(values), -math.inf), math.nextafter(max(values), math.inf))


def div(a, b):
    require(not b[0] <= 0 <= b[1], 'ZERO_DIVISOR')
    return mul(a, interval(math.nextafter(1/b[1], -math.inf), math.nextafter(1/b[0], math.inf)))


def magnitude(a):
    return max(abs(a[0]), abs(a[1]))


def same_interval(actual, expected, reason):
    require(type(actual) is list and len(actual) == 2, reason+':SHAPE')
    for a, e in zip(actual, expected):
        same_number(a, e, reason)


def exact_inside(actual, enclosure, reason):
    require(fraction(enclosure[0]) <= actual <= fraction(enclosure[1]), reason)


def complete_rows(a):
    n = len(a[0]) if a else 0
    return a + [[float((j == coordinate)*sign) for j in range(n)]
                for coordinate in range(n) for sign in (1, -1)]


def strict_weights(weights, count):
    return (type(weights) is list and len(weights) == count and
            all(type(w) in (int, float) and math.isfinite(w) and w >= 0 for w in weights))


def sums(a, b, weights, n):
    require(strict_weights(weights, len(b)), 'STRICT_RAW_WEIGHTS')
    require(len(a) == len(b) and all(len(row) == n for row in a), 'COMPLETE_ROWS')
    c, rhs = [point(0) for _ in range(n)], point(0)
    exact_c, exact_rhs = [F(0) for _ in range(n)], F(0)
    for row, bound, weight in zip(a, b, weights):
        if weight == 0:
            continue
        rhs = add(rhs, mul(point(weight), point(bound)))
        exact_rhs += fraction(weight)*fraction(bound)
        for j in range(n):
            c[j] = add(c[j], mul(point(weight), point(row[j])))
            exact_c[j] += fraction(weight)*fraction(row[j])
    exact_inside(exact_rhs, rhs, 'RHS_OUTER')
    for x, box in zip(exact_c, c):
        exact_inside(x, box, 'COLUMN_OUTER')
    return rhs, c, exact_rhs, exact_c


def support_math(a, b, q, weights):
    n = len(q)
    rhs, c, exact_rhs, exact_c = sums(a, b, weights, n)
    upper = rhs
    for j in range(n):
        upper = add(upper, point(magnitude(sub(point(q[j]), c[j]))))
    exact_upper = exact_rhs+sum((abs(fraction(q[j])-exact_c[j]) for j in range(n)), F(0))
    require(exact_upper <= fraction(upper[1]), 'SUPPORT_UPPER_OUTER')
    return dict(B=rhs, C=c, U=upper, exact_upper=str(exact_upper))


def phase_math(a, b, weights, physical_ids, n):
    rhs, c, exact_rhs, exact_c = sums(a, b, weights, n)
    s = point(0)
    exact_s = F(0)
    for row_id in physical_ids:
        s = add(s, point(weights[row_id]))
        exact_s += fraction(weights[row_id])
    exact_inside(exact_s, s, 'PHYSICAL_SUM_OUTER')
    require(s[0] > 0, 'PHYSICAL_SUM_POSITIVE')
    numerator = neg(rhs)
    for column in c:
        numerator = sub(numerator, point(magnitude(column)))
    lower = div(numerator, s)
    exact_lower = (-exact_rhs-sum(map(abs, exact_c), F(0)))/exact_s
    require(fraction(lower[0]) <= exact_lower, 'PHASE_LOWER_OUTER')
    return dict(B=rhs, C=c, S_I=s, D=lower, exact_lower=str(exact_lower))


def numeric_primal(a, b, u):
    require(all(type(x) in (int, float) and math.isfinite(x) for x in u), 'RAW_PRIMAL_FINITE')
    full = 0.0
    for row, bound in zip(a, b):
        value = -number(bound)
        for coefficient, coordinate in zip(row, u):
            value += number(coefficient)*number(coordinate)
        require(math.isfinite(value), 'NUMERIC_PRIMAL_OVERFLOW')
        full = max(full, value)
    box = max([0.0]+[abs(number(x))-1 for x in u])
    return full, box


def strict_point(a, b, u):
    if any(abs(number(x)) > 1 for x in u):
        return False
    for row, bound in zip(a, b):
        value = point(0)
        for coefficient, coordinate in zip(row, u):
            value = add(value, mul(point(coefficient), point(coordinate)))
        if sub(value, point(bound))[1] > 0:
            return False
    return True


def native_guard(status, iterations, budget, deadline, callback_error, weights, count):
    require(type(budget) is bool and type(deadline) is bool and type(callback_error) is bool, 'CALLBACK_FLAGS')
    return (type(status) is int and status == 0 and type(iterations) is int and 0 <= iterations <= 100 and
            not budget and not deadline and not callback_error and strict_weights(weights, count))


BASE_A = [[2., 0.], [-1., 0.], [0., 4.], [0., -2.]]
BASE_B = [1., .75, 3., 1.]
NAMES = ['support_positive', 'support_positive_repeat', 'support_negative',
         'support_y_positive', 'support_y_negative', 'support_real_b_updated',
         'support_appended_physical', 'support_changed_A_rebuild',
         'phase_nonempty', 'phase_appended_empty', 'phase_empty',
         'phase_boundary_unknown', 'iteration_abort', 'deadline_abort']


def expected_case(index):
    require(type(index) is int and 0 <= index < 14, 'CASE_INDEX')
    a, b, phase, n, q, optimum = [row[:] for row in BASE_A], BASE_B[:], False, 2, [1., 0.], .5
    model = 'support_transaction'
    if index == 2:
        q, optimum = [-1., 0.], .75
    elif index in (3, 6):
        q, optimum = [0., 1.], (.75 if index == 3 else .25)
    elif index == 4:
        q, optimum = [0., -1.], .5
    if index >= 5:
        b[0] = .5
        if index == 5:
            optimum = .25
    if index in (6, 7):
        a.append([0., 1.]); b.append(.25)
    if index == 7:
        model = 'changed_A_rebuild'; a[0][0] = 4.; optimum = .125
    if 8 <= index <= 11:
        a, b, phase, q, optimum = [[1., 0.], [-1., 0.]], [.25, .5], True, [], None
        model = 'phase_nonempty_then_appended_empty'
        if index == 9:
            a.append([1., 0.]); b.append(-.75)
        elif index == 10:
            model = 'phase_empty'; b = [-.25, -.25]
        elif index == 11:
            model = 'phase_boundary_unknown'; b = [0., 0.]
    if index >= 12:
        a, b, n, q, optimum = [], [], 128, [1.]*128, None
        model = ('iteration_abort_capability' if index == 12 else 'deadline_abort_capability')
    return dict(name=NAMES[index], model_id=model, n=n, phase=phase, A=a, b=b,
                q=q, rhs=([0., 0., 1.] if phase else q), optimum=optimum)


def same_tree(actual, expected, reason):
    if type(expected) is dict:
        require(type(actual) is dict and set(actual) == set(expected), reason+':KEYS')
        for key in expected:
            same_tree(actual[key], expected[key], reason+':'+key)
    elif type(expected) is list:
        require(type(actual) is list and len(actual) == len(expected), reason+':SHAPE')
        for a, e in zip(actual, expected):
            same_tree(a, e, reason)
    elif type(expected) in (int, float):
        same_number(actual, expected, reason)
    else:
        require(type(actual) is type(expected) and actual == expected, reason)


def expected_columns(case, index):
    n, m = case['n'], len(case['b'])
    ids = [('physical', i, None, 0) for i in range(m)]
    boxes = [('box', None, j, sign) for j in range(n) for sign in (1, -1)]
    if index in (6, 9):
        ids = ids[:-1]+boxes+ids[-1:]
    else:
        ids += boxes
    columns = []
    for position, (kind, physical, coordinate, sign) in enumerate(ids, 1):
        if kind == 'physical':
            values = case['A'][physical][:]+([1.] if case['phase'] else [])
            cost, canonical = case['b'][physical], physical
        else:
            values = [float((j == coordinate)*sign) for j in range(n)]+([0.] if case['phase'] else [])
            cost, canonical = 1., m+2*coordinate+(sign == -1)
        columns.append(dict(library_column=position, kind=kind, physical_id=physical,
                            coordinate=coordinate, sign=sign, canonical_index=canonical,
                            coefficients=values, cost=cost))
    return columns


PROFILE_SHA = 'e0227eed0953ed35efd2f22adef34dcfd1b922f6aa5a3bf055d017571628c1e7'
PROTOCOL_SHA = 'a241d4b8ce5b8ace745857e747040d1a822b84debd3bb4f4e324b35c86c62191'
CANONICAL_CONTRACT_SHA = 'ffe9ade0da91c85c85402444bd15a635acb25e56c9f857dd2af06a6cdc680133'


def keys(record, expected, reason):
    require(type(record) is dict and set(record) == set(expected.split()), reason+':KEYS')


def canonical_weights(case, index, raw):
    require(type(raw) is list and len(raw) == len(case['b'])+2*case['n'], 'RAW_WEIGHT_SHAPE')
    out = [None]*len(raw)
    for column, value in zip(expected_columns(case, index), raw):
        out[column['canonical_index']] = value
    require(all(x is not None for x in out), 'CANONICAL_WEIGHT_COVERAGE')
    return out


def all_rows(case):
    n = case['n']
    return case['A']+[[float((j == coordinate)*sign) for j in range(n)]
                      for coordinate in range(n) for sign in (1, -1)]


def check_begin(begin, case, index, profile):
    keys(begin, 'record name model_id n phase A b q rhs library_columns profile_before iterations_before', 'BEGIN')
    for key in ('name', 'model_id', 'n', 'phase', 'A', 'b', 'q', 'rhs'):
        same_tree(begin[key], case[key], 'BEGIN_IDENTITY:'+key)
    same_tree(begin['profile_before'], profile, 'PROFILE_BEFORE')
    integer(begin['iterations_before'])
    expected = expected_columns(case, index)
    require(type(begin['library_columns']) is list and len(begin['library_columns']) == len(expected), 'COLUMN_COUNT')
    differences = []
    for actual, column in zip(begin['library_columns'], expected):
        column = dict(column, lower=0., upper=profile['get_infinite'])
        require(type(actual) is dict and set(actual) == set(column), 'NATIVE_COLUMN_MAPPING:KEYS')
        returned_cost = number(actual['cost'])
        # get_mat reverses floating scaling. Its cost is not the original b used
        # by the independent certificate, even when this readback differs by 1 ULP.
        same_tree({k: v for k, v in actual.items() if k != 'cost'},
                  {k: v for k, v in column.items() if k != 'cost'}, 'NATIVE_COLUMN_MAPPING')
        if bits(returned_cost) != bits(column['cost']):
            differences.append(dict(name=case['name'], library_column=column['library_column'],
                original_cost=column['cost'], returned_cost=returned_cost,
                exact_returned_minus_original=str(fraction(returned_cost)-fraction(column['cost']))))
    return differences


def check_callbacks(result, checkpoints):
    samples = result['callback_samples']
    require(type(samples) is list, 'CALLBACK_SAMPLES')
    budget = deadline = False
    previous_ns = previous_iterations = -1
    expected_checkpoints = []
    for index, sample in enumerate(samples):
        keys(sample, 'iterations elapsed_ns budget_reached deadline_reached', 'CALLBACK_SAMPLE')
        iterations, elapsed = integer(sample['iterations']), integer(sample['elapsed_ns'])
        require(iterations >= previous_iterations and elapsed >= previous_ns, 'CALLBACK_MONOTONIC')
        require(elapsed <= integer(result['solve_ns']), 'CALLBACK_WITHIN_SOLVE')
        budget |= iterations >= 100
        deadline |= elapsed >= result['deadline_ns']
        require(type(sample['budget_reached']) is bool and sample['budget_reached'] == budget, 'CALLBACK_STICKY_BUDGET')
        require(type(sample['deadline_reached']) is bool and sample['deadline_reached'] == deadline, 'CALLBACK_STICKY_DEADLINE')
        if index == 0 or budget or deadline:
            expected_checkpoints.append(dict(record='callback_checkpoint', name=result['name'], sample=sample))
        previous_ns, previous_iterations = elapsed, iterations
    same_tree(checkpoints, expected_checkpoints, 'CALLBACK_CHECKPOINTS')
    require(type(result['callback_budget']) is bool and result['callback_budget'] == budget, 'FINAL_BUDGET')
    require(type(result['callback_deadline']) is bool and result['callback_deadline'] == deadline, 'FINAL_DEADLINE')
    require(result['callback_error'] is False, 'CALLBACK_ERROR')
    if samples:
        require(result['iterations_after'] >= previous_iterations, 'ITERATION_AFTER_CALLBACK')
    return len(samples)


def check_result(result, begin, case, index, profile, checkpoints):
    keys(result, 'record name model_id status iterations_before iterations_after solve_ns callback_limit deadline_ns callback_samples callback_budget callback_deadline callback_error profile_after getter_success raw_w raw_dual_solution row_dual basis objective guard_valid certificate semantic_pass errors', 'RESULT')
    require(result['record'] == 'solve_result', 'RESULT_RECORD')
    require(result['name'] == case['name'] and result['model_id'] == case['model_id'], 'RESULT_IDENTITY')
    require(type(result['status']) is int, 'STATUS_INTEGER')
    integer(result['iterations_after']);integer(result['solve_ns'])
    require(result['iterations_before'] == begin['iterations_before'], 'ITERATION_BEFORE_LINK')
    require(type(result['callback_limit']) is int and result['callback_limit'] == 100, 'CALLBACK_LIMIT')
    require(type(result['deadline_ns']) is int and result['deadline_ns'] == (0 if index == 13 else 1000000000), 'DEADLINE_PROFILE')
    same_tree(result['profile_after'], profile, 'PROFILE_AFTER')
    require(result['semantic_pass'] is True and result['errors'] == [], 'PRODUCER_SEMANTIC_FAILURE')
    samples = check_callbacks(result, checkpoints)
    getter = result['getter_success']
    keys(getter, 'variables dual_solution basis', 'GETTER_SUCCESS')
    require(all(type(value) is bool for value in getter.values()), 'GETTER_BOOL')
    m, rows = len(case['b'])+2*case['n'], case['n']+int(case['phase'])
    if getter['variables']:
        require(type(result['raw_w']) is list and len(result['raw_w']) == m, 'RAW_W_SHAPE')
    else:
        require(result['raw_w'] is None, 'UNAVAILABLE_W')
    if getter['dual_solution']:
        raw, dual = result['raw_dual_solution'], result['row_dual']
        require(type(raw) is list and len(raw) == 1+rows+m and type(dual) is list and len(dual) == rows, 'RAW_DUAL_SHAPE')
        same_tree(dual, raw[1:1+rows], 'ROW_DUAL_RAW_LINK')
    else:
        require(result['raw_dual_solution'] is None and result['row_dual'] is None, 'UNAVAILABLE_DUAL')
    if getter['basis']:
        basis = result['basis']
        require(type(basis) is list and len(basis) == 1+rows+m and all(type(x) is int for x in basis), 'RAW_BASIS_SHAPE')
    else:
        require(result['basis'] is None, 'UNAVAILABLE_BASIS')
    guard = (result['solve_ns'] < result['deadline_ns'] and all(getter.values()) and native_guard(result['status'], result['iterations_after'],
             result['callback_budget'], result['callback_deadline'], result['callback_error'], result['raw_w'], m)
             and all(type(v) in (int, float) and math.isfinite(v) for v in result['row_dual']))
    require(type(result['guard_valid']) is bool and result['guard_valid'] == guard, 'RAW_GUARD')
    if index >= 12:
        require(not guard and result['status'] != 0 and result['certificate'] is None, 'ABORT_ADMITTED')
        require(result['callback_budget'] if index == 12 else result['callback_deadline'], 'REQUIRED_ABORT_NOT_OBSERVED')
        return dict(name=case['name'], pass_math=True, intentional_abort=True, callback_samples=samples)
    require(guard, 'NORMAL_NATIVE_GUARD')
    number(result['objective'])
    weights = canonical_weights(case, index, result['raw_w'])
    a, b = all_rows(case), case['b']+[1.]*(2*case['n'])
    cert, dual = result['certificate'], result['row_dual']
    require(type(cert) is dict, 'MISSING_CERTIFICATE')
    if not case['phase']:
        keys(cert, 'B C U', 'SUPPORT_CERTIFICATE')
        own = support_math(a, b, case['q'], weights)
        for key in ('B', 'U'):
            same_interval(cert[key], own[key], 'SUPPORT_'+key)
        same_tree(cert['C'], [list(x) for x in own['C']], 'SUPPORT_C')
        lower = fraction(case['optimum'])
        upper = fraction(cert['U'][1])
        require(lower <= upper and upper-lower <= F(1, 10000000)*max(F(1), abs(lower)), 'ANALYTIC_SUPPORT_GAP')
        full, box = numeric_primal(case['A'], case['b'], dual)
        require(full <= 1e-9 and box <= 1e-9, 'ORIGINAL_FULL_NUMERIC_GATE')
        value = sum((fraction(q)*fraction(u) for q, u in zip(case['q'], dual)), F(0))
        require(abs(value-lower) <= F(1, 1000000000), 'ORIGINAL_UNIT_ROW_DUAL')
        require(abs(fraction(result['objective'])-lower) <= F(1, 1000000000), 'NATIVE_OBJECTIVE_MAPPING')
        if index == 6:
            require(number(result['raw_w'][-1]) > 0, 'APPENDED_PHYSICAL_UNUSED')
        if index == 0:
            require(result['iterations_after'] > 0, 'COLD_ITERATIONS')
        if index == 1:
            require(begin['iterations_before'] > 0 and result['iterations_after'] == 0, 'REPEAT_COUNTER_RESET')
        return dict(name=case['name'], pass_math=True, upper_exact=str(upper), analytic_lower_exact=str(lower), callback_samples=samples)
    keys(cert, 'B C S_I D strict_point point_row_violations naive_first_m_sum classification', 'PHASE_CERTIFICATE')
    own = phase_math(a, b, weights, list(range(len(case['b']))), case['n'])
    for key in ('B', 'S_I', 'D'):
        same_interval(cert[key], own[key], 'PHASE_'+key)
    same_tree(cert['C'], [list(x) for x in own['C']], 'PHASE_C')
    strict = strict_point(case['A'], case['b'], dual[:case['n']])
    require(type(cert['strict_point']) is bool and cert['strict_point'] == strict, 'PHASE_STRICT_POINT')
    violations = []
    if all(abs(number(x)) <= 1 for x in dual[:case['n']]):
        for row, bound in zip(case['A'], case['b']):
            value = point(0)
            for coefficient, coordinate in zip(row, dual):
                value = add(value, mul(point(coefficient), point(coordinate)))
            violations.append(list(sub(value, point(bound))))
    same_tree(cert['point_row_violations'], violations, 'PHASE_POINT_VIOLATIONS')
    naive = 0.
    for weight in result['raw_w'][:len(case['b'])]:
        naive += number(weight)
    same_number(cert['naive_first_m_sum'], naive, 'NAIVE_DIAGNOSTIC')
    classification = 'NONEMPTY' if strict else ('EMPTY' if own['D'][0] > 1e-10 else 'UNKNOWN')
    require(cert['classification'] == classification == {8:'NONEMPTY', 9:'EMPTY', 10:'EMPTY', 11:'UNKNOWN'}[index], 'PHASE_CLASSIFICATION')
    expected_t = {8:F(3, 8), 9:F(-1, 8), 10:F(-1, 4), 11:F(0)}[index]
    require(abs(fraction(dual[-1])-expected_t) <= F(1, 1000000000), 'PHASE_T_SIGN')
    require(abs(fraction(result['objective'])-expected_t) <= F(1, 1000000000), 'PHASE_NATIVE_OBJECTIVE')
    if index == 9:
        require(number(result['raw_w'][-1]) > 0 and abs(naive-own['S_I'][0]) > .1, 'APPENDED_PHASE_KIND_DIAGNOSTIC')
    return dict(name=case['name'], pass_math=True, classification=classification, lower_exact=own['exact_lower'], callback_samples=samples)


def check_guards(record):
    keys(record, 'record tests raw_guard_cases admission_cases solve_calls', 'GUARD_TESTS')
    require(record['record'] == 'guard_tests' and type(record['solve_calls']) is int and record['solve_calls'] == 0, 'GUARD_SCOPE')
    names = ['finite_nonnegative', 'reject_negative', 'reject_nan', 'reject_positive_infinity', 'reject_negative_infinity', 'reject_wrong_shape']
    values = [[0., 1., math.ulp(0.)], [-math.ulp(0.)], ['NaN'], ['+Infinity'], ['-Infinity'], [0.]]
    sizes = [3, 1, 1, 1, 1, 2]
    require(type(record['raw_guard_cases']) is list and len(record['raw_guard_cases']) == 6, 'RAW_GUARD_CASES')
    for actual, name, raw, size in zip(record['raw_guard_cases'], names, values, sizes):
        expected = dict(name=name, raw_weights=raw, expected_size=size, actual_accepted=strict_weights(raw, size))
        same_tree(actual, expected, 'GUARD_RAW_IDENTITY')
    expected_tests = {name:True for name in names}
    expected_tests['zero_no_solve'] = dict(q=[0., 0.], weights=[0., 0.], upper=0., primal=[])
    same_tree(record['tests'], expected_tests, 'GUARD_AND_ZERO_RESULTS')
    params = [('normal', 0, 1, False, False, False), ('status_failure', 6, 1, False, False, False),
              ('over_100', 0, 101, False, False, False), ('budget_reached', 0, 100, True, False, False),
              ('deadline_reached', 0, 1, False, True, False), ('callback_error', 0, 1, False, False, True)]
    require(type(record['admission_cases']) is list and len(record['admission_cases']) == len(params), 'ADMISSION_CASES')
    for actual, (name, status, iterations, budget, deadline, error) in zip(record['admission_cases'], params):
        expected = dict(name=name, status=status, iterations=iterations, budget=budget, deadline=deadline,
                        callback_error=error, raw_weights=[0.], expected_size=1,
                        actual_accepted=native_guard(status, iterations, budget, deadline, error, [0.], 1))
        same_tree(actual, expected, 'ADMISSION_GUARD')


def expected_api_counts(profile, callback_samples):
    counts = Counter()
    for name in profile:
        name = ('get_multiprice' if name.startswith('get_multiprice_') else
                'get_mip_gap' if name.startswith('get_mip_gap_') else name)
        counts[name] += 42
    counts.update(dict(lp_solve_version=1, make_lp=7, delete_lp=7, set_presolve=7, set_verbose=7,
                       set_obj_fn=1, set_rh_vec=14, put_abortfunc=28, solve=14, get_Nrows=14,
                       get_Ncolumns=14, get_variables=14, get_dual_solution=14, get_basis=14,
                       get_objective=14, get_total_iter=28+callback_samples, set_maxpivot=0))
    unique = set()
    for index in range(14):
        case = expected_case(index)
        rows, columns = case['n']+int(case['phase']), len(case['b'])+2*case['n']
        if case['model_id'] not in unique:
            unique.add(case['model_id']);counts['set_constr_type'] += rows
            counts['add_column'] += columns
        elif index in (6, 9):
            counts['add_column'] += 1
        counts['get_rh'] += rows
        counts['get_mat'] += (rows+1)*columns
        counts['get_lowbo'] += columns;counts['get_upbo'] += columns
    return dict(counts)


def verify(records, baseline):
    require(type(records) is list and records, 'EMPTY_STREAM')
    profile = dict(baseline['after_presolve_none_profile'], get_verbose=0)
    position = 0

    def take(record):
        nonlocal position
        require(position < len(records), 'TRUNCATED_STREAM:'+record)
        value = records[position];position += 1
        require(type(value) is dict and value.get('record') == record, 'RECORD_ORDER:'+record)
        return value

    same_tree(take('qualification_begin'), dict(record='qualification_begin', schema='persistent_dual_synthetic_api_v1',
        version=[5, 5, 2, 5], profile_sha256=PROFILE_SHA, expected_objects=7, expected_solves=14,
        actual_data_or_source_or_GT=False), 'QUALIFICATION_BEGIN')
    reports, current_model, objects, callbacks = [], None, 0, 0
    cost_differences = []
    for index in range(14):
        case = expected_case(index)
        if current_model != case['model_id']:
            created = take('model_created');objects += 1;current_model = case['model_id']
            same_tree(created, dict(record='model_created', model_id=case['model_id'], n=case['n'], phase=case['phase'],
                A=case['A'], b=case['b'], profile_initial=baseline['default_profile'], profile_configured=profile), 'MODEL_CREATED')
        if index in (5, 6, 9):
            expected = dict(record='model_update', model_id=case['model_id'],
                operation=('actual_b_objective' if index == 5 else 'append_physical_after_boxes'),
                physical_id=(0 if index == 5 else len(case['b'])-1), A=case['A'], b=case['b'])
            if index != 5:
                expected['library_column'] = len(case['b'])+2*case['n']
            same_tree(take('model_update'), expected, 'MODEL_UPDATE')
        begin = take('solve_begin')
        cost_differences.extend(check_begin(begin, case, index, profile))
        checkpoints = []
        while position < len(records) and records[position].get('record') == 'callback_checkpoint':
            checkpoints.append(take('callback_checkpoint'))
        result = take('solve_result')
        checked = check_result(result, begin, case, index, profile, checkpoints)
        callbacks += checked['callback_samples'];reports.append(checked)
    check_guards(take('guard_tests'))
    summary = take('qualification_summary')
    keys(summary, 'record pass errors objects solve_calls api_call_counts H_s adoptable source_gate_pass full_offline_goal_pass', 'SUMMARY')
    require(summary['pass'] is True and summary['errors'] == [], 'SUMMARY_FAILED')
    require(type(summary['objects']) is int and summary['objects'] == objects == 7, 'MODEL_TOTAL')
    require(type(summary['solve_calls']) is int and summary['solve_calls'] == 14, 'SOLVE_TOTAL')
    for flag in ('adoptable', 'source_gate_pass', 'full_offline_goal_pass'):
        require(summary[flag] is False, 'SCOPE:'+flag)
    require(type(summary['H_s']) in (int, float) and summary['H_s'] == 0, 'SCOPE:H_s')
    counts = expected_api_counts(profile, callbacks)
    require(type(summary['api_call_counts']) is dict and set(summary['api_call_counts']) == set(counts), 'API_COUNTS_KEYS')
    for name, count in counts.items():
        require(integer(summary['api_call_counts'][name]) == count, 'API_COUNT:'+name)
    require(position == len(records), 'EXTRA_RECORDS')
    return dict(pass_synthetic_API_math=True, objects=objects, native_solves=14, cases=reports,
                canonical_contract_sha256=CANONICAL_CONTRACT_SHA,
                cost_readback_differences=cost_differences,
                exact_cost_readback_identity=not cost_differences,
                original_frozen_API_gate_pass=False,
                complete_raw_and_analytic_identity=True, original_profile_unchanged=True,
                strict_raw_guards_pass=True, budget_deadline_rejection_pass=True,
                no_API_solver_or_actual_input_execution_by_reader=True, H_s=0, adoptable=False,
                source_gate_pass=False, full_offline_goal_pass=False)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--raw', type=Path, required=True)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--protocol', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    sources = [Path(__file__).resolve(), args.raw.resolve(), args.profile.resolve(), args.protocol.resolve()]
    before = {str(path):sha(path) for path in sources}
    try:
        require(sha(args.profile) == PROFILE_SHA, 'PROFILE_SHA')
        require(sha(args.protocol) == PROTOCOL_SHA, 'PROTOCOL_SHA')
        data = args.raw.read_bytes()
        require(data.endswith(b'\n') and b'\n\n' not in data, 'COMPLETE_JSONL')
        def reject_constant(value):
            raise ValueError('NONSTANDARD_JSON:'+value)
        records = [json.loads(line, parse_constant=reject_constant) for line in data.splitlines()]
        report = verify(records, json.loads(args.profile.read_text()))
        code = 0
    except Exception as error:
        report = dict(pass_synthetic_API_math=False, reason=str(error), exception=type(error).__name__,
                      H_s=0, adoptable=False, source_gate_pass=False, full_offline_goal_pass=False)
        code = 1
    after = {str(path):sha(path) for path in sources}
    report.update(input_sha256_before=before, input_sha256_after=after, inputs_unchanged=before == after)
    if before != after:
        report['pass_synthetic_API_math'] = False;report['reason'] = 'INPUT_CHANGED';code = 1
    with args.output.open('x') as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False);stream.write('\n')
        stream.flush();os.fsync(stream.fileno())
    print(json.dumps(dict(output=str(args.output), pass_synthetic_API_math=report['pass_synthetic_API_math'], exit_code=code)))
    return code


if __name__ == '__main__':
    raise SystemExit(main())
