import lzma
import hashlib
"""Pure analytic and tampering checks, with no native API or LP calls."""
import math
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import verify_api as v


class AnalyticCertificateTests(unittest.TestCase):
    def setUp(self):
        self.a = [[2., 0.], [-1., 0.], [0., 4.], [0., -2.]]
        self.b = [1., .75, 3., 1.]
        self.rows = v.complete_rows(self.a)
        self.bounds = self.b+[1.]*4

    def test_positive_negative_scaled_support_certificates(self):
        for q, row, weight, exact in [([1., 0.], 0, .5, '.5'), ([-1., 0.], 1, 1., '.75'),
                                      ([0., 1.], 2, .25, '.75'), ([0., -1.], 3, .5, '.5')]:
            w = [0.]*8; w[row] = weight
            result = v.support_math(self.rows, self.bounds, q, w)
            self.assertEqual(v.F(result['exact_upper']), v.F(exact))
            self.assertGreaterEqual(v.fraction(result['U'][1]), v.F(exact))

    def test_nonnegative_residual_covers_non_equal_solution(self):
        w = [0.]*8; w[0] = .49
        result = v.support_math(self.rows, self.bounds, [1., 0.], w)
        self.assertGreater(v.F(result['exact_upper']), v.F('.5'))

    def test_raw_negative_micro_negative_and_nonfinite_refused(self):
        for value in [-1., -math.ulp(0.), math.nan, math.inf, -math.inf, 'NaN', True]:
            w = [0.]*8; w[0] = value
            self.assertFalse(v.strict_weights(w, 8))
        self.assertFalse(v.strict_weights([0.]*7, 8))

    def test_phase_empty_and_zero_s_refused(self):
        rows = v.complete_rows([[1., 0.], [-1., 0.]])
        w = [.5, .5, 0., 0., 0., 0.]
        result = v.phase_math(rows, [-.25, -.25]+[1.]*4, w, [0, 1], 2)
        self.assertGreater(result['D'][0], 1e-10)
        self.assertEqual(v.F(result['exact_lower']), v.F('.25'))
        with self.assertRaisesRegex(ValueError, 'PHYSICAL_SUM_POSITIVE'):
            v.phase_math(rows, [-.25, -.25]+[1.]*4, [0.]*6, [0, 1], 2)

    def test_appended_physical_after_box_enters_physical_s(self):
        rows = v.complete_rows([[1., 0.], [-1., 0.]])+[[1., 0.]]
        w = [0., .5, 0., 0., 0., 0., .5]
        result = v.phase_math(rows, [.25, .5]+[1.]*4+[-.75], w, [0, 1, 6], 2)
        self.assertEqual(v.F(result['exact_lower']), v.F('.125'))
        wrong = v.phase_math(rows, [.25, .5]+[1.]*4+[-.75], w, [0, 1, 2], 2)
        self.assertEqual(v.F(wrong['exact_lower']), v.F('.25'))
        self.assertNotEqual(result['S_I'], wrong['S_I'])

    def test_phase_strict_nonempty_and_boundary_unknown(self):
        a = [[1., 0.], [-1., 0.]]
        self.assertTrue(v.strict_point(a, [.25, .5], [-.125, 0.]))
        self.assertFalse(v.strict_point(a, [0., 0.], [0., 0.]))

    def test_full_rows_and_box_keep_original_numerical_gate(self):
        full, box = v.numeric_primal(self.a, self.b, [.6, 0.])
        self.assertGreater(full, 1e-9); self.assertEqual(box, 0.)
        full, box = v.numeric_primal([[0., 0.]], [1.], [1.01, 0.])
        self.assertEqual(full, 0.); self.assertGreater(box, 1e-9)

    def test_abort_deadline_status_and_over100_never_admitted(self):
        args = (0, 2, False, False, False, [1., 0.], 2)
        self.assertTrue(v.native_guard(*args))
        for index, value in [(0, 6), (1, 101), (2, True), (3, True), (4, True)]:
            changed = list(args); changed[index] = value
            self.assertFalse(v.native_guard(*changed))

    def test_exact_interval_and_bit_sign_tampering_refused(self):
        with self.assertRaisesRegex(ValueError, 'OUTER'):
            v.exact_inside(v.F(1), [0., .9], 'OUTER')
        with self.assertRaisesRegex(ValueError, 'BIT'):
            v.same_number(0., -0., 'BIT')


HERE = Path(__file__).resolve().parent
BUNDLE = json.loads(lzma.decompress((HERE/'fixtures/scaled_cost_readback.json.xz').read_bytes()))
TEMP_FIXTURE = tempfile.TemporaryDirectory()
PROFILE = Path(TEMP_FIXTURE.name)/'profile.json'
PROTOCOL = Path(TEMP_FIXTURE.name)/'protocol.json'
PROFILE.write_text(BUNDLE['profile_json'])
PROTOCOL.write_text(BUNDLE['protocol_json'])


def synthetic_records():
    """Assemble all fixed public-API records from analytic witnesses, without LP."""
    baseline = json.loads(PROFILE.read_text())
    profile = dict(baseline['after_presolve_none_profile'], get_verbose=0)
    records = [dict(record='qualification_begin', schema='persistent_dual_synthetic_api_v1', version=[5, 5, 2, 5],
        profile_sha256=v.PROFILE_SHA, expected_objects=7, expected_solves=14, actual_data_or_source_or_GT=False)]
    current = None; callback_count = 0
    for index in range(14):
        case = v.expected_case(index);n = case['n'];m = len(case['b'])+2*n;rows = n+int(case['phase'])
        if current != case['model_id']:
            current = case['model_id']
            records.append(dict(record='model_created', model_id=current, n=n, phase=case['phase'], A=case['A'], b=case['b'],
                profile_initial=baseline['default_profile'], profile_configured=profile))
        if index in (5, 6, 9):
            update = dict(record='model_update', model_id=current, operation=('actual_b_objective' if index == 5 else 'append_physical_after_boxes'),
                physical_id=(0 if index == 5 else len(case['b'])-1), A=case['A'], b=case['b'])
            if index != 5:update['library_column'] = m
            records.append(update)
        before = 1 if index == 1 else 0
        columns = [dict(c, lower=0., upper=profile['get_infinite']) for c in v.expected_columns(case, index)]
        records.append(dict(record='solve_begin', name=case['name'], model_id=current, n=n, phase=case['phase'],
            A=case['A'], b=case['b'], q=case['q'], rhs=case['rhs'], library_columns=columns,
            profile_before=profile, iterations_before=before))
        sample = dict(iterations=(100 if index == 12 else 0), elapsed_ns=10,
            budget_reached=(index == 12), deadline_reached=(index == 13))
        callback_count += 1
        records.append(dict(record='callback_checkpoint', name=case['name'], sample=sample))
        after = 100 if index == 12 else (0 if index in (1, 13) else 1)
        result = dict(record='solve_result', name=case['name'], model_id=current, status=(6 if index >= 12 else 0),
            iterations_before=before, iterations_after=after, solve_ns=1000, callback_limit=100,
            deadline_ns=(0 if index == 13 else 1000000000), callback_samples=[sample], callback_budget=index == 12,
            callback_deadline=index == 13, callback_error=False, profile_after=profile,
            getter_success=dict(variables=index < 12, dual_solution=index < 12, basis=index < 12),
            raw_w=None, raw_dual_solution=None, row_dual=None, basis=None, objective='NaN', guard_valid=False,
            certificate=None, semantic_pass=True, errors=[])
        if index < 12:
            w = [0.]*m
            if index in (0, 1, 5):w[0] = .5
            elif index == 2:w[1] = 1.
            elif index == 3:w[2] = .25
            elif index == 4:w[3] = .5
            elif index == 6:w[4] = 1.
            elif index == 7:w[0] = .25
            elif index == 9:w[1] = .5;w[2] = .5
            else:w[0] = .5;w[1] = .5
            raw = [w[column['canonical_index']] for column in columns]
            if index <= 7:
                u = [0., 0.]
                coordinate = 1 if index in (3, 4, 6) else 0
                u[coordinate] = case['optimum']*(-1 if index in (2, 4) else 1)
                own = v.support_math(v.all_rows(case), case['b']+[1.]*(2*n), case['q'], w)
                cert = {key:([list(x) for x in own[key]] if key == 'C' else list(own[key])) for key in ('B', 'C', 'U')}
                objective = case['optimum']
            else:
                objective = {8:.375, 9:-.125, 10:-.25, 11:0.}[index]
                u = [{8:-.125, 9:-.625, 10:0., 11:0.}[index], 0., objective]
                own = v.phase_math(v.all_rows(case), case['b']+[1.]*(2*n), w, list(range(len(case['b']))), n)
                cert = {key:([list(x) for x in own[key]] if key == 'C' else list(own[key])) for key in ('B', 'C', 'S_I', 'D')}
                violations = []
                for row, bound in zip(case['A'], case['b']):
                    value = v.point(0)
                    for coefficient, coordinate in zip(row, u):value = v.add(value, v.mul(v.point(coefficient), v.point(coordinate)))
                    violations.append(list(v.sub(value, v.point(bound))))
                naive = 0.
                for weight in raw[:len(case['b'])]:naive += weight
                cert.update(strict_point=index == 8, point_row_violations=violations, naive_first_m_sum=naive,
                    classification={8:'NONEMPTY', 9:'EMPTY', 10:'EMPTY', 11:'UNKNOWN'}[index])
            result.update(raw_w=raw, raw_dual_solution=[0.]+u+[0.]*m, row_dual=u, basis=[0]*(1+rows+m),
                objective=objective, guard_valid=True, certificate=cert)
        records.append(result)
    raw_names = ['finite_nonnegative', 'reject_negative', 'reject_nan', 'reject_positive_infinity', 'reject_negative_infinity', 'reject_wrong_shape']
    raw_values = [[0., 1., math.ulp(0.)], [-math.ulp(0.)], ['NaN'], ['+Infinity'], ['-Infinity'], [0.]]
    sizes = [3, 1, 1, 1, 1, 2]
    raw_cases = [dict(name=name, raw_weights=raw, expected_size=size, actual_accepted=i == 0)
                 for i, (name, raw, size) in enumerate(zip(raw_names, raw_values, sizes))]
    admission = []
    for name, status, iterations, budget, deadline, error in [('normal', 0, 1, False, False, False), ('status_failure', 6, 1, False, False, False),
        ('over_100', 0, 101, False, False, False), ('budget_reached', 0, 100, True, False, False), ('deadline_reached', 0, 1, False, True, False),
        ('callback_error', 0, 1, False, False, True)]:
        admission.append(dict(name=name, status=status, iterations=iterations, budget=budget, deadline=deadline, callback_error=error,
            raw_weights=[0.], expected_size=1, actual_accepted=name == 'normal'))
    tests = {name:True for name in raw_names};tests['zero_no_solve'] = dict(q=[0., 0.], weights=[0., 0.], upper=0., primal=[])
    records.append(dict(record='guard_tests', tests=tests, raw_guard_cases=raw_cases, admission_cases=admission, solve_calls=0))
    records.append(dict(record='qualification_summary', **{'pass':True}, errors=[], objects=7, solve_calls=14,
        api_call_counts=v.expected_api_counts(profile, callback_count), H_s=0, adoptable=False, source_gate_pass=False, full_offline_goal_pass=False))
    return records, baseline


class CompleteSchemaTests(unittest.TestCase):
    def test_all14cases7objects_math_mapping_callbacks_profile_and_summary(self):
        records, baseline = synthetic_records()
        report = v.verify(records, baseline)
        self.assertTrue(report['pass_synthetic_API_math'])
        self.assertEqual((report['objects'], report['native_solves'], len(report['cases'])), (7, 14, 14))
        self.assertEqual([r.get('classification') for r in report['cases'][8:12]], ['NONEMPTY', 'EMPTY', 'EMPTY', 'UNKNOWN'])
        self.assertFalse(report['source_gate_pass'])

    def test_fullstream_truncated_extra_count_and_summary_scope_rejected(self):
        for change in ('truncated', 'extra', 'count', 'scope', 'unknown_summary'):
            records, baseline = synthetic_records()
            if change == 'truncated':records.pop()
            elif change == 'extra':records.append(dict(record='qualification_summary'))
            elif change == 'count':records[-1]['api_call_counts']['solve'] = 13
            elif change == 'scope':records[-1]['source_gate_pass'] = True
            else:records[-1]['unknown'] = 1
            with self.subTest(change=change), self.assertRaises(ValueError):v.verify(records, baseline)

    def test_original_model_q_and_afterbox_physical_mapping_tampering(self):
        for change in ('b', 'q', 'kind', 'upper', 'profile'):
            records, baseline = synthetic_records()
            begin = next(r for r in records if r['record'] == 'solve_begin' and r['name'] == 'phase_appended_empty')
            if change == 'b':begin['b'] = begin['b'][:-1]+[-.7]
            elif change == 'q':begin['q'] = [0., 0.]
            elif change == 'kind':begin['library_columns'][-1]['kind'] = 'box'
            elif change == 'upper':begin['library_columns'][-1]['upper'] = 1.
            else:begin['profile_before'] = dict(begin['profile_before'], get_simplextype=10)
            with self.subTest(change=change), self.assertRaises(ValueError):v.verify(records, baseline)

    def test_raw_sign_dual_u_certificate_s_and_deadline_forgery_rejected(self):
        for change in ('negative', 'dual', 'upper', 'S_I', 'status', 'deadline', 'callback_sticky', 'guard_raw'):
            records, baseline = synthetic_records()
            result = next(r for r in records if r['record'] == 'solve_result' and r['name'] == 'phase_appended_empty')
            if change == 'negative':result['raw_w'][0] = -math.ulp(0.)
            elif change == 'dual':result['row_dual'][0] = 1.
            elif change == 'upper':result['certificate']['D'][0] = 1.
            elif change == 'S_I':result['certificate']['S_I'] = [.5, .5]
            elif change == 'status':result['status'] = 6
            elif change == 'deadline':result['callback_deadline'] = True
            elif change == 'callback_sticky':result['callback_samples'][0]['budget_reached'] = True
            else:next(r for r in records if r['record'] == 'guard_tests')['raw_guard_cases'][1]['actual_accepted'] = True
            with self.subTest(change=change), self.assertRaises(ValueError):v.verify(records, baseline)

    def test_actual_cli_success_and_truncated_extra_tamper_failures_no_solver(self):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            for change in ('good', 'truncated', 'extra', 'tamper'):
                records, _ = synthetic_records()
                if change == 'truncated':records.pop()
                elif change == 'extra':records.append(dict(record='unexpected'))
                elif change == 'tamper':records[-1]['solve_calls'] = 15
                raw, output = directory/(change+'.jsonl'), directory/(change+'.report.json')
                raw.write_text(''.join(json.dumps(r, allow_nan=False)+'\n' for r in records))
                completed = subprocess.run([sys.executable, '-B', str(HERE/'verify_api.py'), '--raw', str(raw),
                    '--profile', str(PROFILE), '--protocol', str(PROTOCOL), '--output', str(output)], capture_output=True, text=True)
                self.assertEqual(completed.returncode, 0 if change == 'good' else 1, completed.stdout+completed.stderr)
                report = json.loads(output.read_text())
                self.assertEqual(report['pass_synthetic_API_math'], change == 'good')
                self.assertTrue(report['inputs_unchanged'])

    def test_postdeadline_without_callback_detection_equal_and_above_rejected(self):
        for elapsed in (1000000000, 1000000001):
            records, baseline = synthetic_records()
            result = next(r for r in records if r['record'] == 'solve_result' and r['name'] == 'support_positive')
            self.assertFalse(result['callback_deadline'])
            result['solve_ns'] = elapsed
            with self.subTest(elapsed=elapsed), self.assertRaisesRegex(ValueError, 'RAW_GUARD'):
                v.verify(records, baseline)


class ActualScaledReadbackTests(unittest.TestCase):
    def test_contract_hash_is_explicit(self):
        self.assertEqual(len(v.CANONICAL_CONTRACT_SHA),64)
        self.assertEqual(bytes.fromhex(v.CANONICAL_CONTRACT_SHA).hex(),v.CANONICAL_CONTRACT_SHA)

    def actual(self):
        raw=BUNDLE['raw_jsonl'].encode()
        self.assertEqual(hashlib.sha256(raw).hexdigest(),BUNDLE['identities']['raw'])
        self.assertEqual(hashlib.sha256(PROFILE.read_bytes()).hexdigest(),BUNDLE['identities']['profile'])
        self.assertEqual(hashlib.sha256(PROTOCOL.read_bytes()).hexdigest(),BUNDLE['identities']['protocol'])
        self.assertFalse(BUNDLE['original_failure']['pass_synthetic_API_math'])
        self.assertEqual(BUNDLE['original_failure']['reason'],'NATIVE_COLUMN_MAPPING:cost')
        return [json.loads(line) for line in raw.splitlines()],json.loads(PROFILE.read_text())

    def test_actual_complete_raw_certificates(self):
        records,baseline=self.actual()
        report=v.verify(records,baseline)
        self.assertTrue(report['pass_synthetic_API_math'])
        self.assertEqual(len(report['cost_readback_differences']),12)
        self.assertFalse(report['exact_cost_readback_identity'])
        self.assertFalse(report['original_frozen_API_gate_pass'])
        self.assertEqual(len(report['cases']),14)
        self.assertFalse(report['source_gate_pass'])

    def test_canonical_b_identity_stays_bit_strict(self):
        records,baseline=self.actual()
        begin=next(r for r in records if r['record']=='solve_begin')
        begin['b'][1]=math.nextafter(begin['b'][1],math.inf)
        with self.assertRaisesRegex(ValueError,'BEGIN_IDENTITY:b'):
            v.verify(records,baseline)

    def test_cost_is_diagnostic_but_original_certificate_is_mandatory(self):
        records,baseline=self.actual()
        begin=next(r for r in records if r['record']=='solve_begin')
        begin['library_columns'][0]['cost']+=100.
        report=v.verify(records,baseline)
        self.assertEqual(len(report['cost_readback_differences']),13)
        result=next(r for r in records if r['record']=='solve_result')
        result['certificate']['U'][1]-=.01
        with self.assertRaisesRegex(ValueError,'SUPPORT_U'):
            v.verify(records,baseline)

    def test_nonfinite_or_wrong_typed_cost_diagnostic_is_refused(self):
        for value in ('NaN',math.nan,math.inf,True):
            records,baseline=self.actual()
            begin=next(r for r in records if r['record']=='solve_begin')
            begin['library_columns'][0]['cost']=value
            with self.subTest(value=value),self.assertRaisesRegex(ValueError,'FINITE_NUMBER'):
                v.verify(records,baseline)

    def test_native_mapping_and_other_coefficients_stay_strict(self):
        for key in ('library_column','physical_id','coefficients'):
            records,baseline=self.actual()
            begin=next(r for r in records if r['record']=='solve_begin')
            column=begin['library_columns'][0]
            column[key]=[1.,0.] if key=='coefficients' else 99
            with self.subTest(key=key),self.assertRaisesRegex(ValueError,'NATIVE_COLUMN_MAPPING'):
                v.verify(records,baseline)


if __name__ == '__main__':
    unittest.main()
