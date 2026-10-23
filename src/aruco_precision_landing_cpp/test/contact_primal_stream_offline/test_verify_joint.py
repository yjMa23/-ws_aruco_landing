"""Pure synthetic admission tests; no LP, source, producer or real query execution."""
import copy
import unittest
import verify_joint as v


def raw(primal, dual, valid=True, status=0):
    return dict(valid=valid, status=status, iterations=1, primal=primal, dual=dual,
                certified_bound=1., prepare_s=0., solve_s=0., certify_s=0., total_s=0.)


def support():
    return dict(query_id=0, q=[1., 0.], valid=True, reason='ACCEPTED', accepted_source='DISCOVERY_BASIS',
                rows=[0, 3], weights=[1., 0.], raw_rows=[0, 3], raw_lambda=[1., 0.], raw_primal=[.5, 0.], primal=[.5, 0.], bound=.5,
                discovery=dict(stop=1, pivots=0, initial=3, backend_attempted=False, backend=None, basis_s=0., scan_s=0., pivot_s=0., certify_s=0., total_s=0.),
                guard_backend_attempted=False, guard_backend=None, total_s=0.)


def phase():
    return dict(state=1, reason='CERTIFIED_NONEMPTY', point=[0., 0.], weights=[], bound=None,
                ls_certified=True, backend_attempted=False, backend=None, retry_attempted=False, retry=None,
                candidate=dict(point=[0., 0.], rank=2, total_s=0.), total_s=0.)


class SupportChecks(unittest.TestCase):
    def setUp(self):
        self.p = dict(columns=2, a=[1., 0.], b=[.5])
        self.q = dict(id=0, q=[1., 0.])
        self.s = support()

    def check(self, point=('1/2', '0')):
        return v.check_support(self.p, self.q, self.s, list(point) if point is not None else None)

    def test_exact_upper_and_independent_lower(self):
        report = self.check()
        self.assertTrue(report['pass_math'])
        self.assertEqual(report['gap_exact'], '0')
        self.assertTrue(report['numeric_primal_not_used_as_lower'])

    def test_lower_pending_without_oracle(self):
        report = self.check(None)
        self.assertFalse(report['pass_math'])
        self.assertTrue(report['lower_pending'])

    def test_implicit_unitbox_mapping(self):
        self.q['q'] = self.s['q'] = [0., 1.]
        self.s.update(weights=[0., 1.], raw_lambda=[0., 1.], raw_primal=[0., 1.], primal=[0., 1.], bound=1.)
        self.assertTrue(self.check(('0', '1'))['pass_math'])
        self.s['rows'] = self.s['raw_rows'] = [0, 2]
        with self.assertRaises(ValueError):
            self.check(('0', '1'))

    def test_tiny_negative_and_clipping_are_rejected(self):
        self.s['raw_lambda'][0] = -1e-30
        self.s['weights'][0] = 0.
        with self.assertRaises(ValueError):
            self.check()
        self.s['weights'][0] = -1e-30
        with self.assertRaises(ValueError):
            self.check()

    def test_nonfinite_and_integer_rows(self):
        self.s['weights'][0] = float('nan')
        with self.assertRaises(ValueError):
            self.check()
        for row in (True, .5, 2**40, -1):
            self.s = support()
            self.s['rows'][0] = row
            with self.assertRaises(ValueError):
                self.check()

    def test_bound_and_exact_lower_cannot_be_forged(self):
        self.s['bound'] = .49
        with self.assertRaises(ValueError):
            self.check()
        self.s = support()
        with self.assertRaises(ValueError):
            self.check(('1', '0'))
        self.s['bound'] = 1.
        self.assertEqual(self.check()['reason'], 'TIGHTNESS_GAP')

    def test_full_row_numeric_and_timeout(self):
        self.s['primal'] = [.6, 0.]
        with self.assertRaises(ValueError):
            self.check()
        self.s = support()
        self.s['timed_out'] = True
        with self.assertRaises(ValueError):
            self.check()

    def test_fallback_must_bind_actual_raw(self):
        self.s.update(accepted_source='GUARD_BACKEND', guard_backend_attempted=True,
                      guard_backend=raw([.5, 0.], [1.]), rows=[0], weights=[1.])
        self.assertTrue(self.check()['pass_math'])
        self.s['guard_backend']['dual'][0] = -1e-30
        self.s['weights'][0] = 0.
        with self.assertRaises(ValueError):
            self.check()

    def test_backend_cannot_invent_box_weights_or_second_fallback(self):
        self.s.update(accepted_source='GUARD_BACKEND', guard_backend_attempted=True,
                      guard_backend=raw([.5, 0.], [0.]), rows=[3], weights=[1.])
        with self.assertRaises(ValueError):
            self.check()
        self.s['discovery'].update(backend_attempted=True, backend=raw([.5, 0.], [1.]))
        with self.assertRaises(ValueError):
            self.check()

    def test_rejected_discovery_negative_preserved_with_valid_backend(self):
        self.s.update(accepted_source='DISCOVERY_BACKEND', rows=[0], weights=[1.],
                      raw_lambda=[-1e-20, 0.])
        self.s['discovery'].update(backend_attempted=True, backend=raw([.5, 0.], [1.]))
        self.assertTrue(self.check()['pass_math'])
        self.assertEqual(self.s['raw_lambda'][0], -1e-20)

    def test_zero_direction_does_not_invent_feasible_primal(self):
        self.q['q'] = [0., 0.]
        self.s.update(q=[0., 0.], accepted_source='ZERO_DIRECTION', rows=[], weights=[], raw_rows=[], raw_lambda=[], raw_primal=[], primal=[], bound=0.)
        self.assertTrue(self.check(('0', '0'))['pass_math'])
        self.assertTrue(self.check(None)['lower_pending'])
        self.q['q'][0] = 1.
        self.s['q'][0] = 1.
        with self.assertRaises(ValueError):
            self.check()

    def test_failure_result_retains_no_usable_bound(self):
        self.s.update(valid=False, accepted_source='NONE', reason='NEGATIVE_LAMBDA', bound=None)
        self.assertFalse(self.check()['pass_math'])
        self.s['bound'] = 0.
        with self.assertRaises(ValueError):
            self.check()


class PhaseChecks(unittest.TestCase):
    def setUp(self):
        self.p = dict(columns=2, a=[1., 0.], b=[.5])
        self.s = phase()

    def test_ls_exact_full_row_proof(self):
        self.assertTrue(v.check_phase(self.p, self.s)['ls_direct'])
        self.s['point'] = [.6, 0.]
        with self.assertRaises(ValueError):
            v.check_phase(self.p, self.s)

    def test_failed_backend_point_is_distinct_from_solver_success(self):
        self.s.update(ls_certified=False, backend_attempted=True,
                      backend=raw([0., 0., .1], [0.], valid=False, status=1),
                      reason='CERTIFIED_NONEMPTY_FROM_FAILED_BACKEND_POINT', retry_attempted=True,
                      retry=dict(raw=raw([.1, 0., .1], [0.], valid=False, status=1), mapped=raw([], [] ,False, 1),
                                 row_scales=[1.], objective_scale=1., whole_s=0.))
        self.assertTrue(v.check_phase(self.p, self.s)['pass_math'])
        self.s['reason'] = 'SOLVER_SUCCESS'
        with self.assertRaises(ValueError):
            v.check_phase(self.p, self.s)

    def test_status0_and_unknown_do_not_prove_nonempty(self):
        self.s.update(state=0, reason='UNKNOWN', point=[], ls_certified=False)
        self.assertFalse(v.check_phase(self.p, self.s)['pass_math'])
        self.s['bound'] = 0.
        with self.assertRaises(ValueError):
            v.check_phase(self.p, self.s)

    def test_exact_nonnegative_farkas(self):
        self.p['b'] = [-2.]
        self.s.update(state=-1, reason='CERTIFIED_EMPTY', point=[], weights=[1.], bound=.9,
                      ls_certified=False, backend_attempted=True, backend=raw([-1., 0., 1.], [1.]))
        self.assertEqual(v.check_phase(self.p, self.s)['state'], 'CERTIFIED_EMPTY')
        self.s['bound'] = 1.1
        with self.assertRaises(ValueError):
            v.check_phase(self.p, self.s)
        self.s.update(bound=.9, weights=[2.])
        with self.assertRaises(ValueError):
            v.check_phase(self.p, self.s)

    def test_retry_clip_does_not_satisfy_strict_farkas(self):
        self.p = dict(columns=2, a=[1., 0., 1., 0.], b=[-2., -2.])
        self.s.update(state=-1, reason='CERTIFIED_EMPTY', point=[], weights=[0., 1.], bound=.9,
                      ls_certified=False, backend_attempted=True, backend=raw([], [], False, 1), retry_attempted=True,
                      retry=dict(raw=raw([-1., 0., 1.], [-1e-20, 1.]), mapped=raw([], [0., 1.]),
                                 row_scales=[1., 1.], objective_scale=1., whole_s=0.))
        with self.assertRaises(ValueError):
            v.check_phase(self.p, self.s)

    def test_scalar_schema_and_raw_primal_provenance(self):
        self.s['state'] = True
        with self.assertRaises(ValueError):
            v.check_phase(self.p, self.s)
        self.s = phase()
        self.s.update(ls_certified=False, backend_attempted=True, backend=raw([.1, 0., 0.], [0.]))
        with self.assertRaises(ValueError):
            v.check_phase(self.p, self.s)


class IdentityChecks(unittest.TestCase):
    def fixture(self):
        problem = dict(columns=2, a=[1., 0.], b=[.5])
        model = dict(key=[0, 0, 0, 0], rhs_revision=0, problem=problem,
                     matrix_sha256=v.matrix_sha256(problem), spec={'reference': 1000.})
        queries = [dict(id=i, q=[float(i), 0.], context=dict(zip(('kind', 'derivative', 'sign', 'tau'), order))) for i, order in enumerate(v.query_order())]
        case = dict(record='joint_case', id=0, kind='state_193', model_index=0, key=model['key'],
                    frame_id=193, samples=171, rhs_revision=0, problem=problem,
                    matrix_sha256=model['matrix_sha256'], candidate=None, queries=queries, spec=model['spec'],
                    origin=1009.65, current_time=1009.65, model_reference=1000., row_count=1,
                    provenance=dict(source_line=3, source_literal_sha256='frozen'))
        artifacts = dict(models={0: model}, proof_sources={0: (3, 'frozen')},
                         directions={(0, *order): query['q'] for order, query in zip(v.query_order(), queries)})
        return case, artifacts

    def test_independent_artifact_binding_not_just_input_hash(self):
        case, artifacts = self.fixture()
        self.assertTrue(v.qualify_193_case(case, artifacts, 0)['original_20_query_identity_pass'])
        case['problem'] = copy.deepcopy(case['problem'])
        case['problem']['b'][0] = .6
        case['matrix_sha256'] = v.matrix_sha256(case['problem'])
        with self.assertRaises(ValueError):
            v.qualify_193_case(case, artifacts, 0)

    def test_wrong_q_missing_order_stale_version_and_literal(self):
        for change in ('q', 'missing', 'order', 'version', 'literal', 'stale', 'integer'):
            case, artifacts = self.fixture()
            if change == 'q':
                case['queries'][0]['q'] = [.1, 0.]
            elif change == 'missing':
                case['queries'].pop()
            elif change == 'order':
                case['queries'][1], case['queries'][2] = case['queries'][2], case['queries'][1]
            elif change == 'version':
                case['rhs_revision'] = 1
            elif change == 'literal':
                case['provenance']['source_literal_sha256'] = 'wrong'
            elif change == 'stale':
                case['current_time'] = 1009.6
            else:
                case['key'] = [0., 0, 0, 0]
            with self.subTest(change=change), self.assertRaises(ValueError):
                v.qualify_193_case(case, artifacts, 0)


class StreamChecks(unittest.TestCase):
    def fixture(self):
        import hashlib
        import json
        artifacts = dict(models={}, proof_sources={}, directions={}, inputs_sha256={})
        inputs, outputs, lowers = [], [], {}
        for index, model_index in enumerate(v.SELECTED):
            case, local = IdentityChecks().fixture()
            case.update(id=index, model_index=model_index, key=[0, index, 0, 0])
            model = local['models'][0]
            model['key'] = case['key']
            artifacts['models'][model_index] = model
            artifacts['proof_sources'][model_index] = (3, 'frozen')
            witnesses = []
            for query, order in zip(case['queries'], v.query_order()):
                query['q'] = [1., 0.]
                artifacts['directions'][(model_index, *order)] = query['q']
                item = support()
                item['query_id'] = query['id']
                witnesses.append(item)
                lowers[index, query['id']] = dict(case_id=index, query_id=query['id'], q=query['q'],
                    matrix_sha256=case['matrix_sha256'], point_exact=['1/2', '0'], lower_exact='1/2',
                    source={'kind': 'FROZEN_CERTIFIED_WITNESS'})
            digest = hashlib.sha256(json.dumps(case).encode()).hexdigest()
            inputs.append((index+1, digest, case))
            result = dict(record='joint_result', id=index, mode='joint', case_sha256=digest,
                matrix_sha256=case['matrix_sha256'], key=case['key'], kind=case['kind'],
                frame_id=193, samples=171, rhs_revision=0, phase=None, supports=witnesses,
                math_s=0., parse_s=0., validation_s=0., rows_namespace='full_then_implicit_box',
                H_s=0, source_gate_pass=False, full_offline_goal_pass=False, adoptable=False)
            outputs.append((2*index+1, '', result))
            outputs.append((2*index+2, '', dict(record='joint_case_timing', id=index,
                case_through_result_flush_s=0., H_s=0, adoptable=False)))
        inputs.append((7, '', dict(record='battery_preparation_summary', cases=6, queries=120, phase_cases=0)))
        outputs.append((13, '', dict(record='joint_summary', mode='joint', scope='screen', cases=6, queries=120,
            phase_cases=0, accepted_supports=120, phase_nonempty=0, phase_empty=0, phase_unknown=0,
            ls_certified=0, cold100_math_s=0., frame193_math_s=0., process_through_before_summary_s=0.,
            H_s=0, source_gate_pass=False, full_offline_goal_pass=False, adoptable=False)))
        return inputs, outputs, lowers, artifacts

    def test_complete_screen_and_pending_gate(self):
        inputs, outputs, lowers, artifacts = self.fixture()
        report = v.check_screen(inputs, outputs, lowers, artifacts)
        self.assertTrue(report['pass_math'])
        self.assertEqual(report['tightness_pass'], 120)
        report = v.check_screen(inputs, outputs, {}, artifacts)
        self.assertFalse(report['pass_math'])
        self.assertEqual(report['certificate_pass'], 120)
        self.assertEqual(report['lower_pending'], 120)

    def test_failure_preserves_all_other_queries(self):
        inputs, outputs, lowers, artifacts = self.fixture()
        outputs[0][2]['supports'][0]['raw_lambda'][0] = -1e-30
        report = v.check_screen(inputs, outputs, lowers, artifacts)
        self.assertFalse(report['pass_math'])
        self.assertEqual(report['queries_checked'], 120)
        self.assertEqual(report['tightness_pass'], 119)
        self.assertIn('CLIPPED', report['cases'][0]['supports'][0]['reason'])

    def test_order_summary_scope_and_clock_admission(self):
        for change in ('timing', 'summary', 'mode', 'source', 'clock', 'namespace', 'truncated', 'extra_lower'):
            inputs, outputs, lowers, artifacts = self.fixture()
            if change == 'timing':
                outputs[1][2]['id'] = 1
            elif change == 'summary':
                outputs[-1][2]['accepted_supports'] = 119
            elif change == 'mode':
                outputs[2][2]['mode'] = 'control'
            elif change == 'source':
                outputs[-1][2]['source_gate_pass'] = True
            elif change == 'clock':
                outputs[0][2]['math_s'] = 1.
            elif change == 'namespace':
                outputs[0][2]['rows_namespace'] = 'wrong'
                self.assertFalse(v.check_screen(inputs, outputs, lowers, artifacts)['pass_math'])
                continue
            elif change == 'truncated':
                outputs.pop()
            else:
                lowers[6, 0] = lowers[0, 0]
            with self.subTest(change=change), self.assertRaises(ValueError):
                v.check_screen(inputs, outputs, lowers, artifacts)

    def test_independent_lower_source_and_matrix_are_bound(self):
        for change in ('producer', 'matrix', 'q', 'value', 'point'):
            inputs, outputs, lowers, artifacts = self.fixture()
            witness = lowers[0, 0]
            if change == 'producer':
                witness['source']['kind'] = 'PRODUCER_PRIMAL'
            elif change == 'matrix':
                witness['matrix_sha256'] = 'wrong'
            elif change == 'q':
                witness['q'] = [0., 1.]
            elif change == 'value':
                witness['lower_exact'] = '1/3'
            else:
                witness['point_exact'] = ['3/4', '0']
            report = v.check_screen(inputs, outputs, lowers, artifacts)
            with self.subTest(change=change):
                self.assertFalse(report['pass_math'])
                self.assertEqual(report['tightness_pass'], 119)

    def test_raw_primal_must_be_fresh_selected_point(self):
        p = dict(columns=2, a=[1., 0.], b=[.5])
        result = support()
        result['raw_primal'] = [0., 0.]
        with self.assertRaises(ValueError):
            v.check_support(p, {'id': 0, 'q': [1., 0.]}, result, ['1/2', '0'])
        result['raw_primal'] = ['NaN', 0.]
        result.update(accepted_source='GUARD_BACKEND', guard_backend_attempted=True,
                      guard_backend=raw([.5, 0.], [1.]), rows=[0], weights=[1.])
        self.assertTrue(v.check_support(p, {'id': 0, 'q': [1., 0.]}, result, ['1/2', '0'])['pass_math'])

    def test_control_empty_ls_candidate_can_use_actual_backend_point(self):
        result = phase()
        result.update(ls_certified=False, backend_attempted=True, backend=raw([0., 0., 0.], [0.]))
        result['candidate']['point'] = []
        self.assertTrue(v.check_phase(dict(columns=2, a=[1., 0.], b=[.5]), result)['pass_math'])
        result.update(ls_certified=True, backend_attempted=False, backend=None)
        with self.assertRaises(ValueError):
            v.check_phase(dict(columns=2, a=[1., 0.], b=[.5]), result)

    def test_cli_failed_certificate_still_writes_report(self):
        import json
        from pathlib import Path
        import tempfile
        from unittest.mock import patch
        inputs, outputs, lowers, artifacts = self.fixture()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            inp, raw_path, lower_path, report_path = (path/name for name in ('input.jsonl', 'raw.jsonl', 'lower.json', 'report.json'))
            inp.write_text(''.join(json.dumps(x[2])+'\n' for x in inputs))
            # Case hashes bind actual bytes, independently of the synthetic fixture digest.
            for i, (_, digest, _) in enumerate(list(v.records(inp))[:-1]):
                outputs[2*i][2]['case_sha256'] = digest
            outputs[0][2]['supports'][0]['weights'][0] = -1e-30
            raw_path.write_text(''.join(json.dumps(x[2])+'\n' for x in outputs))
            lower_path.write_text(json.dumps({'witnesses': list(lowers.values())}))
            with patch.object(v, 'load_193_artifacts', return_value=artifacts):
                status = v.main(['--inputs', str(inp), '--raw', str(raw_path), '--lower-witnesses', str(lower_path), '--output', str(report_path)])
            report = json.loads(report_path.read_text())
            self.assertEqual(status, 1)
            self.assertFalse(report['pass_math'])
            self.assertEqual(report['queries_checked'], 120)
            self.assertTrue(report['inputs_unchanged'])
            self.assertIn('NEGATIVE', report['cases'][0]['supports'][0]['reason'])


if __name__ == '__main__':
    unittest.main()
