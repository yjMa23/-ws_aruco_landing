"""Synthetic lower-witness tests; mocked discovery only, no actual LP execution."""
import copy
from fractions import Fraction as F
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import prepare_lower as p


def fixture():
    problem = dict(columns=2, a=[1., 0., 0., 1.], b=[.5, .5])
    query = dict(id=0, q=[1., 1.], context=dict(kind='current', derivative=0, sign=1, tau=0.))
    case = dict(id=0, model_index=0, key=[0, 0, 0, 0], frame_id=193,
                rhs_revision=0, samples=171, spec=dict(reference=1000.),
                matrix_sha256=p.identity.matrix_sha256(problem), problem=problem, queries=[query])
    return case, query


def raw(point=(.5, .5), success=True, status=0, nit=1):
    return dict(x=list(point), success=success, status=status, nit=nit,
                fun=-1., message='synthetic', ineqlin=dict(marginals=[-1., -1.]))


def old_future(case, query):
    query['context'].update(kind='future', tau=.13)
    return dict(model={name: case[name] for name in ('key', 'frame_id', 'rhs_revision', 'samples', 'spec')},
                q=query['q'], point_exact=['1/2', '1/2'], lower_exact='1',
                source=dict(kind='FROZEN_CERTIFIED_WITNESS', report_sha256='frozen'))


class CurrentLowerTests(unittest.TestCase):
    def setUp(self):
        self.case, self.query = fixture()
        self.attempt = dict(attempt_id=0)
        self.persisted = []
        def persist(value):
            self.persisted.append(copy.deepcopy(value))
            return dict(path='raw0.json', sha256='frozen')
        self.persist = persist

    def check(self, result):
        solver = mock.Mock(return_value=result)
        value = p.independent_current(self.case, self.query, solver, self.attempt, self.persist)
        self.assertEqual(solver.call_count, 1)
        return value, solver

    def test_one_fixed_full_problem_call_and_exact_lower(self):
        value, solver = self.check(raw())
        args, kwargs = solver.call_args
        self.assertEqual(args[0], [-1., -1.])
        self.assertEqual(kwargs['A_ub'], [[1., 0.], [0., 1.]])
        self.assertEqual(kwargs['b_ub'], self.case['problem']['b'])
        self.assertEqual(kwargs['bounds'], [(-1., 1.), (-1., 1.)])
        self.assertEqual(kwargs['method'], 'highs-ds')
        self.assertEqual(kwargs['options'], p.OPTIONS)
        self.assertEqual(value['point_exact'], ['1/2', '1/2'])
        self.assertEqual(value['lower_exact'], '1')
        self.assertEqual(value['source']['kind'], 'INDEPENDENT_HIGHS_FULL_PROBLEM')
        self.assertEqual(value['source']['raw_receipt']['sha256'], 'frozen')
        self.assertIn('LP_call_elapsed_s', self.attempt)
        self.assertEqual(len(self.persisted), 1)
        self.assertNotIn('attempted_vertices', self.persisted[0])

    def test_fraction_vertex_repairs_numeric_infeasibility(self):
        value, _ = self.check(raw((.5000000001, .5000000001)))
        self.assertEqual(value['point_exact'], ['1/2', '1/2'])
        self.assertEqual(value['source']['exact_method'], 'nearby_exact_vertex')
        self.assertGreater(self.attempt['attempted_vertices'], 0)
        self.assertFalse(self.attempt['exact_reconstruction']['raw_primal_feasible'])

    def test_zero_direction_still_has_one_independent_discovery(self):
        self.query['q'] = [0., 0.]
        value, solver = self.check(raw((0., 0.)))
        self.assertEqual(solver.call_count, 1)
        self.assertEqual(value['lower_exact'], '0')

    def test_failed_status_is_saved_without_retry_or_witness(self):
        solver = mock.Mock(return_value=raw(success=False, status=1))
        with self.assertRaisesRegex(ValueError, 'INDEPENDENT_HIGHS_FAILED'):
            p.independent_current(self.case, self.query, solver, self.attempt, self.persist)
        self.assertEqual(solver.call_count, 1)
        self.assertEqual(self.persisted[0]['raw']['status'], 1)
        self.assertNotIn('attempted_vertices', self.attempt)

    def test_exception_is_preserved_once(self):
        solver = mock.Mock(side_effect=RuntimeError('solver failed'))
        with self.assertRaisesRegex(RuntimeError, 'solver failed'):
            p.independent_current(self.case, self.query, solver, self.attempt, self.persist)
        self.assertEqual(solver.call_count, 1)
        self.assertEqual(len(self.persisted), 1)
        self.assertEqual(self.persisted[0]['exception']['reason'], 'solver failed')

    def test_nonfinite_shape_and_iterations_do_not_supply_lower(self):
        for result in (raw((float('nan'), 0.)), raw((.5,)), raw(nit=101), raw(nit=True)):
            with self.subTest(result=result), self.assertRaises(ValueError):
                p.independent_current(self.case, self.query, mock.Mock(return_value=result),
                                      dict(attempt_id=0), self.persist)

    def test_no_exact_vertex_is_a_failure_with_raw_intact(self):
        with mock.patch.object(p, 'lower_vertex', return_value=(None, 1, {'reason': 'synthetic'})):
            with self.assertRaisesRegex(ValueError, 'NO_EXACT_FEASIBLE_VERTEX'):
                self.check(raw())
        self.assertEqual(self.attempt['raw']['status'], 0)
        self.assertEqual(self.attempt['attempted_vertices'], 1)

    def test_box_cap_and_no_producer_upper_or_primal_input(self):
        self.query['q'] = [-2., 3.]
        with mock.patch.object(p, 'lower_vertex', return_value=((F(0), [F(0), F(0)], None), 0, {})) as vertex:
            self.check(raw((0., 0.)))
        self.assertEqual(vertex.call_args.args[3], F(5))
        self.assertEqual(vertex.call_args.args[2], [0., 0.])


class FrozenAndJournalTests(unittest.TestCase):
    def test_reused_point_is_rechecked_on_complete_current_rows(self):
        case, query = fixture()
        old = old_future(case, query)
        self.assertEqual(p.reused_witness(case, query, old)['lower_exact'], '1')
        case['problem']['b'][0] = .4
        with self.assertRaisesRegex(ValueError, 'infeasible lower witness'):
            p.reused_witness(case, query, old)

    def test_wrong_q_version_lower_and_box_are_rejected(self):
        for kind in ('q', 'version', 'lower', 'box', 'not_exact'):
            case, query = fixture()
            old = old_future(case, query)
            if kind == 'q':
                old['q'] = [1., -1.]
            elif kind == 'version':
                old['model']['rhs_revision'] = 1
            elif kind == 'lower':
                old['lower_exact'] = '2'
            elif kind == 'box':
                old['point_exact'] = ['2', '0']
            else:
                old['point_exact'] = [.5, '.5']
            with self.subTest(kind=kind), self.assertRaises(ValueError):
                p.reused_witness(case, query, old)

    def test_all_queries_are_recorded_and_missing_lowers_stay_missing(self):
        case, query = fixture()
        old = old_future(case, query)
        current = dict(id=1, q=[1., 1.], context=dict(kind='current', derivative=0, sign=1, tau=0.))
        case['queries'] = [query, current]
        journal, saved = [], []
        solver = mock.Mock(return_value=raw(success=False, status=1))
        witnesses, failures = p.evaluate([case], {(0, 1, .13): old}, solver, journal.append,
                                         lambda record: saved.append(copy.deepcopy(record)))
        self.assertEqual(len(journal), 2)
        self.assertEqual(len(witnesses), 1)
        self.assertEqual(len(failures), 1)
        self.assertFalse(journal[1]['pass_lower'])
        self.assertNotIn('witness', journal[1])
        self.assertEqual(solver.call_count, 1)
        self.assertEqual(len(saved), 1)

    def test_missing_frozen_point_does_not_invoke_lp_fallback(self):
        case, query = fixture()
        old_future(case, query)
        solver, journal = mock.Mock(), []
        witnesses, failures = p.evaluate([case], {}, solver, journal.append, lambda record: None)
        self.assertEqual(witnesses, [])
        self.assertEqual(len(failures), 1)
        solver.assert_not_called()

    def test_raw_serialization_and_exclusive_output(self):
        class Array:
            def tolist(self):
                return [float('nan'), float('inf'), -float('inf')]
        result = p.raw_json(dict(x=Array(), status=0, success=False, metadata=None))
        self.assertEqual(result['x'], ['NaN', '+Infinity', '-Infinity'])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'raw.json'
            p.save(path, result)
            self.assertEqual(json.loads(path.read_text()), result)
            with self.assertRaises(FileExistsError):
                p.save(path, result)

    def test_input_sha_failure_writes_failure_and_returns_one_without_lp(self):
        with tempfile.TemporaryDirectory() as directory:
            inputs, output = Path(directory)/'bad.jsonl', Path(directory)/'result'
            inputs.write_text('{}\n')
            with mock.patch.object(p, 'load_cases', side_effect=ValueError('FROZEN_SCREEN_SHA_CHANGED')):
                self.assertEqual(p.prepare(inputs, output), 1)
            report = json.loads((output/'lower_witnesses.json').read_text())
            self.assertFalse(report['all_lower_witnesses_certified'])
            self.assertEqual(report['witnesses'], [])
            self.assertEqual(report['counts']['LP_attempts'], 0)
            self.assertIn(str(inputs), report['input_sha256_before'])
            self.assertFalse((output/'method_before_execution.json').exists())


if __name__ == '__main__':
    unittest.main()
