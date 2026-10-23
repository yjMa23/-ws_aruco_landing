"""Synthetic endpoint, exact curvature, literal protection and stop tests; no LP."""
import copy
from fractions import Fraction as F
import io
import json
import math
import unittest
from unittest.mock import patch
import endpoint_curvature as e
import direct_future as d


class EndpointCurvature(unittest.TestCase):
    def fixture(self, endpoints=(-1., 1.), d2=(-2., 2.)):
        prior = [[[[ -3., 3.], [-4., 4.], list(d2)] for _ in range(6)] for _ in range(200)]
        points = [dict(boundary_index=k, tau=float(k/200), errors=[list(endpoints) for _ in range(6)]) for k in range(26, 33)]
        return points, prior

    def test_convex_concave_zero_sign_exact_difference_and_rounding(self):
        for d2 in ((2., 2.), (-2., -2.), (0., 0.)):
            points, prior = self.fixture((0., 0.), d2)
            shared, audit = e.combine(points, prior)
            for item in audit:
                h = F(item['end'])-F(item['start'])
                lower, upper = -max(F(0), F(d2[1]))*h*h/8, max(F(0), -F(d2[0]))*h*h/8
                lo, hi = shared[item['cell']][0][0]
                self.assertLessEqual(F(lo), lower)
                self.assertGreaterEqual(F(hi), upper)
                self.assertEqual(item['h_exact'], str(h))
                self.assertEqual(item['per_axis_exact'][0]['lower_exact'], str(lower))
            self.assertNotEqual(F(audit[0]['end'])-F(audit[0]['start']), F(.005))
            self.assertNotEqual(audit[0]['h_exact'], audit[2]['h_exact'])

    def test_boxes_keep_endpoint_extremes_and_do_not_differentiate_leaf_max(self):
        points, prior = self.fixture((-1., 1.), (0., 0.))
        shared, _ = e.combine(points, prior)
        self.assertEqual(shared[26][0][0], [-1., 1.])
        # e1=r,e2=-r have e''=0, but max(e1,e2)=|r| is not C2 at r=0.
        # Replacing physical endpoint boxes by the maximum envelope's point value
        # [1,1] would incorrectly exclude its zero midpoint.
        wrong, _ = e.combine(self.fixture((1., 1.), (0., 0.))[0], prior)
        self.assertGreater(wrong[26][0][0][0], 0.)
        self.assertLessEqual(shared[26][0][0][0], 0.)

    def test_empty_nonfinite_wrong_boundary_or_shape_rejected(self):
        points, prior = self.fixture()
        cases = []
        bad = copy.deepcopy(points);bad[0]['tau'] = .13+.005;cases.append((bad, prior))
        bad = copy.deepcopy(points);bad[0]['boundary_index'] = 27;cases.append((bad, prior))
        bad = copy.deepcopy(points);bad[0]['errors'][0] = [float('nan'), 1.];cases.append((bad, prior))
        bad = copy.deepcopy(points);bad[0]['errors'][0] = [2., 1.];cases.append((bad, prior))
        bad = copy.deepcopy(prior);bad[26][0][0] = [2., 3.];cases.append((points, bad))
        cases.append((points[:-1], prior))
        for endpoints, parent in cases:
            with self.assertRaises(AssertionError):
                e.combine(endpoints, parent)

    def test_all_literal_guards_and_tightening(self):
        points, prior = self.fixture()
        shared, _ = e.combine(points, prior)
        proof = e.literal_protection(prior, shared)
        self.assertEqual(proof['unchanged_cells'], 194)
        self.assertTrue(proof['all200_d1_d2_byte_equal'])
        for cell in range(200):
            if cell not in e.CELLS:
                self.assertEqual(proof['parent_compact_sha256'][cell], proof['after_compact_sha256'][cell])
        for cell, axis, derivative in ((25, 0, 0), (26, 0, 1), (31, 5, 2)):
            bad = copy.deepcopy(shared);bad[cell][axis][derivative][0] += 1e-9
            with self.assertRaises(AssertionError):
                e.literal_protection(prior, bad)

    def source(self):
        contexts = [dict(index=i, axis=i) for i in range(6)]
        source = []
        for ti, tau in enumerate(e.TAUS):
            for c in contexts:
                for sign in (1, -1):
                    source.append(dict(id=len(source), tau_index=ti, tau=tau, upper=.1,
                        context=dict(leaf=c['index'], axis=c['axis'], derivative=0, sign=sign, tau_index=ti, tau=tau),
                        result=dict(valid=True, status=0)))
        reused = [dict(tau_index=i, tau=tau, errors=[[-.1, .1] for _ in range(6)], owners=[[a, a] for a in range(6)])
                  for i, tau in enumerate((.15, .16))]
        return source, contexts, reused

    def test_complete_fixed_union_and_reuse(self):
        source, contexts, reused = self.source()
        points = e.endpoint_errors(source, contexts, reused)
        self.assertEqual([x['boundary_index'] for x in points], list(range(26, 33)))
        self.assertEqual([x['tau'] for x in points], [float(k/200) for k in range(26, 33)])
        self.assertEqual(points[4]['source'], 'FROZEN_DIRECT_POINT')
        self.assertEqual(points[6]['source_tau_index'], 1)
        self.assertEqual(points[0]['errors'][0], [-.1, .1])
        self.assertEqual(points[0]['owners'], [[a, a] for a in range(6)])
        for changed in ('missing', 'duplicate', 'unordered', 'tau', 'derivative', 'nonfinite', 'timeout'):
            bad = copy.deepcopy(source)
            if changed == 'missing': bad.pop()
            elif changed == 'duplicate': bad[-1] = bad[-2]
            elif changed == 'unordered': bad[0], bad[1] = bad[1], bad[0]
            elif changed == 'tau': bad[0]['tau'] = .15
            elif changed == 'derivative': bad[0]['context']['derivative'] = 1
            elif changed == 'timeout': bad[0]['result']['timed_out'] = True
            else: bad[0]['upper'] = math.inf
            with self.assertRaises(AssertionError): e.endpoint_errors(bad, contexts, reused)

    def test_first_bad_actual_result_persisted_no_later_lp(self):
        problem = dict(columns=2, a=[1., 0.], b=[1.]);problem['matrix_sha256'] = d.matrix_sha(problem)
        request = dict(id=0, context=dict(index=0, axis=0, rhs_revision=2, spec={}), model=dict(key=[0, 0, 0, 0]),
                       tau_index=0, tau=.13, origin=1009.65, current_time=1009.65, curve={}, sign=1)
        stream = [dict(input=request, output=dict(q=[1., 0.], additive=[0., 0.]))]*2
        for changes in (dict(dual=[-1e-100]), dict(dual=[math.nan]), dict(status=1), dict(timed_out=True), dict(valid=False)):
            raw = dict(valid=True, status=0, dual=[1.], primal=[0., 0.], bound=.5, total_s=.1)
            raw.update(changes);output = io.StringIO()
            with patch.object(e, 'discover', return_value=raw) as discover:
                count, timings, invalid = e.query_supports(stream, [problem], output)
            self.assertEqual(discover.call_count, 1)
            self.assertEqual((count, timings, invalid), (1, [.1], [0]))
            saved = json.loads(output.getvalue())
            self.assertIsNone(saved['upper'])
            self.assertEqual(saved['result']['status'], raw['status'])
            self.assertEqual(saved['result']['dual'], ['NaN'] if math.isnan(raw['dual'][0]) else raw['dual'])

    def cells(self):
        return [dict(start=float(i/200), end=float((i+1)/200), ideal_gap_budget_m=.006,
                     ideal_cell_sufficient=False, inside_original_task=True) for i in range(200)]

    def test_window_gate_uses_connected_run_not_longer_later_run_and_strict_5mm(self):
        cells = self.cells()
        for i in list(range(26))+list(range(40, 100)):
            cells[i].update(ideal_gap_budget_m=.004, ideal_cell_sufficient=True)
        report = e.windows(cells, F(.05))
        self.assertGreaterEqual(F(report['longest_exact']), F(.16))
        self.assertLess(F(report['connected_ideal_length_exact']), F(.16))
        self.assertFalse(report['retains_Tc'])
        for i in range(32): cells[i].update(ideal_gap_budget_m=.004, ideal_cell_sufficient=True)
        self.assertTrue(e.windows(cells, F(.05))['retains_Tc'])
        self.assertEqual(e.windows(cells)['connected_exact'], ['0', str(F(.16))])
        cells[31].update(ideal_gap_budget_m=.005, ideal_cell_sufficient=False)
        self.assertEqual(e.windows(cells)['connected_exact'][1], str(F(.155)))
        cells[31]['ideal_cell_sufficient'] = True
        with self.assertRaises(AssertionError): e.windows(cells)


if __name__ == '__main__':
    unittest.main()
