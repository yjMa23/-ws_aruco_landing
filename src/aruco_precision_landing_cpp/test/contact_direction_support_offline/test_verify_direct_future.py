"""Synthetic faults for direct-point proofs; no optimizer or real query is run."""
import copy
from fractions import Fraction as F
import math
import unittest
from verify_direct_future import (PAD, TAUS, check_direction, check_geometry, check_raw_backend,
    check_request, check_support, finite, geometry_dependency_receipt, necessary_point_gate,
    physical_direction, point_union)
from verify_direction import matrix_sha256
from verify_direction_windows import dependencies


def upward(value):
    result = float(value)
    return math.nextafter(result, math.inf) if F(result) < value else result


def enclosing(value):
    value = F(value)
    middle = float(value)
    return [math.nextafter(middle, -math.inf), math.nextafter(middle, math.inf)]


class DirectFutureReader(unittest.TestCase):
    def fixture(self):
        spec = dict(reference=1000., amplitude=0., radius=0., frequency=0., harmonic=False,
                    scale=[1., 1.], offset=0.)
        curve = dict(kind='current_state_taylor', reference=1009.65, mean_pva=[0., 0., 0.])
        c = dict(index=0, episode=0, axis=0, generation=0, leaf=0, rhs_revision=17,
                 spec=spec, current_time=1009.65, mean_pva=[0., 0., 0.])
        model = dict(index=0, key=[0, 0, 0, 0], frame_id=193, rhs_revision=17, spec=spec,
                     interval=None, initial_rows=4, samples=171, initial_samples=93, row_caps=[0.]*171)
        request = dict(op='direction', id=0, tau_index=0, tau=.15, sign=1, origin=1009.65,
                       current_time=1009.65, curve=curve, context=c, model=model)
        s = F(request['origin'])+F(.15)-F(1000.)
        coefficients = [[1., 1.], enclosing(s)]
        q = [min(b, max(a, a/2+b/2)) for a, b in coefficients]
        rounding = sum((max(abs(F(a)-F(v)), abs(F(b)-F(v))) for (a, b), v in zip(coefficients, q)), F(0))
        basis_pad = upward(rounding)
        pad = upward(F(basis_pad)+PAD)
        output = dict(q=q, basis_q=q, coefficient_intervals=coefficients,
            coefficient_rounding_pad=basis_pad, basis_pad=basis_pad, frequency_pad=0., query_pad=pad,
            absolute_time=enclosing(F(request['origin'])+F(.15)), model_elapsed=enclosing(s),
            elapsed=enclosing(F(.15)), mean_interval=[0., 0.], signed_offset_minus_mean=[0., 0.],
            additive=[pad, pad], kernel_only_s=0.)
        snapshot = dict(origin=1009.65, axes=[dict(curve=curve, current_time=1009.65)]*6,
                        continuous=dict(rate=[0., 0.]))
        return request, output, c, model, snapshot

    def support_fixture(self):
        request, output, _, _, _ = self.fixture()
        output['q'] = [1., 0.]
        matrix = dict(columns=2, a=[1., 0., -1., 0., 0., 1., 0., -1.], b=[1.]*4)
        matrix['matrix_sha256'] = matrix_sha256(matrix)
        dual = [1., 0., 0., 0.]
        result = dict(valid=True, status=0, iterations=1, primal=[1., 0.], dual=dual,
            bound=1., certified_bound=1., source='HIGHS_DS_DISCOVERY', raw_dual_nonnegative=True,
            negative_dual_count=0, total_s=0., highs_raw=dict(status=0, success=True, nit=1,
            x=[1., 0.], ineqlin=dict(marginals=[-v for v in dual])))
        c = request['context']
        record = dict(id=0, matrix=0, matrix_sha256=matrix['matrix_sha256'], key=request['model']['key'],
            rhs_revision=17, tau_index=0, tau=.15, origin=1009.65, current_time=1009.65,
            curve=request['curve'], spec=c['spec'], direction=output, q=output['q'],
            context=dict(leaf=0, axis=0, derivative=0, sign=1, tau_index=0, tau=.15),
            controls=[[v, v] for v in output['q']], objective_pad=0., additive=output['additive'],
            result=result, upper=upward(F(1)+F(output['additive'][1])))
        return record, request, output, matrix

    def test_exact_physical_clock_and_padding(self):
        request, output, *_ = self.fixture()
        proof = check_direction(request, output)
        self.assertEqual(F(proof['physical_elapsed_exact']), F(1009.65)+F(.15)-F(1000.))
        self.assertNotEqual(F(proof['physical_elapsed_exact']), F(.15))
        self.assertNotEqual(F(1009.65+.15), F(proof['time_exact']))

    def test_harmonic_seventh_coordinate_and_frequency_remainder(self):
        spec = dict(reference=1000., amplitude=.35, radius=.001, frequency=1., harmonic=True, scale=[1.]*7)
        proof = physical_direction(spec, 1009.65, .16, [0.]*7, 1)
        self.assertEqual(proof['true_coefficient_intervals_exact'][6], ['0', '0'])
        self.assertEqual(F(proof['frequency_remainder_exact']), F(.35)*F(.001)**2*(F(1009.65)+F(.16)-1000)**2/2)

    def test_wrong_q_pad_mean_nonfinite_and_time_rejected(self):
        for mutate in (lambda r, o: o['q'].__setitem__(0, 2.),
                       lambda r, o: o.update(query_pad=0.),
                       lambda r, o: o.update(frequency_pad=-1.),
                       lambda r, o: o.update(mean_interval=[1., 1.]),
                       lambda r, o: o.update(additive=[0., 0.]),
                       lambda r, o: o.update(absolute_time=[1009.65+.15]*2),
                       lambda r, o: o['q'].__setitem__(0, math.nan)):
            request, output, *_ = self.fixture()
            mutate(request, output)
            with self.assertRaises(ValueError):
                check_direction(request, output)

    def test_request_version_order_staleness_and_reference(self):
        for mutate in (lambda r: r.update(id=1), lambda r: r.update(sign=-1),
                       lambda r: r['context'].update(rhs_revision=18),
                       lambda r: r['model'].update(key=[0, 0, 0, 1]),
                       lambda r: r.update(current_time=1009.6),
                       lambda r: r['curve'].update(reference=1000.)):
            request, _, c, model, snapshot = self.fixture()
            original = copy.deepcopy(request)
            mutate(request)
            with self.assertRaises(ValueError):
                check_request(request, [original['context']], [original['model']], snapshot, 0)

    def test_fraction_support_and_raw_backend_identity(self):
        values = self.support_fixture()
        self.assertTrue(check_support(*values)['pass'])
        for mutate in (lambda v: v[0]['result']['dual'].__setitem__(1, -1e-300),
                       lambda v: v[0]['result']['highs_raw']['ineqlin']['marginals'].__setitem__(1, 1e-300),
                       lambda v: v[0]['result']['highs_raw'].update(x=[0., 0.]),
                       lambda v: v[0]['result'].update(timed_out=True),
                       lambda v: v[0]['result'].update(valid=False),
                       lambda v: v[0]['result'].update(iterations=101),
                       lambda v: v[0]['result'].update(bound=.9, certified_bound=.9),
                       lambda v: v[0].update(matrix_sha256='0'*64),
                       lambda v: v[0].update(upper=1.),
                       lambda v: v[0]['result']['primal'].__setitem__(0, math.inf)):
            values = self.support_fixture()
            mutate(values)
            with self.assertRaises(ValueError):
                check_support(*values)

    def test_missing_or_unordered_leaf_rejected(self):
        with self.assertRaisesRegex(ValueError, 'missing'):
            point_union([], [])
        record = dict(id=1, context=dict(leaf=0, axis=0, derivative=0, sign=1, tau_index=0, tau=.15), upper=1.)
        with self.assertRaisesRegex(ValueError, 'unordered'):
            point_union([record], [dict(axis=0)], expected_queries=1)

    def geometry_fixture(self):
        *_, snapshot = self.fixture()
        point = dict(tau_index=0, tau=.15, errors=[[0., 0.]]*6, owners=[[0, 0]]*6)
        request = dict(op='geometry', id=0, tau_index=0, tau=.15, origin=1009.65,
            axes=[a['curve'] for a in snapshot['axes']], current_time=[1009.65]*6,
            rate=[0., 0.], errors=point['errors'])
        output = dict(tau_index=0, tau=.15, origin=1009.65, curves=request['axes'], rate=[0., 0.],
            errors=point['errors'], H_s=0, not_actual_source_or_control_or_plant=True,
            absolute_time=enclosing(F(1009.65)+F(.15)), angle_intervals=[[-2e-10, 2e-10]]*3,
            ideal_gap_budget_m=.001, inside_original_task=True, ideal_point_sufficient=True, kernel_only_s=0.)
        geometry = type('FixedIndependentGeometry', (), {'gap': staticmethod(lambda *args: F(.001))})
        return dict(input=request, output=output), point, snapshot, geometry

    def test_false_geometry_number_detected_independently(self):
        values = self.geometry_fixture()
        self.assertTrue(check_geometry(*values)['strict_point_sufficient'])
        values[0]['output']['ideal_gap_budget_m'] = math.nextafter(.001, -math.inf)
        with self.assertRaisesRegex(ValueError, 'underbounds independent'):
            check_geometry(*values)

    def test_strict5mm_gate_and_minimum_improvement(self):
        values = self.geometry_fixture()
        values[0]['output'].update(ideal_gap_budget_m=.005, ideal_point_sufficient=False)
        self.assertFalse(check_geometry(*values)['strict_point_sufficient'])
        parent = dict(cells=[dict(ideal_gap_budget_m=.0051)]*200)
        self.assertFalse(necessary_point_gate([dict(ideal_gap_budget_m=.005)]*2, parent)[0])
        self.assertTrue(necessary_point_gate([dict(ideal_gap_budget_m=.0049)]*2, parent)[0])
        parent['cells'][31] = dict(ideal_gap_budget_m=.0049)
        self.assertFalse(necessary_point_gate([dict(ideal_gap_budget_m=.0049)]*2, parent)[0])

    def test_qualified_effective_geometry_dependencies_are_sealed(self):
        _, geometry = dependencies()
        receipt = geometry_dependency_receipt(geometry)
        self.assertEqual(len(receipt['effective_dependency_sha256']), 2)


if __name__ == '__main__':
    unittest.main()
