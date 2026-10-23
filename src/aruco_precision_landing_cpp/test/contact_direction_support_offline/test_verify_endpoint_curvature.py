"""Synthetic endpoint/C2/closed-window faults without any real support query."""
import copy
from fractions import Fraction as F
import math
import unittest
import test_verify_direct_future as old_test
from verify_endpoint_curvature import (CELLS, TAUS, check_published_windows, check_request, combine_endpoints,
    curvature_intersection, geometry_checks, new_unions, unchanged_bytes, windows)


class EndpointCurvatureReader(unittest.TestCase):
    def endpoints(self):
        return [dict(boundary_index=k, tau=float(k/200), errors=[[-1., 1.] for _ in range(6)],
                     owners=[[0, 0] for _ in range(6)]) for k in range(26, 33)]

    def parent(self):
        return [[[[-10., 10.], [-2., 2.], [0., 0.]] for _ in range(6)] for _ in range(200)]

    def test_convex_concave_and_zero_curvature_signs(self):
        endpoints, parent = self.endpoints(), self.parent()
        for p in endpoints:
            p['errors'] = [[0., 0.] for _ in range(6)]
        parent[26][0][2], parent[26][1][2] = [2., 2.], [-2., -2.]
        shared, audit = curvature_intersection(endpoints, parent)
        h = F(.135)-F(.13)
        self.assertEqual(F(audit[0]['per_axis_exact'][0]['lower_exact']), -h*h/4)
        self.assertEqual(F(audit[0]['per_axis_exact'][0]['upper_exact']), 0)
        self.assertEqual(F(audit[0]['per_axis_exact'][1]['lower_exact']), 0)
        self.assertEqual(F(audit[0]['per_axis_exact'][1]['upper_exact']), h*h/4)
        self.assertEqual(shared[26][2][0], [0., 0.])
        self.assertLessEqual(F(shared[26][0][0][0]), -h*h/4)
        self.assertGreaterEqual(F(shared[26][1][0][1]), h*h/4)

    def test_actual_leaf_curves_need_not_have_a_smooth_max_envelope(self):
        endpoints, parent = self.endpoints(), self.parent()
        shared, _ = curvature_intersection(endpoints, parent)
        # Two affine leaves cross in the cell.  Their max is nonsmooth, while
        # both physical leaves have e''=0 and remain in the unified endpoint box.
        for z in (F(-1), F(-1, 2), F(0), F(1, 2), F(1)):
            for value in (z, -z):
                self.assertLessEqual(F(shared[26][0][0][0]), value)
                self.assertGreaterEqual(F(shared[26][0][0][1]), value)
        self.assertEqual(shared[26][0][0], [-1., 1.])

    def test_original_binary64_boundary_difference_is_exact(self):
        _, audit = curvature_intersection(self.endpoints(), self.parent())
        self.assertEqual([F(x['h_exact']) for x in audit], [F(float((k+1)/200))-F(float(k/200)) for k in CELLS])
        self.assertTrue(any(F(x['h_exact']) != F(.005) for x in audit))
        bad = self.endpoints()
        bad[3]['tau'] = .13+3*.005
        self.assertNotEqual(bad[3]['tau'], .145)
        with self.assertRaisesRegex(ValueError, 'boundary'):
            curvature_intersection(bad, self.parent())

    def test_empty_intersection_and_nonfinite_fail(self):
        endpoints, parent = self.endpoints(), self.parent()
        parent[26][0][0] = [2., 3.]
        with self.assertRaisesRegex(ValueError, 'empty'):
            curvature_intersection(endpoints, parent)
        endpoints[0]['errors'][0][0] = math.nan
        with self.assertRaises(ValueError):
            curvature_intersection(endpoints, self.parent())

    def test_exact_parent_intersection_and_literal194_regression(self):
        parent = self.parent()
        parent[26][0][0] = [-.5, .75]
        shared, _ = curvature_intersection(self.endpoints(), parent)
        self.assertEqual(shared[26][0][0], [-.5, .75])
        self.assertEqual(parent[26][1][0], [-10., 10.])
        receipt = unchanged_bytes(shared, parent)
        self.assertEqual(receipt['unchanged_cells'], 194)
        self.assertEqual(len(receipt['parent_compact_sha256']), 200)
        for mutate in (lambda v: v[100][0][0].__setitem__(0, -9.),
                       lambda v: v[26][0][1].__setitem__(0, -1.),
                       lambda v: v[31][0][2].__setitem__(0, -.1)):
            bad = copy.deepcopy(shared)
            mutate(bad)
            with self.assertRaises(ValueError):
                unchanged_bytes(bad, parent)

    def test_signed_zero_byte_change_is_detected(self):
        parent = self.parent()
        parent[100][0][0] = [-0., 0.]
        shared = copy.deepcopy(parent)
        shared[100][0][0][0] = 0.
        self.assertEqual(shared, parent)
        with self.assertRaisesRegex(ValueError, 'byte'):
            unchanged_bytes(shared, parent)

    def test_seven_endpoint_sources_and_owners(self):
        def item(ti, tau):
            return dict(tau_index=ti, tau=tau, errors=[[-1., 1.]]*6, owners=[[0, 0]]*6)
        new = [item(i, t) for i, t in enumerate(TAUS)]
        inherited = [item(0, .15), item(1, .16)]
        endpoints = combine_endpoints(new, inherited)
        self.assertEqual([e['boundary_index'] for e in endpoints], list(range(26, 33)))
        self.assertEqual(endpoints[4]['source'], 'FROZEN_DIRECT_POINT')
        self.assertEqual(endpoints[5]['source'], 'NEW_ENDPOINT_SUPPORT')
        with self.assertRaises(ValueError):
            combine_endpoints(new[:-1], inherited)
        inherited[0]['errors'][0] = [1., -1.]
        with self.assertRaises(ValueError):
            combine_endpoints(new, inherited)

    def test_new_query_identity_is_five_points_not_old_two(self):
        request, _, context, model, snapshot = old_test.DirectFutureReader().fixture()
        request.update(id=2200, tau_index=4, tau=.155)
        check_request(request, [context], [model], snapshot, 2200)
        original = copy.deepcopy(request)
        for mutate in (lambda v: v.update(tau=.16), lambda v: v.update(id=0),
                       lambda v: v.update(sign=-1), lambda v: v.update(current_time=1009.6),
                       lambda v: v['model'].update(rhs_revision=18)):
            bad = copy.deepcopy(original)
            mutate(bad)
            with self.assertRaises(ValueError):
                check_request(bad, [context], [model], snapshot, 2200)
        with self.assertRaisesRegex(ValueError, 'missing'):
            new_unions([], [context])

    def test_later_long_window_cannot_satisfy_zero_connected_gate(self):
        cells = [dict(start=k/200, end=(k+1)/200, ideal_cell_sufficient=(k >= 100)) for k in range(200)]
        result = windows(cells)
        self.assertTrue(result['after_assumed50ms']['retains_Tc'])
        self.assertFalse(result['necessary_window_gate_pass'])
        self.assertEqual(F(result['connected_zero_end_exact']), 0)
        for k, cell in enumerate(cells):
            cell['ideal_cell_sufficient'] = k < 32
        result = windows(cells)
        self.assertTrue(result['necessary_window_gate_pass'])
        self.assertEqual(F(result['connected_zero_end_exact']), F(.16))
        cells[26]['ideal_cell_sufficient'] = False
        self.assertFalse(windows(cells)['necessary_window_gate_pass'])

    def test_published_full_and_available_windows_are_exact(self):
        cells = [dict(start=k/200, end=(k+1)/200, ideal_cell_sufficient=k < 32) for k in range(200)]
        end, delay = F(.16), F(.05)
        published = dict(intervals_exact=[['0', str(end)]], available_intervals_exact=[[str(delay), str(end)]],
            sufficient_cells=list(range(32)), longest_exact=str(end), connected_exact=['0', str(end)],
            connected_ideal_length_exact=str(end), connected_remaining_exact=str(end-delay),
            connected_remaining_s=float(end-delay), retains_Tc=True)
        check_published_windows(published, cells, delay)
        published['connected_remaining_exact'] = str(F(.2))
        with self.assertRaisesRegex(ValueError, 'window differs'):
            check_published_windows(published, cells, delay)

    def geometry_fixture(self):
        *_, snapshot = old_test.DirectFutureReader().fixture()
        errors = [[[[0., 0.] for _ in range(3)] for _ in range(6)] for _ in range(200)]
        cells = [dict(start=k/200, end=(k+1)/200, axis_error=errors[k], balls=[1.]*4,
                      ideal_gap_budget_m=.001, inside_original_task=True, ideal_cell_sufficient=True) for k in range(200)]
        parent = dict(cells=copy.deepcopy(cells))
        result = dict(variant='endpoint_curvature_intersection', origin=snapshot['origin'],
            curves=[a['curve'] for a in snapshot['axes']], rate=[0., 0.], cells=cells, H_s=0,
            not_actual_source_or_control_or_plant=True, ideal_inside_cells=200, minimum_inside_ideal_gap_m=.001)
        geometry = type('FixedIndependentGeometry', (), {'gap': staticmethod(lambda *args: F(.001))})
        return result, errors, parent, snapshot, geometry

    def test_complete200_geometry_and_unchanged_cells(self):
        values = self.geometry_fixture()
        self.assertEqual(len(geometry_checks(*values)), 200)
        values[0]['cells'][100]['balls'][0] = 2.
        with self.assertRaisesRegex(ValueError, 'unchanged194'):
            geometry_checks(*values)

    def test_changed_cell_budget_is_independent_and_strict(self):
        values = self.geometry_fixture()
        values[0]['cells'][26]['ideal_gap_budget_m'] = math.nextafter(.001, -math.inf)
        with self.assertRaisesRegex(ValueError, 'independent foot'):
            geometry_checks(*values)
        values = self.geometry_fixture()
        values[0]['cells'][26]['ideal_gap_budget_m'] = .005
        with self.assertRaisesRegex(ValueError, 'strict5mm'):
            geometry_checks(*values)


if __name__ == '__main__':
    unittest.main()
