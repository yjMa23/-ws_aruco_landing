"""Causal Taylor, fixed bridge and 190-cell faults; no producer or LP import."""
import copy
from fractions import Fraction as F
import math
import unittest
import test_verify_endpoint_curvature as old_test
from verify_causal_taylor_closure import bridge_intersection, check_geometry, check_taylor, literal_protection
from verify_direction_windows import dependencies
from verify_endpoint_curvature import outward


class CausalTaylorClosureReader(unittest.TestCase):
    def inputs(self):
        helper = old_test.EndpointCurvatureReader()
        points, parent = helper.endpoints(), helper.parent()
        for p in points:
            p['errors'] = [[0., 0.] for _ in range(6)]
        parent[21] = [[[0., 0.], [-2., 2.], [0., 0.]] for _ in range(6)]
        return points, parent

    def test_bridge_uses_union_not_intersection_of_error_curvature(self):
        points, parent = self.inputs()
        parent[22][0][2] = [1., 8.]
        parent[23][0][2] = [-10., -4.]
        shared, audit = bridge_intersection(points, parent)
        h = F(.13)-F(.11)
        self.assertEqual(audit[0]['parent_d2'][0], [-10., 8.])
        self.assertEqual(F(audit[0]['per_axis_exact'][0]['lower_exact']), -h*h)
        self.assertEqual(F(audit[0]['per_axis_exact'][0]['upper_exact']), F(10)*h*h/8)
        self.assertLessEqual(F(shared[22][0][0][0]), -h*h)
        self.assertGreaterEqual(F(shared[25][0][0][1]), F(10)*h*h/8)
        self.assertEqual([p['cell'] for p in audit], list(range(22, 32)))

    def test_bridge_left_source_is_full_cell21_box(self):
        points, parent = self.inputs()
        parent[21][0][0] = [-1., 2.]
        shared, audit = bridge_intersection(points, parent)
        self.assertEqual(shared[22][0][0], [-1., 2.])
        self.assertEqual(audit[0]['left_source_cell'], 21)
        self.assertEqual(audit[0]['endpoint_indices'], [22, 26])
        self.assertEqual(F(audit[0]['h_exact']), F(.13)-F(.11))
        self.assertNotEqual(F(audit[0]['h_exact']), F(.02))

    def test_empty_bridge_and_wrong_endpoint_stop(self):
        points, parent = self.inputs()
        parent[22][0][0] = [2., 3.]
        with self.assertRaisesRegex(ValueError, 'empty'):
            bridge_intersection(points, parent)
        points[0]['tau'] = .13000000000000003
        with self.assertRaises(ValueError):
            bridge_intersection(points, self.inputs()[1])
        with self.assertRaises(ValueError):
            bridge_intersection(points[:-1], self.inputs()[1])

    def test_190_cells_and_all_d1d2_remain_byte_equal(self):
        points, parent = self.inputs()
        shared, _ = bridge_intersection(points, parent)
        receipt = literal_protection(shared, parent)
        self.assertEqual(receipt['unchanged_cells'], 190)
        for mutate in (lambda v: v[21][0][0].__setitem__(0, -1e-20),
                       lambda v: v[22][0][1].__setitem__(0, -1.),
                       lambda v: v[31][0][2].__setitem__(0, -.1),
                       lambda v: v[199][0][0].__setitem__(0, -9.)):
            bad = copy.deepcopy(shared)
            mutate(bad)
            with self.assertRaises(ValueError):
                literal_protection(bad, parent)

    def taylor_fixture(self):
        _, geometry = dependencies()
        origin = 1009.65
        axis = dict(current_time=origin, complete=True, current_lower=[-1., -.1, -.2], current_upper=[1., .1, .2],
            curve=dict(kind='current_state_taylor', reference=origin, mean_pva=[0., 0., 0.]), physical_jerk_cap=.8,
            retained=[dict(id=0, cap=.25, interval=[1., 1.]), dict(id=1, cap=.1, interval=[.5, 2.])])
        axes = [copy.deepcopy(axis) for _ in range(6)]
        cells = []
        for k in range(200):
            period = F(float(k/200)), F(float((k+1)/200))
            error = [[list(geometry.current_math.error(a, origin, d, period)) for d in range(3)] for a in axes]
            stored = [[[outward(p[0], False), outward(p[1], True)] for p in values] for values in error]
            cells.append(dict(start=k/200, end=(k+1)/200, axis_error=stored))
        return dict(origin=origin, axes=axes, continuous=dict(cells=cells, rate=[0., 0.])), geometry

    def test_complete3600_original_error_formulas_and_all_leaf_J(self):
        snapshot, geometry = self.taylor_fixture()
        proof = check_taylor(snapshot, geometry)
        self.assertEqual(proof['derivative_intervals'], 3600)
        self.assertEqual(len(proof['proofs']), 3600)
        self.assertEqual(F(proof['physical_J'][0]['required_J_exact']), F(.1)*8)
        snapshot['axes'][0]['physical_jerk_cap'] = .79
        with self.assertRaisesRegex(ValueError, 'retained leaf'):
            check_taylor(snapshot, geometry)

    def test_correct_identity_cannot_hide_wrong_taylor_error(self):
        snapshot, geometry = self.taylor_fixture()
        snapshot['continuous']['cells'][100]['axis_error'][0][2][0] += .01
        with self.assertRaisesRegex(ValueError, 'formula underbound'):
            check_taylor(snapshot, geometry)

    def test_stale_reference_mean_and_nonfinite_physical_prior(self):
        for mutate in (lambda s: s['axes'][0]['curve'].update(reference=1009.6),
                       lambda s: s['axes'][0]['curve']['mean_pva'].__setitem__(0, .1),
                       lambda s: s['axes'][0]['retained'][0].update(cap=math.nan)):
            snapshot, geometry = self.taylor_fixture()
            mutate(snapshot)
            with self.assertRaises((ValueError, AssertionError)):
                check_taylor(snapshot, geometry)

    def geometry_fixture(self):
        result, errors, parent, snapshot, geometry = old_test.EndpointCurvatureReader().geometry_fixture()
        result['variant'] = 'causal_taylor_endpoint_closure'
        snapshot['continuous']['cells'] = parent['cells']
        return result, errors, snapshot, geometry

    def test_all200_geometry_and_190_literal_guard(self):
        values = self.geometry_fixture()
        self.assertEqual(len(check_geometry(*values)), 200)
        values[0]['cells'][21]['balls'][0] = 2.
        with self.assertRaisesRegex(ValueError, 'unchanged190'):
            check_geometry(*values)

    def test_bridge_geometry_error_and_strict5mm_are_rejected(self):
        values = self.geometry_fixture()
        values[0]['cells'][22]['ideal_gap_budget_m'] = math.nextafter(.001, -math.inf)
        with self.assertRaisesRegex(ValueError, 'foot geometry'):
            check_geometry(*values)
        values = self.geometry_fixture()
        values[0]['cells'][22]['ideal_gap_budget_m'] = .005
        with self.assertRaisesRegex(ValueError, 'strict5mm'):
            check_geometry(*values)


if __name__ == '__main__':
    unittest.main()
