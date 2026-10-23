"""Small synthetic causal-base bridge tests; never call LP or old prepare."""
import copy
from fractions import Fraction as F
import math
import unittest
from unittest.mock import patch
import causal_taylor_closure as c


class CausalTaylorClosure(unittest.TestCase):
    def fixture(self):
        prior = [[[[-3., 3.], [-4., 4.], [0., 0.]] for _ in range(6)] for _ in range(200)]
        endpoints = [dict(boundary_index=k, tau=float(k/200), errors=[[-.3, .1] for _ in range(6)]) for k in range(26, 33)]
        for axis in range(6):
            prior[21][axis][0] = [-.2, .4]
            for cell, d2 in zip(range(22, 26), ((-2., 3.), (-5., 4.), (-3., 7.), (-4., 6.))):
                prior[cell][axis][2] = list(d2)
        return endpoints, prior

    def test_bridge_union_boxes_exact_signs_and_no_lp(self):
        endpoints, prior = self.fixture()
        with patch.object(c.e, 'prepare', side_effect=AssertionError('old prepare forbidden')), \
             patch.object(c.e, 'discover', side_effect=AssertionError('LP forbidden')):
            shared, audit = c.combine(endpoints, prior)
        h = F(.13)-F(.11)
        self.assertEqual(len(audit), 10)
        for item in audit[:4]:
            self.assertEqual(item['parent_d2'], [[-5., 7.]]*6)
            self.assertEqual(item['h_exact'], str(h))
            self.assertNotEqual(h, F(.02))
            self.assertEqual(item['endpoint_indices'], [22, 26])
            lo, hi = shared[item['cell']][0][0]
            self.assertLessEqual(F(lo), F(-.3)-7*h*h/8)
            self.assertGreaterEqual(F(hi), F(.4)+5*h*h/8)
            self.assertEqual(item['per_axis_exact'][0]['lower_subtrahend_exact'], str(7*h*h/8))
        self.assertEqual(shared[26][0][0], [-.3, .1])
        self.assertEqual(prior[22][0][0], [-3., 3.])

    def test_convex_concave_zero_and_empty_intersection(self):
        for d2 in ((2., 2.), (-2., -2.), (0., 0.)):
            endpoints, prior = self.fixture()
            for endpoint in endpoints: endpoint['errors'] = [[0., 0.] for _ in range(6)]
            for axis in range(6):
                prior[21][axis][0] = [0., 0.]
                for k in range(22, 26): prior[k][axis][2] = list(d2)
            shared, _ = c.combine(endpoints, prior)
            lo, hi = shared[22][0][0]
            self.assertLessEqual(lo, 0.)
            self.assertGreaterEqual(hi, 0.)
            self.assertEqual(lo == 0., d2[1] <= 0.)
            self.assertEqual(hi == 0., d2[0] >= 0.)
        endpoints, prior = self.fixture();prior[24][0][0] = [2., 3.]
        with self.assertRaisesRegex(AssertionError, 'empty bridge intersection'): c.combine(endpoints, prior)

    def test_bad_boundary_missing_endpoint_nonfinite_or_inverted_curvature(self):
        endpoints, prior = self.fixture()
        bad = copy.deepcopy(endpoints);bad[0]['tau'] = .135
        with self.assertRaises(AssertionError): c.combine(bad, prior)
        with self.assertRaises(AssertionError): c.combine(endpoints[:-1], prior)
        for d2 in ((math.nan, 1.), (-1., math.inf), (2., 1.)):
            bad = copy.deepcopy(prior);bad[24][0][2] = list(d2)
            with self.assertRaises(AssertionError): c.combine(endpoints, bad)

    def test_190_cells_and_all_derivatives_literal_guard_even_with_claimed_sha(self):
        endpoints, prior = self.fixture();shared, _ = c.combine(endpoints, prior)
        report = c.literal_protection(prior, shared)
        self.assertEqual(report['unchanged_cells'], 190)
        self.assertTrue(report['all200_d1_d2_byte_equal'])
        for cell in range(200):
            if cell not in c.CHANGED:
                self.assertEqual(report['parent_compact_sha256'][cell], report['after_compact_sha256'][cell])
        for cell, axis, derivative in ((21, 0, 0), (32, 5, 0), (22, 0, 1), (31, 5, 2)):
            wrong = copy.deepcopy(shared);wrong[cell][axis][derivative][0] += 1e-9
            with patch.object(c, 'sha', return_value='correct claimed SHA'):
                with self.assertRaises(AssertionError): c.literal_protection(prior, wrong)


if __name__ == '__main__':
    unittest.main()
