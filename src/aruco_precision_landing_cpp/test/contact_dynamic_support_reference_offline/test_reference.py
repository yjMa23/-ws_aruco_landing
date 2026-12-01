"""Independent finite differences and original evaluator checks."""
import sys
import unittest

import numpy as np

from reference import Inputs, Point, S, compare_native, make_report

NATIVE = sys.argv.pop()


class ReferenceTest(unittest.TestCase):
    def setUp(self):
        self.inputs = Inputs()

    def test_static_and_tilted_gravity(self):
        i = self.inputs
        level = Point(i, 1001.8, "level")
        tilt = Point(i, 1001.8, "tilted")
        np.testing.assert_allclose(level.fn, .005, atol=1e-12, rtol=0)
        np.testing.assert_allclose(level.command[0], i.mass * i.gravity - .02, atol=1e-12)
        np.testing.assert_allclose(level.torque, [-.0002, -.0004, 0.], atol=1e-12)
        self.assertLess(level.residual_norm, 1e-10)
        self.assertGreater(level.bound_margin, 0)
        self.assertAlmostEqual(tilt.residual_norm, i.mass * i.gravity * np.sin(.02), places=12)
        self.assertLess(tilt.bound_margin, 0)
        self.assertFalse(tilt.normal_incompatible)
        self.assertLess(tilt.residual[1], 0)
        compare_native(i, [level, tilt], NATIVE)

    def test_independent_derivatives_and_material_projection(self):
        i = self.inputs
        h = 2e-4

        def geometry(t):
            # Pose-only Rodrigues expansion, independent of the twist calculation.
            angle = i.roll[0] * np.sin(i.roll[1] * t + i.roll[2])
            c, s = np.cos(angle), np.sin(angle)
            rb = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
            rd = rb @ S
            origin = np.array([0, 0, i.heave[0] * np.sin(i.heave[1] * t + i.heave[2])])
            p = origin + rd @ i.target - rb @ i.arm_c - rd[:, 2] * (.005 / i.k)
            return p, rb, rd, origin

        def vee(mat):
            return np.array([mat[2, 1], mat[0, 2], mat[1, 0]])

        for absolute in (1001.8, 1001.9, 1002.):
            p = Point(i, absolute)
            t = absolute - i.epoch
            x, r, rd, origin = geometry(t)
            before, after = geometry(t-h), geometry(t+h)
            xd = (after[0]-before[0])/(2*h)
            xdd = (after[0]+before[0]-2*x)/h**2
            omega = vee(r.T @ (after[1]-before[1])/(2*h))
            alpha = vee(r.T @ (after[1]+before[1]-2*r)/h**2)
            for actual, expected in ((p.p, x), (p.v, xd), (p.a, xdd),
                                     (p.omega, omega), (p.alpha, alpha)):
                np.testing.assert_allclose(actual, expected, rtol=0, atol=5e-8)
            np.testing.assert_allclose(p.rb, r, rtol=0, atol=1e-12)
            for j, arm in enumerate(i.arms):
                foot = x + r @ arm
                material = rd.T @ (foot-origin)
                material[2] = 0.
                delta = [(y + rot @ arm) - (o + deck @ material)
                         for y, rot, deck, o in (before, after)]
                rel = rd.T @ (delta[1]-delta[0])/(2*h)
                np.testing.assert_allclose(p.relative[j], rel, rtol=0, atol=1e-10)
                self.assertGreater(p.relative[j, 1], 0)
                self.assertLess((rd.T @ p.forces[j])[1], 0)

    def test_frozen_grid_and_raw_gate(self):
        points, report = make_report(self.inputs, NATIVE)
        self.assertEqual(len(points), 41)
        self.assertEqual([p["time_abs_s"] for p in points[::10]],
                         [1001.8, 1001.85, 1001.9, 1001.95, 1002.])
        self.assertEqual(points[0]["slew_50ms"], "UNKNOWN")
        self.assertTrue(all(p["slew_50ms"] is True for p in points[10::10]))
        self.assertTrue(all(p["box"] is True for p in points))
        self.assertTrue(all(p["residual_norm_n"] > 1e-10 for p in points))
        self.assertTrue(all(p["necessary_margin_n"] < 0 for p in points))
        self.assertEqual(report["reachability"], "UNKNOWN")
        self.assertEqual(report["physical_pairs_spent"], 0)


if __name__ == "__main__":
    unittest.main()
