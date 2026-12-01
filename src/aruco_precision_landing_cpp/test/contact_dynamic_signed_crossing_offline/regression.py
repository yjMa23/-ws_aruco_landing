import unittest

import numpy as np

from crossing import (BUDGET, GAP, Geometry, isolate, signed, thrust_sensitivity,
                      check_commands, check_terminal)


class Regression(unittest.TestCase):
    def test_sensitivity(self):
        for w in ([0., 0., 0.], [1.5, -1.5, 1.5], [.02, .03, -.11]):
            k, reference = thrust_sensitivity(np.eye(3), np.array(w),
                                              np.array([0., 0., -1.]), 1.5, .05)
            self.assertAlmostEqual(k, reference, places=15)
        self.assertAlmostEqual(thrust_sensitivity(np.eye(3), np.zeros(3),
                               np.array([0., 0., -1.]), 1.5, .05)[0], .05**2 / 3)

    def test_old_endpoints_unresolved(self):
        for gap in (6.658e-14, -1.876e-14, BUDGET, -BUDGET):
            self.assertEqual(signed(gap), 0)

    def test_deadband_midpoint(self):
        lo, hi = isolate(lambda t: .01 * (.0025 - t), 0., .005)
        self.assertLess(lo, .0025)
        self.assertGreater(hi, .0025)
        self.assertLessEqual(hi - lo, 1e-6)

    def test_no_reliable_sign(self):
        with self.assertRaisesRegex(ValueError, "reliable"):
            isolate(lambda t: BUDGET * (.5 - t), 0., 1.)

    def test_commands_and_terminal(self):
        u = np.zeros((16, 4))
        u[-1, 0] = 3.001
        with self.assertRaisesRegex(ValueError, "slew"):
            check_commands(u, np.zeros(4))
        with self.assertRaisesRegex(ValueError, "terminal42 row 32"):
            margins = np.ones(22)
            margins[12] = -.01
            check_terminal(margins, np.ones((4, 3)), [0])
        proxies = np.ones((4, 3))
        proxies[1, 2] = -.01
        check_terminal(np.ones(22), proxies, [0])
        with self.assertRaisesRegex(ValueError, "foot 1"):
            check_terminal(np.ones(22), proxies, [0, 1])


    def test_earliest_contact_and_near_tie(self):
        class LinearFeet:
            od = 0.

            def interval(self, x, y, u, start, width):
                bounds = np.ones(20)
                bounds[GAP] = np.minimum(x, y)
                return bounds

            def derivative_bounds(self, x, u, start, width):
                return None, None, np.zeros(5), None

        for second, expected in ((.002, [0]), (.00100002, [0, 1])):
            roots = np.array([.001, second, .008, .009])

            def point(t):
                gaps = .01 * (roots - t)
                row = np.ones(110)
                row[GAP] = gaps / .2
                row[83:93:3] = -.01
                return gaps, row

            geometry = Geometry(LinearFeet())
            self.assertIsNone(geometry.scan(point, np.zeros(4), 0., 0., .0005))
            bracket = geometry.scan(point, np.zeros(4), 0., .0005, .005)
            self.assertLess(bracket["lo"], .001)
            self.assertGreater(bracket["hi"], .001)
            self.assertLess(bracket["hi"], .001001)
            self.assertEqual(bracket["possible_feet"], expected)
            self.assertGreater(geometry.clearance, 0.)


if __name__ == "__main__":
    unittest.main()
