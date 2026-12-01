"""Deterministic gate cases evaluated without invoking SLSQP."""
import unittest

import numpy as np

from verify import Geometry, terminal_enclosure, verify_candidate
from witness import GAP, ROOT_WIDTH, foot_velocity, search_margins, selected_foot


def run(model, entries):
    class Regression(unittest.TestCase):
        def setUp(self):
            self.entry = entries["CENTER_RELATIVE"]
            self.x = np.array(self.entry["state"])
            self.u = np.array(self.entry["previous"])

        def fixture(self):
            x = self.x.copy()
            u = np.array([model.gravity * model.mass, 0., 0., 0.])
            x[3:6] = [0., 0., .025]
            _, row = model.point(x, u, u, 0., 0.)
            x[2] += .2 * row[GAP].min() - .0002
            return x, u

        def test_tc_geometry_and_gap_derivative(self):
            for entry in entries.values():
                x, u = map(np.asarray, (entry["state"], entry["previous"]))
                _, row = model.point(x, u, u, 0., 0.)
                _, end = model.point(x, u, u, 0., 1e-6)
                np.testing.assert_allclose(.2 * row[GAP], entry["archived_tc_metrics"]["gap_m"],
                                           atol=2e-15, rtol=0)
                np.testing.assert_allclose(foot_velocity(row)[:, 2], entry["archived_tc_metrics"]["vn_mps"],
                                           atol=2e-15, rtol=0)
                np.testing.assert_allclose(.2 * (end[GAP] - row[GAP]) / 1e-6,
                                           foot_velocity(row)[:, 2], atol=2e-6, rtol=0)
                self.assertTrue(np.all(row[:39] >= 0))

        def test_search_grid_assembly(self):
            rows = model.grid(self.x, self.u, np.tile(self.u, (16, 1)))
            selected = selected_foot(model, self.x, self.u)
            margins = search_margins(rows, selected)
            self.assertEqual(margins.shape, (160 * 23 + 16 * 16 + 22 + 12 + 1,))
            self.assertTrue(np.isfinite(margins).all())
            self.assertEqual(margins[-1], -rows[-1, GAP[selected]])

        def test_continuous_clearance(self):
            left = model.point(self.x, self.u, self.u, 0., 0.)
            right = model.point(self.x, self.u, self.u, 0., .005)
            geometry = Geometry(model)
            self.assertIsNone(geometry.scan(self.x, self.u, self.u, 0., (0., .005), left, right))
            self.assertGreater(geometry.min_proven_gap, 0.)

        def test_crossing_and_earlier_contact(self):
            x, u = self.fixture()
            entry = dict(state=x, previous=u)
            candidate = dict(controls=np.tile(u, (16, 1)), selected_foot=selected_foot(model, x, u))
            report = verify_candidate(model, entry, candidate)
            event = report["event"]
            self.assertLessEqual(event["bracket_width_s"], ROOT_WIDTH)
            self.assertGreater(event["gap_left_m"][event["crossing_feet"][0]], 0.)
            self.assertLess(event["gap_right_m"][event["crossing_feet"][0]], 0.)
            self.assertLess(event["hi"], .795)
            self.assertEqual(report["continuous_status"], "UNKNOWN")
            self.assertTrue(any("outside nominal bracket" in reason
                                for reason in report["rejection_reasons"]))

        def test_invalid_box_slew_and_state(self):
            controls = np.tile(self.u, (16, 1))
            for command in (np.array([-1., 0., 0., 0.]), self.u + [0., .16, 0., 0.]):
                controls[0] = command
                result = verify_candidate(model, self.entry, dict(controls=controls))
                self.assertIn("invalid command box/slew", result["rejection_reasons"][0])
            x = self.x.copy()
            x[6:] = 0
            with self.assertRaisesRegex(ValueError, "rejected point"):
                model.point(x, self.u, self.u, 0., 0.)

        def test_terminal_enclosure_rejects_excess_velocity(self):
            x, u = self.fixture()
            x[3:6] = [.30, 0., .25]
            _, row = model.point(x, u, u, 0., 0.)
            bound = terminal_enclosure(model, x, row, u, 0., ROOT_WIDTH, [0])
            self.assertLess(min(bound["terminal42_rows_20_to_41"][4:16]), 0.)
            self.assertLess(bound["foot_proxy_margins_lower"][0][0], 0.)

    suite = unittest.defaultTestLoader.loadTestsFromTestCase(Regression)
    if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
        raise SystemExit(1)
