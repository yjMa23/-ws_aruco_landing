#!/usr/bin/env python3
"""Unit tests for readiness direction constraint-feasibility geometry."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from analyze_readiness_acceleration_direction_governor import ControlRow  # noqa: E402
from analyze_readiness_direction_constraint_feasibility import (  # noqa: E402
    BASELINE_CONFLICTING_AND_INFEASIBLE,
    BASELINE_CONFLICTING_BUT_FEASIBLE,
    BASELINE_NON_CONFLICTING,
    DIRECTION_DEGENERATE,
    FeasibleBox,
    classify_geometry,
    closest_feasible_point,
    frozen_feasible_box,
    maximum_dot_in_box,
)


class ReadinessDirectionConstraintFeasibilityTest(unittest.TestCase):
    def row(self, x: float, y: float, dx: float, dy: float) -> ControlRow:
        return ControlRow(1.0, 0, x, y, dx, dy)

    def previous(self, x: float, y: float) -> ControlRow:
        return ControlRow(0.95, 0, x, y, 0.0, 0.0)

    def test_frozen_box_respects_absolute_and_increment_limits(self) -> None:
        box = frozen_feasible_box(1.4, -1.4)
        self.assertAlmostEqual(box.lower_x, 1.15)
        self.assertAlmostEqual(box.upper_x, 1.5)
        self.assertAlmostEqual(box.lower_y, -1.5)
        self.assertAlmostEqual(box.upper_y, -1.15)

    def test_conflicting_but_feasible_returns_nearest_boundary_point(self) -> None:
        result = classify_geometry(self.row(-0.20, 0.0, 1.0, 0.0), self.previous(0.0, 0.0))
        self.assertEqual(result.classification, BASELINE_CONFLICTING_BUT_FEASIBLE)
        self.assertAlmostEqual(result.witness_x or 0.0, 0.0)
        self.assertAlmostEqual(result.witness_y or 0.0, 0.0)
        self.assertAlmostEqual(result.witness_change_x or 0.0, 0.20)
        self.assertAlmostEqual(result.witness_change_l2 or 0.0, 0.20)
        self.assertTrue(result.baseline_contract_valid)

    def test_conflicting_and_infeasible_when_rate_box_stays_negative(self) -> None:
        result = classify_geometry(self.row(-1.50, 0.0, 1.0, 0.0), self.previous(-1.50, 0.0))
        self.assertEqual(result.classification, BASELINE_CONFLICTING_AND_INFEASIBLE)
        self.assertIsNone(result.witness_x)
        self.assertLess(result.maximum_feasible_dot or 0.0, 0.0)

    def test_non_conflicting_baseline_is_its_own_witness(self) -> None:
        result = classify_geometry(self.row(0.10, -0.05, 1.0, 0.0), self.previous(0.0, 0.0))
        self.assertEqual(result.classification, BASELINE_NON_CONFLICTING)
        self.assertAlmostEqual(result.witness_x or 0.0, 0.10)
        self.assertAlmostEqual(result.witness_y or 0.0, -0.05)
        self.assertAlmostEqual(result.witness_change_l2 or 0.0, 0.0)

    def test_degenerate_direction_is_classified_without_changing_command(self) -> None:
        result = classify_geometry(self.row(0.10, -0.05, 1.0e-12, 0.0), self.previous(0.0, 0.0))
        self.assertEqual(result.classification, DIRECTION_DEGENERATE)
        self.assertAlmostEqual(result.witness_x or 0.0, 0.10)
        self.assertAlmostEqual(result.witness_y or 0.0, -0.05)

    def test_closest_point_handles_halfspace_line_box_edge_intersection(self) -> None:
        box = FeasibleBox(-0.25, 0.25, -0.25, 0.25)
        point = closest_feasible_point(-0.25, 0.20, 1.0, 1.0, box)
        self.assertIsNotNone(point)
        assert point is not None
        self.assertAlmostEqual(point[0] + point[1], 0.0, places=9)
        self.assertGreaterEqual(point[0], box.lower_x - 1.0e-9)
        self.assertLessEqual(point[1], box.upper_y + 1.0e-9)

    def test_maximum_dot_selects_box_corner_analytically(self) -> None:
        box = FeasibleBox(-0.4, 0.2, -0.1, 0.3)
        self.assertAlmostEqual(maximum_dot_in_box(box, 2.0, -3.0), 0.7)
        self.assertTrue(math.isfinite(maximum_dot_in_box(box, -2.0, 3.0)))


if __name__ == "__main__":
    unittest.main(verbosity=2)
