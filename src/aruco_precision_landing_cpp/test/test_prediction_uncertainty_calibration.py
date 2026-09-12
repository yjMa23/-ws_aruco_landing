#!/usr/bin/env python3

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from run_deck_motion_shadow_experiments import parse_uint32_seed  # noqa: E402
from evaluate_prediction_uncertainty_calibration import (  # noqa: E402
    CHI2_3_95,
    PHASE_B_FINAL_SEED_MINIMUM,
    canonical_support_points_deck,
    conformal_bound,
    empirical_quantile_bound,
    inject_state_covariance_queries,
    normal_angle_error,
    parse_state_covariance_output,
    propagate_ca_covariance,
    so3_geodesic_error,
    support_point_states,
    trusted_horizon_from_coverage,
    validate_phase_b_seed,
)


class PredictionUncertaintyCalibrationTest(unittest.TestCase):
    def test_runner_seed_parser_accepts_formal_namespace(self) -> None:
        self.assertEqual(parse_uint32_seed("30001"), 30001)
        self.assertEqual(parse_uint32_seed("40702"), 40702)
        self.assertEqual(parse_uint32_seed("4294967295"), 4294967295)
        with self.assertRaises(Exception):
            parse_uint32_seed("-1")
        with self.assertRaises(Exception):
            parse_uint32_seed("4294967296")

    def test_phase_b_seed_guard_rejects_final_namespace(self) -> None:
        validate_phase_b_seed(30001, "design")
        validate_phase_b_seed(40702, "heldout")
        with self.assertRaises(ValueError):
            validate_phase_b_seed(PHASE_B_FINAL_SEED_MINIMUM, "design")
        with self.assertRaises(ValueError):
            validate_phase_b_seed(30001, "heldout")

    def test_so3_geodesic_is_quaternion_sign_invariant(self) -> None:
        identity = (1.0, 0.0, 0.0, 0.0)
        negative_identity = (-1.0, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(so3_geodesic_error(identity, negative_identity), 0.0, places=12)
        half = math.sin(math.pi / 8.0)
        q = (math.cos(math.pi / 8.0), half, 0.0, 0.0)
        self.assertAlmostEqual(so3_geodesic_error(identity, q), math.pi / 4.0, places=12)

    def test_normal_angle_ignores_yaw(self) -> None:
        identity = (1.0, 0.0, 0.0, 0.0)
        yaw90 = (math.cos(math.pi / 4.0), 0.0, 0.0, math.sin(math.pi / 4.0))
        self.assertAlmostEqual(normal_angle_error(identity, yaw90), 0.0, places=12)

    def test_canonical_support_points_use_frd_to_deck_up_convention(self) -> None:
        points = canonical_support_points_deck()
        self.assertEqual(len(points), 4)
        self.assertEqual(points[0], (-0.125, 0.132, 0.0))
        self.assertEqual(points[1], (0.125, 0.132, 0.0))
        self.assertEqual(points[2], (-0.125, -0.132, 0.0))
        self.assertEqual(points[3], (0.125, -0.132, 0.0))

    def test_support_point_velocity_contains_omega_cross_r(self) -> None:
        pose = SimpleNamespace(
            position=(0.0, 0.0, 0.0),
            orientation=(1.0, 0.0, 0.0, 0.0),
            linear_velocity=(0.0, 0.0, 0.0),
            angular_velocity=(0.0, 0.0, 2.0),
        )
        states = support_point_states(pose)
        first = states[0]
        self.assertAlmostEqual(first["velocity"][0], -2.0 * 0.132, places=12)
        self.assertAlmostEqual(first["velocity"][1], 2.0 * -0.125, places=12)
        self.assertAlmostEqual(first["velocity"][2], 0.0, places=12)

    def test_empirical_and_conformal_bounds_are_design_only_order_statistics(self) -> None:
        scores = [float(value) for value in range(1, 101)]
        self.assertAlmostEqual(empirical_quantile_bound(scores, 0.95), 95.05)
        # ceil((100+1)*0.95)=96 -> 96th one-indexed sample.
        self.assertEqual(conformal_bound(scores, 0.05), 96.0)

    def test_ca_covariance_propagation_matches_scalar_axis_transition(self) -> None:
        covariance = [[0.0] * 9 for _ in range(9)]
        covariance[0][0] = 1.0
        covariance[3][3] = 4.0
        covariance[6][6] = 9.0
        propagated = propagate_ca_covariance(covariance, 2.0, jerk_std=0.0)
        # p = p0 + 2 v0 + 2 a0 => var = 1 + 4*4 + 4*9 = 53.
        self.assertAlmostEqual(propagated[0][0], 53.0, places=10)
        self.assertAlmostEqual(propagated[3][3], 4.0 + 4.0 * 9.0, places=10)
        self.assertGreater(CHI2_3_95, 7.8)

    def test_state_covariance_query_is_additive_and_parser_preserves_full_matrices(self) -> None:
        replay = "CONFIG 1\nPREDICT 7 12.5\nINPUT 12.4 1 0 0 1 1 0 0 0 0 0 0\n"
        augmented = inject_state_covariance_queries(replay)
        self.assertIn("PREDICT 7 12.5\nSTATE_COVARIANCE 7\n", augmented)
        values = [12.4] + [float(value) for value in range(1, 163)]
        parsed = parse_state_covariance_output(
            "V\t7\t1\t" + "\t".join(str(value) for value in values) + "\nV\t8\t0\n"
        )
        self.assertTrue(parsed[7].valid)
        self.assertEqual(len(parsed[7].translation), 81)
        self.assertEqual(len(parsed[7].rotation), 81)
        self.assertEqual(parsed[7].translation[0], 1.0)
        self.assertEqual(parsed[7].rotation[-1], 162.0)
        self.assertFalse(parsed[8].valid)

    def test_trusted_horizon_is_contiguous_and_cannot_recover_after_failure(self) -> None:
        rows = [
            {"horizon_s": 0.0, "matrix_coverage": 0.97, "scenario_coverages": [0.96, 0.95]},
            {"horizon_s": 0.05, "matrix_coverage": 0.96, "scenario_coverages": [0.95, 0.94]},
            {"horizon_s": 0.10, "matrix_coverage": 0.94, "scenario_coverages": [0.94, 0.92]},
            {"horizon_s": 0.15, "matrix_coverage": 0.99, "scenario_coverages": [0.99, 0.99]},
        ]
        self.assertEqual(trusted_horizon_from_coverage(rows), 0.05)


if __name__ == "__main__":
    unittest.main()
