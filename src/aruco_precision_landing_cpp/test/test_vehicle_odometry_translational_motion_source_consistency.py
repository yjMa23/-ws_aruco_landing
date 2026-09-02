#!/usr/bin/env python3
from __future__ import annotations

import inspect
from pathlib import Path
import sys
import unittest

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_vehicle_odometry_translational_motion_source_consistency as subject  # noqa: E402
from diagnose_joint_visual_twist_error_source_oracle import GroundTruthPose  # noqa: E402
from evaluate_raw_image_multiframe_planar_board_twist import OdomSample  # noqa: E402


IDENTITY_Q = (1.0, 0.0, 0.0, 0.0)


def mapped_velocity(time_s: float, velocity: tuple[float, float, float]) -> subject.MappedVelocitySample:
    return subject.MappedVelocitySample(
        time_s,
        int(round(time_s * 1.0e6)) + 1,
        velocity,
        (0.01, 0.02, 0.03),
        0,
        100,
    )


def position_sample(time_s: float, position: tuple[float, float, float]) -> OdomSample:
    return OdomSample(time_s, position, IDENTITY_Q)


class VehicleOdometryTranslationalMotionSourceConsistencyTest(unittest.TestCase):
    def test_velocity_interpolation_exact_and_interior(self) -> None:
        samples = [mapped_velocity(0.0, (0.0, 0.0, 0.0)), mapped_velocity(1.0, (2.0, 4.0, 6.0))]
        self.assertEqual(subject.interpolate_velocity(samples, 0.0), (0.0, 0.0, 0.0))
        np.testing.assert_allclose(subject.interpolate_velocity(samples, 0.25), (0.5, 1.0, 1.5), atol=1.0e-12)

    def test_position_interpolation_semantics_match_existing_helper(self) -> None:
        samples = [position_sample(0.0, (0.0, 0.0, 0.0)), position_sample(1.0, (2.0, 4.0, 6.0))]
        interpolated = subject.interpolate_vehicle_odometry(samples, 0.25)
        self.assertIsNotNone(interpolated)
        np.testing.assert_allclose(interpolated.position_ned, (0.5, 1.0, 1.5), atol=1.0e-12)

    def test_trapezoid_integrates_constant_velocity_exactly(self) -> None:
        samples = [mapped_velocity(0.0, (2.0, -1.0, 0.5)), mapped_velocity(1.0, (2.0, -1.0, 0.5))]
        displacement = subject.integrate_piecewise_linear_velocity(samples, 0.2, 0.8)
        self.assertIsNotNone(displacement)
        np.testing.assert_allclose(displacement, (1.2, -0.6, 0.3), atol=1.0e-12)

    def test_trapezoid_integrates_linear_velocity_exactly(self) -> None:
        samples = [mapped_velocity(0.0, (0.0, 0.0, 0.0)), mapped_velocity(0.5, (1.0, 2.0, 0.0)), mapped_velocity(1.0, (2.0, 4.0, 0.0))]
        displacement = subject.integrate_piecewise_linear_velocity(samples, 0.0, 1.0)
        self.assertIsNotNone(displacement)
        np.testing.assert_allclose(displacement, (1.0, 2.0, 0.0), atol=1.0e-12)

    def test_p0_interval_average_is_displacement_over_frozen_horizon(self) -> None:
        samples = [
            position_sample(0.0, (0.0, 0.0, 0.0)),
            position_sample(0.2, (0.04, -0.02, 0.0)),
            position_sample(0.4, (0.08, -0.04, 0.0)),
        ]
        candidates = subject.generate_position_interval_average_source([0.2, 0.4], samples)
        np.testing.assert_allclose(candidates[0.4].value, (0.2, -0.1, 0.0), atol=1.0e-12)

    def test_v0_interval_average_is_integrated_displacement_over_frozen_horizon(self) -> None:
        samples = [mapped_velocity(0.0, (0.2, -0.1, 0.0)), mapped_velocity(0.4, (0.2, -0.1, 0.0))]
        candidates = subject.generate_integrated_velocity_interval_average_source([0.2, 0.4], samples)
        np.testing.assert_allclose(candidates[0.4].value, (0.2, -0.1, 0.0), atol=1.0e-12)

    def test_missing_endpoint_bracketing_fails_v0_generation(self) -> None:
        samples = [mapped_velocity(0.1, (1.0, 0.0, 0.0)), mapped_velocity(0.3, (1.0, 0.0, 0.0))]
        candidates = subject.generate_integrated_velocity_interval_average_source([0.2], samples)
        self.assertEqual(candidates, {})

    def test_integration_excludes_samples_beyond_origin(self) -> None:
        samples = [
            mapped_velocity(0.0, (1.0, 0.0, 0.0)),
            mapped_velocity(0.2, (1.0, 0.0, 0.0)),
            mapped_velocity(0.3, (100.0, 0.0, 0.0)),
        ]
        displacement = subject.integrate_piecewise_linear_velocity(samples, 0.0, 0.2)
        self.assertIsNotNone(displacement)
        np.testing.assert_allclose(displacement, (0.2, 0.0, 0.0), atol=1.0e-12)

    def test_duplicate_identical_velocity_samples_are_deterministic(self) -> None:
        first = mapped_velocity(0.1, (1.0, 2.0, 3.0))
        second = subject.MappedVelocitySample(0.1, 999, (1.0, 2.0, 3.0), (9.0, 9.0, 9.0), 4, 5)
        result = subject.deduplicate_velocity_samples([second, first])
        self.assertEqual(len(result), 1)
        self.assertEqual(result[0].velocity_ned_mps, (1.0, 2.0, 3.0))

    def test_duplicate_conflicting_velocity_samples_fail_closed(self) -> None:
        samples = [mapped_velocity(0.1, (1.0, 2.0, 3.0)), mapped_velocity(0.1, (1.1, 2.0, 3.0))]
        with self.assertRaises(ValueError):
            subject.deduplicate_velocity_samples(samples)

    def test_timing_payload_parsing_supports_legacy_and_checkpointed(self) -> None:
        legacy = subject._parse_timing_mapping((10.0, 123.0, 124.0, 9.9, 0.1, 1.0))
        checkpointed = subject._parse_timing_mapping((7.0, 10.0, 123.0, 124.0, 9.9, 0.1, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0))
        self.assertEqual(legacy, (123, 9.9, True))
        self.assertEqual(checkpointed, (123, 9.9, True))

    def test_conflicting_timing_mapping_fails_closed(self) -> None:
        mapping: dict[int, float] = {}
        subject._insert_mapping(mapping, 100, 1.0)
        with self.assertRaises(RuntimeError):
            subject._insert_mapping(mapping, 100, 1.1)

    def test_candidate_generation_signatures_have_no_ground_truth_argument(self) -> None:
        self.assertEqual(
            tuple(inspect.signature(subject.generate_position_interval_average_source).parameters),
            ("image_times_s", "position_odometry"),
        )
        self.assertEqual(
            tuple(inspect.signature(subject.generate_integrated_velocity_interval_average_source).parameters),
            ("image_times_s", "velocity_samples"),
        )

    def test_ground_truth_change_cannot_change_generated_candidates(self) -> None:
        position = [position_sample(0.0, (0.0, 0.0, 0.0)), position_sample(0.4, (0.08, 0.0, 0.0))]
        velocity = [mapped_velocity(0.0, (0.2, 0.0, 0.0)), mapped_velocity(0.4, (0.2, 0.0, 0.0))]
        first_p0 = subject.generate_position_interval_average_source([0.2], position)
        first_v0 = subject.generate_integrated_velocity_interval_average_source([0.2], velocity)
        unrelated_truth = [GroundTruthPose(0.2, (999.0, -999.0, 5.0), IDENTITY_Q)]
        self.assertEqual(unrelated_truth[0].position_ned[0], 999.0)
        second_p0 = subject.generate_position_interval_average_source([0.2], position)
        second_v0 = subject.generate_integrated_velocity_interval_average_source([0.2], velocity)
        self.assertEqual(first_p0, second_p0)
        self.assertEqual(first_v0, second_v0)

    def test_p0_reproduction_exact_boundary_passes(self) -> None:
        self.assertTrue(
            subject.p0_provenance_pass(
                subject.P0_REFERENCE_RMSE_MPS + subject.P0_REPRODUCTION_TOLERANCE_MPS
            )
        )

    def test_supported_classification_exact_boundaries_pass(self) -> None:
        p0 = subject.P0_REFERENCE_RMSE_MPS
        self.assertEqual(
            subject.classify_source_consistency(
                p0,
                subject.V0_COVERAGE_GATE,
                p0 * subject.V0_RATIO_GATE,
                subject.V0_P95_GATE_MPS,
            ),
            subject.SUPPORTED,
        )

    def test_partial_classification_requires_material_ratio_but_failed_absolute_gate(self) -> None:
        p0 = subject.P0_REFERENCE_RMSE_MPS
        self.assertEqual(
            subject.classify_source_consistency(p0, 1.0, p0 * 0.70, 0.21),
            subject.PARTIAL,
        )

    def test_failed_ratio_or_p0_provenance_is_both_limited(self) -> None:
        p0 = subject.P0_REFERENCE_RMSE_MPS
        self.assertEqual(
            subject.classify_source_consistency(p0, 1.0, p0 * 0.80, 0.05),
            subject.BOTH_LIMITED,
        )
        self.assertEqual(
            subject.classify_source_consistency(p0 + 0.01, 1.0, 0.01, 0.02),
            subject.BOTH_LIMITED,
        )

    def test_runtime_disagreement_pairs_only_common_origins(self) -> None:
        p0 = {
            1.0: subject.VectorCandidate(1.0, (1.0, 0.0, 0.0)),
            2.0: subject.VectorCandidate(2.0, (1.0, 0.0, 0.0)),
        }
        v0 = {
            2.0: subject.VectorCandidate(2.0, (0.0, 0.0, 0.0)),
            3.0: subject.VectorCandidate(3.0, (0.0, 0.0, 0.0)),
        }
        result = subject.runtime_source_disagreement(p0, v0)
        self.assertEqual(result["common_origin_count"], 1)
        self.assertAlmostEqual(result["horizontal_disagreement_mps"]["rmse"], 1.0)

    def test_non_ned_velocity_condition_is_distinct_from_position_eligibility(self) -> None:
        record = subject.RawVehicleOdometry(1, 1, (0.0, 0.0, 0.0), 2, (1.0, 0.0, 0.0), (0.1, 0.1, 0.1), 0, 100)
        self.assertTrue(subject._finite_vector(record.position))
        self.assertTrue(subject._finite_vector(record.velocity))
        self.assertNotEqual(record.velocity_frame, 1)

    def test_evaluator_and_cli_have_no_heldout_input(self) -> None:
        self.assertEqual(tuple(inspect.signature(subject.evaluate).parameters), ("episode_root",))
        source = inspect.getsource(subject.main)
        self.assertNotIn("held-out", source)
        self.assertNotIn("held_out", source)


if __name__ == "__main__":
    unittest.main()
