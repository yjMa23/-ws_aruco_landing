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

import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402
import evaluate_vehicle_attitude_historical_relative_attitude_ca as subject  # noqa: E402
from evaluate_raw_image_multiframe_planar_board_twist import quaternion_to_rotation_matrix  # noqa: E402


def attitude_sample(time_s: float, quat=(1.0, 0.0, 0.0, 0.0), reset: int = 1):
    return subject.MappedVehicleAttitudeSample(time_s, int(round(time_s * 1e6)) + 100, quat, reset)


def dummy_frame(time_s: float, rotation: np.ndarray | None = None) -> joint.CornerFrame:
    rotation = np.eye(3) if rotation is None else rotation
    return joint.CornerFrame(
        time_s,
        np.eye(3),
        np.zeros((5, 1)),
        np.array([1.0, 2.0, 3.0]),
        rotation,
        np.zeros((8, 3)),
        np.arange(16, dtype=np.float64).reshape(8, 2),
        np.array([4.0, 5.0, 6.0]),
        joint.so3_exp((0.1, -0.2, 0.3)),
    )


class VehicleAttitudeHistoricalRelativeAttitudeCATest(unittest.TestCase):
    def test_runtime_generation_has_no_ground_truth_dependency(self) -> None:
        text = inspect.getsource(subject.runtime_families)
        self.assertNotIn("load_pose_oracles", text)
        self.assertNotIn("GroundTruth", text)

    def test_causal_mapping_exact_match(self) -> None:
        pairs = [subject.TimingPair(100, 1.0), subject.TimingPair(200, 1.0001)]
        self.assertAlmostEqual(subject.map_px4_sample_time_causally(200, pairs), 1.0001)

    def test_causal_mapping_uses_latest_prior_not_future(self) -> None:
        pairs = [subject.TimingPair(100, 10.0), subject.TimingPair(300, 30.0)]
        mapped = subject.map_px4_sample_time_causally(200, pairs)
        self.assertAlmostEqual(mapped, 10.0001)

    def test_causal_mapping_before_support_fails(self) -> None:
        self.assertIsNone(subject.map_px4_sample_time_causally(99, [subject.TimingPair(100, 1.0)]))

    def test_causal_mapping_microsecond_delta(self) -> None:
        mapped = subject.map_px4_sample_time_causally(1_000_250, [subject.TimingPair(1_000_000, 7.5)])
        self.assertAlmostEqual(mapped, 7.50025, places=12)

    def test_exact_attitude_interpolation(self) -> None:
        q = (0.9238795325, 0.0, 0.0, 0.3826834324)
        result = subject.interpolate_vehicle_attitude([attitude_sample(1.0, q)], 1.0)
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result[0], quaternion_to_rotation_matrix(q), atol=1e-12)

    def test_midpoint_interpolation_single_axis(self) -> None:
        q0 = (1.0, 0.0, 0.0, 0.0)
        q1 = (0.0, 0.0, 0.0, 1.0)
        result = subject.interpolate_vehicle_attitude(
            [attitude_sample(0.0, q0), attitude_sample(1.0, q1)], 0.5
        )
        self.assertIsNotNone(result)
        expected = joint.so3_exp((0.0, 0.0, np.pi / 2.0))
        np.testing.assert_allclose(result[0], expected, atol=1e-10)

    def test_noncommuting_slerp_is_geodesic_midpoint(self) -> None:
        q0 = (0.9659258263, 0.2588190451, 0.0, 0.0)
        q1 = (0.9659258263, 0.0, 0.2588190451, 0.0)
        samples = [attitude_sample(0.0, q0), attitude_sample(1.0, q1)]
        mid = subject.interpolate_vehicle_attitude(samples, 0.5)[0]
        r0 = quaternion_to_rotation_matrix(q0)
        r1 = quaternion_to_rotation_matrix(q1)
        self.assertAlmostEqual(
            subject.rotation_geodesic(r0, mid),
            subject.rotation_geodesic(mid, r1),
            places=10,
        )

    def test_interpolation_outside_support_fails(self) -> None:
        samples = [attitude_sample(0.0), attitude_sample(1.0)]
        self.assertIsNone(subject.interpolate_vehicle_attitude(samples, -0.1))
        self.assertIsNone(subject.interpolate_vehicle_attitude(samples, 1.1))

    def test_reset_crossing_interpolation_fails(self) -> None:
        samples = [attitude_sample(0.0, reset=1), attitude_sample(1.0, reset=2)]
        self.assertIsNone(subject.interpolate_vehicle_attitude(samples, 0.5))

    def test_conflicting_duplicate_sample_fails(self) -> None:
        with self.assertRaises(ValueError):
            subject.deduplicate_attitude_samples(
                [
                    attitude_sample(1.0, (1.0, 0.0, 0.0, 0.0)),
                    attitude_sample(1.0, (0.0, 1.0, 0.0, 0.0)),
                ]
            )

    def test_v1_preserves_current_anchor_and_vehicle_relative_history(self) -> None:
        p0 = subject.RuntimeWindow(
            1.0,
            (
                dummy_frame(0.8, joint.so3_exp((0.1, 0.0, 0.0))),
                dummy_frame(1.0, joint.so3_exp((0.2, 0.1, 0.0))),
            ),
        )
        q0 = (0.9659258263, 0.0, 0.2588190451, 0.0)
        q1 = (0.9238795325, 0.0, 0.0, 0.3826834324)
        samples = [attitude_sample(0.8, q0), attitude_sample(1.0, q1)]
        rebuilt, reason = subject.build_v1_window(p0, samples, np.eye(3))
        self.assertIsNone(reason)
        self.assertIsNotNone(rebuilt)
        np.testing.assert_allclose(rebuilt.frames[-1].rotation_ned_camera, p0.frames[-1].rotation_ned_camera, atol=1e-12)
        actual_relative = rebuilt.frames[0].rotation_ned_camera.T @ rebuilt.frames[-1].rotation_ned_camera
        vehicle_relative = quaternion_to_rotation_matrix(q0).T @ quaternion_to_rotation_matrix(q1)
        np.testing.assert_allclose(actual_relative, vehicle_relative, atol=1e-10)

    def test_v1_preserves_nonattitude_channels_and_relative_seed(self) -> None:
        p0 = subject.RuntimeWindow(1.0, (dummy_frame(0.8), dummy_frame(1.0)))
        samples = [attitude_sample(0.8), attitude_sample(1.0)]
        rebuilt, reason = subject.build_v1_window(p0, samples, np.eye(3))
        self.assertIsNone(reason)
        for original, changed in zip(p0.frames, rebuilt.frames):
            np.testing.assert_array_equal(original.camera_position_ned, changed.camera_position_ned)
            np.testing.assert_array_equal(original.image_points_px, changed.image_points_px)
            original_position, original_rotation = subject.camera_relative_init(original)
            changed_position, changed_rotation = subject.camera_relative_init(changed)
            np.testing.assert_allclose(original_position, changed_position, atol=1e-12)
            np.testing.assert_allclose(original_rotation, changed_rotation, atol=1e-12)

    def test_source_gate_exact_boundaries(self) -> None:
        gates = subject.source_gates(
            subject.SOURCE_COVERAGE_GATE,
            0,
            1.0,
            1.0,
            0,
            subject.ANCHOR_MISMATCH_GATE_RAD,
            0,
            subject.SOURCE_RMSE_RATIO_GATE,
            0.1,
            0.1,
            subject.SOURCE_RMSE_RATIO_GATE,
        )
        self.assertTrue(all(gates.values()), gates)

    def test_source_gate_rejects_below_coverage(self) -> None:
        gates = subject.source_gates(0.98, 0, 1.0, 1.0, 0, 0.0, 0, 0.5, 0.05, 0.1, 0.5)
        self.assertFalse(gates["runtime_coverage"])

    def test_source_gate_rejects_worse_pooled_ratio(self) -> None:
        gates = subject.source_gates(1.0, 0, 1.0, 1.0, 0, 0.0, 0, 0.751, 0.05, 0.1, 0.5)
        self.assertFalse(gates["pooled_rmse_ratio"])

    def test_source_gate_rejects_worse_oldest_ratio(self) -> None:
        gates = subject.source_gates(1.0, 0, 1.0, 1.0, 0, 0.0, 0, 0.5, 0.05, 0.1, 0.751)
        self.assertFalse(gates["oldest_rmse_ratio"])

    def test_classification_truth_table(self) -> None:
        self.assertEqual(subject.classify(False, True, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True), subject.SOURCE_NOT_SUPPORTED)
        self.assertEqual(subject.classify(True, True, False), subject.SOURCE_SUPPORTED_CA_FAILED)
        self.assertEqual(subject.classify(True, True, True), subject.SUPPORTED)

    def test_source_failure_stops_before_ca_by_classification(self) -> None:
        self.assertEqual(subject.classify(True, False, False), subject.SOURCE_NOT_SUPPORTED)

    def test_sensor_combined_not_used_by_runtime_candidate(self) -> None:
        text = inspect.getsource(subject.runtime_families) + inspect.getsource(subject.build_v1_window)
        self.assertNotIn("sensor_combined", text.lower())

    def test_cli_has_no_heldout_or_rigid_reference(self) -> None:
        text = (SCRIPTS / "evaluate_vehicle_attitude_historical_relative_attitude_ca.py").read_text(encoding="utf-8")
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
