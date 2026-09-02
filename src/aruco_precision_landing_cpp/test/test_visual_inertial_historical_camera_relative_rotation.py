#!/usr/bin/env python3
from __future__ import annotations

import inspect
from pathlib import Path
import sys
import unittest
from unittest import mock

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_joint_visual_twist_error_source_oracle as oracle  # noqa: E402
import evaluate_joint_image_space_planar_board_pose_twist as joint  # noqa: E402
import evaluate_visual_inertial_historical_camera_relative_rotation as subject  # noqa: E402


def frame(
    time_s: float,
    camera_rotation: np.ndarray,
    visual_rotation: np.ndarray,
) -> joint.CornerFrame:
    camera_rotation = np.asarray(camera_rotation, dtype=np.float64).reshape(3, 3)
    visual_rotation = np.asarray(visual_rotation, dtype=np.float64).reshape(3, 3)
    return joint.CornerFrame(
        time_s,
        np.eye(3),
        np.zeros((5, 1)),
        np.array([1.0, 2.0, 3.0]),
        camera_rotation,
        np.zeros((8, 3)),
        np.arange(16, dtype=np.float64).reshape(8, 2),
        np.array([4.0, 5.0, 6.0]),
        camera_rotation @ visual_rotation,
    )


def synthetic_windows(
    deck_omega: np.ndarray,
    camera_relative_vectors: list[np.ndarray],
) -> tuple[subject.RuntimeWindow, subject.RuntimeWindow, list[np.ndarray]]:
    times = [0.00, 0.05, 0.10, 0.15]
    current_time = times[-1]
    current_camera = joint.so3_exp((0.2, -0.1, 0.15))
    current_visual = joint.so3_exp((-0.1, 0.05, 0.2))
    p0_frames = []
    g2_frames = []
    expected_relative = []
    for index, time_s in enumerate(times):
        if index == len(times) - 1:
            relative = np.eye(3)
        else:
            relative = joint.so3_exp(camera_relative_vectors[index])
        dt_s = current_time - time_s
        deck_relative = joint.so3_exp(np.asarray(deck_omega) * dt_s)
        visual = relative @ current_visual @ deck_relative.T
        p0_camera = current_camera @ joint.so3_exp((0.03 * dt_s, -0.02 * dt_s, 0.01 * dt_s))
        g2_camera = current_camera @ relative.T
        p0_frames.append(frame(time_s, p0_camera, visual))
        g2_frames.append(frame(time_s, g2_camera, visual))
        expected_relative.append(relative)
    p0_frames[-1] = frame(current_time, current_camera, current_visual)
    g2_frames[-1] = frame(current_time, current_camera, current_visual)
    return (
        subject.RuntimeWindow(current_time, tuple(p0_frames)),
        subject.RuntimeWindow(current_time, tuple(g2_frames)),
        expected_relative,
    )


class VisualInertialHistoricalCameraRelativeRotationTest(unittest.TestCase):
    def test_so3_log_exp_round_trip(self) -> None:
        vector = np.array([0.2, -0.15, 0.1])
        recovered = subject.so3_log(joint.so3_exp(vector))
        np.testing.assert_allclose(recovered, vector, atol=1e-12)

    def test_noncommuting_rotation_order_is_detected(self) -> None:
        first = joint.so3_exp((0.2, 0.0, 0.0))
        second = joint.so3_exp((0.0, 0.3, 0.0))
        self.assertGreater(np.linalg.norm(first @ second - second @ first), 1e-3)
        recovered = subject.so3_log(first @ second)
        np.testing.assert_allclose(joint.so3_exp(recovered), first @ second, atol=1e-12)

    def test_visual_rotation_is_independent_of_absolute_camera_attitude(self) -> None:
        visual = joint.so3_exp((0.1, -0.2, 0.05))
        first = frame(0.0, joint.so3_exp((0.2, 0.1, -0.1)), visual)
        second = frame(0.0, joint.so3_exp((-0.1, 0.3, 0.2)), visual)
        np.testing.assert_allclose(subject.recover_visual_board_rotation(first), visual, atol=1e-12)
        np.testing.assert_allclose(subject.recover_visual_board_rotation(second), visual, atol=1e-12)

    def test_static_deck_exact_recovery(self) -> None:
        p0, g2, expected = synthetic_windows(
            np.zeros(3),
            [
                np.array([0.01, -0.02, 0.03]),
                np.array([0.02, 0.01, -0.01]),
                np.array([-0.01, 0.03, 0.02]),
            ],
        )
        built, reason = subject.build_vi0_window(p0, g2)
        self.assertIsNone(reason)
        self.assertIsNotNone(built)
        np.testing.assert_allclose(np.asarray(built.omega_deck_radps), np.zeros(3), atol=1e-9)
        for rebuilt, relative in zip(built.window.frames[:-1], expected[:-1]):
            actual = rebuilt.rotation_ned_camera.T @ built.window.frames[-1].rotation_ned_camera
            np.testing.assert_allclose(actual, relative, atol=1e-9)

    def test_constant_deck_rate_exact_recovery_with_camera_rotation(self) -> None:
        deck_omega = np.array([0.15, -0.10, 0.20])
        p0, g2, expected = synthetic_windows(
            deck_omega,
            [
                np.array([0.03, -0.02, 0.01]),
                np.array([-0.02, 0.04, 0.03]),
                np.array([0.01, 0.02, -0.03]),
            ],
        )
        built, reason = subject.build_vi0_window(p0, g2)
        self.assertIsNone(reason)
        self.assertIsNotNone(built)
        np.testing.assert_allclose(np.asarray(built.omega_deck_radps), deck_omega, atol=1e-8)
        for rebuilt, relative in zip(built.window.frames[:-1], expected[:-1]):
            actual = rebuilt.rotation_ned_camera.T @ built.window.frames[-1].rotation_ned_camera
            np.testing.assert_allclose(actual, relative, atol=1e-8)

    def test_current_anchor_is_exact_and_nonattitude_inputs_are_preserved(self) -> None:
        p0, g2, _expected = synthetic_windows(
            np.array([0.1, 0.05, -0.08]),
            [np.array([0.02, 0.01, 0.0]), np.array([0.01, -0.03, 0.02]), np.array([0.0, 0.02, 0.01])],
        )
        built, reason = subject.build_vi0_window(p0, g2)
        self.assertIsNone(reason)
        self.assertIsNotNone(built)
        np.testing.assert_array_equal(
            built.window.frames[-1].rotation_ned_camera,
            p0.frames[-1].rotation_ned_camera,
        )
        for original, changed in zip(p0.frames, built.window.frames):
            np.testing.assert_array_equal(changed.camera_position_ned, original.camera_position_ned)
            np.testing.assert_array_equal(changed.image_points_px, original.image_points_px)
            original_position, original_rotation = oracle.camera_relative_init(original)
            changed_position, changed_rotation = oracle.camera_relative_init(changed)
            np.testing.assert_allclose(changed_position, original_position, atol=1e-12)
            np.testing.assert_allclose(changed_rotation, original_rotation, atol=1e-12)

    def test_improper_visual_rotation_is_rejected(self) -> None:
        p0, g2, _expected = synthetic_windows(
            np.zeros(3),
            [np.zeros(3), np.zeros(3), np.zeros(3)],
        )
        bad = p0.frames[0]
        bad_frame = joint.CornerFrame(
            bad.sample_time_s,
            bad.camera_matrix,
            bad.distortion,
            bad.camera_position_ned,
            bad.rotation_ned_camera,
            bad.object_points_deck,
            bad.image_points_px,
            bad.init_position_ned,
            np.diag([1.0, 1.0, -1.0]),
        )
        bad_window = subject.RuntimeWindow(p0.sample_time_s, (bad_frame, *p0.frames[1:]))
        built, reason = subject.build_vi0_window(bad_window, g2)
        self.assertIsNone(built)
        self.assertEqual(reason, "runtime_support")

    def test_insufficient_history_is_rejected(self) -> None:
        visual = np.eye(3)
        frames = (
            frame(0.10, np.eye(3), visual),
            frame(0.15, np.eye(3), visual),
        )
        window = subject.RuntimeWindow(0.15, frames)
        built, reason = subject.build_vi0_window(window, window)
        self.assertIsNone(built)
        self.assertEqual(reason, "runtime_support")

    def test_optimizer_failure_is_fail_closed(self) -> None:
        p0, g2, _expected = synthetic_windows(
            np.zeros(3),
            [np.zeros(3), np.zeros(3), np.zeros(3)],
        )
        with mock.patch.object(subject, "least_squares", side_effect=RuntimeError("boom")):
            built, reason = subject.build_vi0_window(p0, g2)
        self.assertIsNone(built)
        self.assertEqual(reason, "optimizer_failure")

    def test_source_gate_boundaries(self) -> None:
        gates = subject.source_gates(
            subject.SOURCE_COVERAGE_GATE,
            subject.QUERY_MAPPING_GATE,
            0,
            subject.ANCHOR_MISMATCH_GATE_RAD,
            0,
            subject.SOURCE_RMSE_RATIO_GATE,
            0.2,
            0.2,
            subject.SOURCE_RMSE_RATIO_GATE,
        )
        self.assertTrue(all(gates.values()))

    def test_query_mapping_gate_is_exact(self) -> None:
        gates = subject.source_gates(1.0, 0.999999, 0, 0.0, 0, 0.5, 0.1, 0.2, 0.5)
        self.assertFalse(gates["query_mapping_coverage"])

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, False, False, False), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True, True), subject.RUNTIME_SUPPORT_FAILED)
        self.assertEqual(subject.classify(True, True, False, True), subject.SOURCE_NOT_SUPPORTED)
        self.assertEqual(subject.classify(True, True, True, False), subject.SOURCE_SUPPORTED_CA_FAILED)
        self.assertEqual(subject.classify(True, True, True, True), subject.SUPPORTED)

    def test_runtime_family_generator_has_no_ground_truth_dependency(self) -> None:
        text = inspect.getsource(subject.runtime_families)
        self.assertNotIn("load_pose_oracles", text)
        self.assertNotIn("load_deck_truth", text)
        self.assertNotIn("GroundTruth", text)

    def test_runtime_failure_stops_before_ground_truth(self) -> None:
        empty = {"p0_windows": [], "g2_windows": [], "vi0_windows": []}
        with (
            mock.patch.object(subject, "runtime_families", return_value=empty),
            mock.patch.object(subject, "predecessor_provenance_pass", return_value=True),
            mock.patch.object(subject, "runtime_support_pass", return_value=False),
            mock.patch.object(subject, "load_pose_oracles") as gt_loader,
        ):
            result = subject.evaluate(Path("design"))
        self.assertEqual(result["conclusion"], subject.RUNTIME_SUPPORT_FAILED)
        gt_loader.assert_not_called()

    def test_source_failure_skips_ca_solver(self) -> None:
        families = {"p0_windows": [], "g2_windows": [], "vi0_windows": []}
        with (
            mock.patch.object(subject, "runtime_families", return_value=families),
            mock.patch.object(subject, "predecessor_provenance_pass", return_value=True),
            mock.patch.object(subject, "runtime_support_pass", return_value=True),
            mock.patch.object(subject, "load_pose_oracles", return_value=([], [])),
            mock.patch.object(subject, "load_static_config", return_value=([], 1.0, (0, 0, 0), (1, 0, 0, 0), "DICT")),
            mock.patch.object(subject, "score_relative_attitude_source", return_value={"passed": False}),
            mock.patch.object(subject, "solve_runtime_windows") as ca_solver,
        ):
            result = subject.evaluate(Path("design"))
        self.assertEqual(result["conclusion"], subject.SOURCE_NOT_SUPPORTED)
        self.assertFalse(result["ca_solver_accessed"])
        ca_solver.assert_not_called()

    def test_cli_has_no_heldout_or_rigid_reference(self) -> None:
        text = (SCRIPTS / "evaluate_visual_inertial_historical_camera_relative_rotation.py").read_text(
            encoding="utf-8"
        )
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
