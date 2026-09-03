#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest
from unittest import mock

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_instantaneous_physical_camera_visual_interaction_decomposition as subject  # noqa: E402
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant  # noqa: E402
from evaluate_tracked_board_optical_flow_deck_velocity import TrackObservation  # noqa: E402
from evaluate_raw_image_multiframe_planar_board_twist import BoardCalibration  # noqa: E402
from diagnose_joint_visual_twist_error_source_oracle import GroundTruthPose  # noqa: E402


class InstantaneousPhysicalCameraVisualInteractionDecompositionTest(unittest.TestCase):
    def test_visual_branch_inputs_change_only_declared_channels(self) -> None:
        measured_previous = (np.array([1.0, 0.0]),)
        measured_current = (np.array([2.0, 0.0]),)
        physical_previous = (np.array([3.0, 0.0]),)
        physical_current = (np.array([4.0, 0.0]),)
        runtime_points = (np.array([1.0, 2.0, 3.0]),)
        physical_points = (np.array([4.0, 5.0, 6.0]),)
        runtime_origin = np.array([0.0, 0.0, 1.0])
        physical_origin = np.array([0.0, 0.0, 2.0])
        values = subject.build_visual_branch_inputs(
            measured_previous,
            measured_current,
            physical_previous,
            physical_current,
            runtime_points,
            runtime_origin,
            physical_points,
            physical_origin,
        )
        self.assertIs(values["C0"].previous_normalized, measured_previous)
        self.assertIs(values["C0"].current_points_camera, runtime_points)
        self.assertIs(values["F0"].previous_normalized, physical_previous)
        self.assertIs(values["F0"].current_points_camera, runtime_points)
        self.assertIs(values["G0"].previous_normalized, measured_previous)
        self.assertIs(values["G0"].current_points_camera, physical_points)
        self.assertIs(values["FG0"].previous_normalized, physical_previous)
        self.assertIs(values["FG0"].current_points_camera, physical_points)

    def test_physical_current_geometry_uses_gt_deck_and_camera(self) -> None:
        calibration = BoardCalibration(1, 0.2, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        track = TrackObservation(1, 0, (0.0, 0.0), (0.0, 0.0), 0.0)
        deck = GroundTruthPose(1.0, (0.0, 0.0, 2.0), (1.0, 0.0, 0.0, 0.0))
        points, origin = subject.physical_current_geometry(
            (track,), (calibration,), deck, np.zeros(3), np.eye(3)
        )
        self.assertEqual(len(points), 1)
        np.testing.assert_allclose(origin, (0.0, 0.0, 2.0))
        self.assertTrue(np.all(np.isfinite(points[0])))

    def test_custom_geometry_branch_passes_supplied_geometry_to_solver(self) -> None:
        points = (np.array([9.0, 8.0, 7.0]),)
        origin = np.array([6.0, 5.0, 4.0])
        with mock.patch.object(subject.instant, "build_instantaneous_twist_system", return_value=None) as builder:
            result = subject.custom_geometry_branch_candidate(
                measurement_time_s=1.0,
                current_points_camera=points,
                board_origin_camera=origin,
                previous_normalized=(np.array([0.0, 0.0]),),
                current_normalized=(np.array([0.1, 0.0]),),
                dt_s=0.02,
                camera_twist=instant.CameraTwist(np.eye(3), np.zeros(3), np.zeros(3)),
            )
        self.assertIsNone(result)
        self.assertIs(builder.call_args.args[0], points)
        np.testing.assert_allclose(builder.call_args.args[1], origin)

    def test_classification_fg0_positive_control_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, True, {}), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, True, {}), subject.SOURCE_INSUFFICIENT)
        self.assertEqual(subject.classify(True, True, False, {"F0": True}), subject.MODEL_INCONSISTENT)
        self.assertEqual(
            subject.classify(True, True, True, {"F0": True, "G0": False, "FG0": True}),
            subject.FLOW_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, True, {"F0": False, "G0": True, "FG0": True}),
            subject.GEOMETRY_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, True, {"F0": True, "G0": True, "FG0": True}),
            subject.BOTH_RECOVER,
        )
        self.assertEqual(
            subject.classify(True, True, True, {"F0": False, "G0": False, "FG0": True}),
            subject.FLOW_GEOMETRY_INTERACTION,
        )
        self.assertEqual(
            subject.classify(True, True, True, {"F0": False, "G0": False, "FG0": False}),
            subject.SUBSTITUTION_NOT_MATERIAL,
        )


if __name__ == "__main__":
    unittest.main()
