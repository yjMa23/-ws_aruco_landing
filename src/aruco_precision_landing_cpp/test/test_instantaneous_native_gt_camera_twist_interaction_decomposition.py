#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition as subject  # noqa: E402
import audit_causal_current_camera_linear_velocity_sources as audit  # noqa: E402
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant  # noqa: E402


class InstantaneousNativeGtCameraTwistInteractionDecompositionTest(unittest.TestCase):
    def gt_sample(
        self,
        time_s: float,
        orientation=(1.0, 0.0, 0.0, 0.0),
        body_velocity=(1.0, 2.0, 3.0),
        angular=(0.0, 0.0, 1.0),
    ) -> audit.GtSample:
        return audit.GtSample(
            time_s,
            (0.0, 0.0, 0.0),
            orientation,
            body_velocity,
            body_velocity,
            angular,
        )

    def test_strict_interpolation_rejects_bracket_over_25_ms(self) -> None:
        samples = [self.gt_sample(0.98), self.gt_sample(1.02)]
        self.assertIsNone(subject.interpolate_native_gt_sample_strict(samples, 1.0))

    def test_strict_interpolation_slerps_orientation_and_twist(self) -> None:
        s = 2.0 ** -0.5
        samples = [
            self.gt_sample(0.99, (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            self.gt_sample(1.01, (s, 0.0, 0.0, s), (2.0, 4.0, 0.0), (0.0, 0.0, 2.0)),
        ]
        result = subject.interpolate_native_gt_sample_strict(samples, 1.0)
        self.assertIsNotNone(result)
        sample, span = result
        np.testing.assert_allclose(sample.body_velocity_ned_mps, (1.0, 2.0, 0.0), atol=1.0e-12)
        np.testing.assert_allclose(sample.angular_velocity_body_frd_radps, (0.0, 0.0, 1.0), atol=1.0e-12)
        self.assertAlmostEqual(sum(value * value for value in sample.orientation_ned_frd_wxyz), 1.0, places=12)
        self.assertAlmostEqual(span, 0.02)

    def test_branch_camera_twists_preserve_declared_channels(self) -> None:
        motion = instant.MotionSample(
            sample_time_s=1.0,
            effective_release_ns=1,
            rotation_ned_body=np.eye(3),
            velocity_ned_mps=(10.0, 20.0, 30.0),
            angular_velocity_body_frd_radps=(0.0, 0.0, 2.0),
            pose_frame=1,
            velocity_frame=1,
            reset_counter=0,
            quality=100,
        )
        rotation_body_camera = np.eye(3)
        runtime_twist = instant.camera_twist_from_motion(
            motion, camera_translation_frd_m=(0.5, 0.0, 0.0), rotation_body_camera=rotation_body_camera
        )
        gt = self.gt_sample(1.0, body_velocity=(1.0, 2.0, 3.0), angular=(0.0, 0.0, 4.0))
        branches = subject.build_camera_twist_branches(
            motion,
            runtime_twist,
            gt,
            camera_translation_frd_m=(0.5, 0.0, 0.0),
            rotation_body_camera=rotation_body_camera,
        )

        np.testing.assert_allclose(branches["L0"].angular_velocity_camera_radps, runtime_twist.angular_velocity_camera_radps)
        np.testing.assert_allclose(branches["L0"].rotation_ned_camera, runtime_twist.rotation_ned_camera)
        np.testing.assert_allclose(branches["L0"].camera_velocity_ned_mps, (1.0, 3.0, 3.0))

        np.testing.assert_allclose(branches["A0"].camera_velocity_ned_mps, runtime_twist.camera_velocity_ned_mps)
        np.testing.assert_allclose(branches["A0"].angular_velocity_camera_radps, (0.0, 0.0, 4.0))
        np.testing.assert_allclose(branches["A0"].rotation_ned_camera, runtime_twist.rotation_ned_camera)

        np.testing.assert_allclose(branches["LA0"].camera_velocity_ned_mps, (1.0, 4.0, 3.0))
        np.testing.assert_allclose(branches["LA0"].angular_velocity_camera_radps, (0.0, 0.0, 4.0))
        np.testing.assert_allclose(branches["LA0"].rotation_ned_camera, runtime_twist.rotation_ned_camera)

        np.testing.assert_allclose(branches["C0"].camera_velocity_ned_mps, (1.0, 4.0, 3.0))
        np.testing.assert_allclose(branches["C0"].angular_velocity_camera_radps, (0.0, 0.0, 4.0))
        np.testing.assert_allclose(branches["C0"].rotation_ned_camera, np.eye(3))

    def test_classification_precedence(self) -> None:
        self.assertEqual(subject.classify(False, True, {}), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, False, {}), subject.SOURCE_INSUFFICIENT)
        self.assertEqual(
            subject.classify(True, True, {"L0": True, "A0": False, "LA0": False, "C0": False}),
            subject.LINEAR_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, {"L0": False, "A0": True, "LA0": False, "C0": False}),
            subject.ANGULAR_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, {"L0": True, "A0": True, "LA0": True, "C0": True}),
            subject.MULTIPLE_SINGLE_CHANNELS,
        )
        self.assertEqual(
            subject.classify(True, True, {"L0": False, "A0": False, "LA0": True, "C0": True}),
            subject.LINEAR_ANGULAR_INTERACTION,
        )
        self.assertEqual(
            subject.classify(True, True, {"L0": False, "A0": False, "LA0": False, "C0": True}),
            subject.ATTITUDE_INTERACTION,
        )
        self.assertEqual(
            subject.classify(True, True, {"L0": False, "A0": False, "LA0": False, "C0": False}),
            subject.CAMERA_TWIST_NOT_SUFFICIENT,
        )


if __name__ == "__main__":
    unittest.main()
