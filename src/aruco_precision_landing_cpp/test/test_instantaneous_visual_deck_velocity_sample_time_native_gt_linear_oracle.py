#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_instantaneous_visual_deck_velocity_sample_time_native_gt_linear_oracle as subject  # noqa: E402
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant  # noqa: E402


class InstantaneousVisualDeckVelocitySampleTimeNativeGtLinearOracleTest(unittest.TestCase):
    def test_gt_query_time_is_selected_motion_sample_time(self) -> None:
        motion = instant.MotionSample(
            sample_time_s=1.234,
            effective_release_ns=1,
            rotation_ned_body=subject.np.eye(3),
            velocity_ned_mps=(0.0, 0.0, 0.0),
            angular_velocity_body_frd_radps=(0.0, 0.0, 0.0),
            pose_frame=1,
            velocity_frame=1,
            reset_counter=0,
            quality=100,
        )
        self.assertEqual(subject.gt_query_time_s(motion, image_time_s=1.25), 1.234)

    def test_mixed_time_penalty_gate_boundaries_pass(self) -> None:
        candidate = subject.CURRENT_IMAGE_GTL0_RMSE_MPS * subject.MIXED_TIME_RATIO_GATE
        self.assertTrue(subject.mixed_time_penalty_pass(candidate))
        self.assertFalse(
            subject.mixed_time_penalty_pass(
                subject.CURRENT_IMAGE_GTL0_RMSE_MPS - subject.MIXED_TIME_DECREASE_GATE_MPS + 1.0e-6
            )
        )

    def test_classification_precedence(self) -> None:
        self.assertEqual(
            subject.classify(False, True, True, True, True),
            subject.PROVENANCE_MISMATCH,
        )
        self.assertEqual(
            subject.classify(True, False, True, True, True),
            subject.SOURCE_INSUFFICIENT,
        )
        self.assertEqual(
            subject.classify(True, True, True, True, False),
            subject.HEADROOM_SUPPORTED,
        )
        self.assertEqual(
            subject.classify(True, True, False, False, True),
            subject.MIXED_TIME_PENALTY_ONLY,
        )
        self.assertEqual(
            subject.classify(True, True, False, False, False),
            subject.COHERENCE_NOT_MATERIAL,
        )


if __name__ == "__main__":
    unittest.main()
