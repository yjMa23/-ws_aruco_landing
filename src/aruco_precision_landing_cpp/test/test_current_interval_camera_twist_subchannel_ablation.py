#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_current_interval_camera_twist_subchannel_ablation as subject  # noqa: E402


class CurrentIntervalCameraTwistSubchannelAblationTest(unittest.TestCase):
    def test_clone_candidate_preserves_velocity_metadata(self) -> None:
        candidate = subject.baseline.VelocityCandidate(
            1.0,
            1.1,
            (0.1, 0.2, 0.3),
            (0.01, 0.02, 0.03),
            8,
            2,
            6,
            3.5,
            (0.1, 0.2),
            (0.3, 0.4),
        )
        clone = subject._clone_candidate(candidate, 0.95)
        self.assertEqual(clone.measurement_time_s, 0.95)
        self.assertEqual(clone.release_time_s, 1.1)
        self.assertEqual(clone.accepted_track_count, 8)
        self.assertEqual(clone.accepted_marker_count, 2)
        self.assertEqual(clone.velocity_ned_mps, candidate.velocity_ned_mps)

    def test_material_degradation_requires_ratio_and_absolute_increase(self) -> None:
        self.assertTrue(subject.material_degradation(0.15, 0.10))
        self.assertFalse(subject.material_degradation(0.124, 0.10))
        self.assertFalse(subject.material_degradation(0.03, 0.02))

    def test_provenance_failure_has_priority(self) -> None:
        self.assertEqual(
            subject.classify(False, True, False, False, False, True),
            subject.PROVENANCE_MISMATCH,
        )

    def test_full_degradation_must_be_reproduced(self) -> None:
        self.assertEqual(
            subject.classify(True, False, False, False, False, False),
            subject.FULL_NOT_REPRODUCED,
        )

    def test_single_angular_factor_is_dominant(self) -> None:
        self.assertEqual(
            subject.classify(True, True, False, False, False, True),
            subject.ANGULAR_DOMINANT,
        )

    def test_single_anchor_factor_is_dominant(self) -> None:
        self.assertEqual(
            subject.classify(True, True, False, True, False, False),
            subject.ANCHOR_DOMINANT,
        )

    def test_multiple_factors_classify_multichannel(self) -> None:
        self.assertEqual(
            subject.classify(True, True, False, True, False, True),
            subject.MULTICHANNEL,
        )

    def test_no_single_factor_with_full_degradation_is_interaction(self) -> None:
        self.assertEqual(
            subject.classify(True, True, False, False, False, False),
            subject.INTERACTION_DOMINANT,
        )


if __name__ == "__main__":
    unittest.main()
