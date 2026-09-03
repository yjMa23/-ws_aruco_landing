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

import diagnose_instantaneous_visual_flow_detector_vs_klt_differential_flow as subject  # noqa: E402
from evaluate_tracked_board_optical_flow_deck_velocity import TrackObservation, TrackSeed  # noqa: E402


class InstantaneousVisualFlowDetectorVsKltDifferentialFlowTest(unittest.TestCase):
    def test_identity_matching_is_exact(self) -> None:
        tracks = (
            TrackObservation(10, 2, (1.0, 2.0), (1.5, 2.5), 0.01),
            TrackObservation(11, 0, (3.0, 4.0), (3.5, 4.5), 0.02),
        )
        seeds = (
            TrackSeed(11, 0, (30.0, 40.0)),
            TrackSeed(10, 2, (10.0, 20.0)),
            TrackSeed(12, 1, (50.0, 60.0)),
        )
        result = subject.match_current_detector_seeds(tracks, seeds)
        self.assertEqual(result.duplicate_identity_count, 0)
        self.assertEqual(result.missing_identity_count, 0)
        self.assertEqual([item.track.marker_id for item in result.matches], [10, 11])
        self.assertEqual([item.current_detector_pixel_px for item in result.matches], [(10.0, 20.0), (30.0, 40.0)])

    def test_duplicate_identity_is_rejected(self) -> None:
        tracks = (TrackObservation(10, 2, (1.0, 2.0), (1.5, 2.5), 0.01),)
        seeds = (
            TrackSeed(10, 2, (10.0, 20.0)),
            TrackSeed(10, 2, (11.0, 21.0)),
        )
        result = subject.match_current_detector_seeds(tracks, seeds)
        self.assertEqual(result.duplicate_identity_count, 1)
        self.assertEqual(len(result.matches), 0)

    def test_detector_branch_endpoint_selection(self) -> None:
        previous = (np.array([0.10, -0.20]),)
        klt_current = (np.array([0.14, -0.17]),)
        detector_current = (np.array([0.13, -0.18]),)
        physical_previous = (np.array([0.08, -0.23]),)
        physical_current = (np.array([0.11, -0.19]),)
        branches = subject.build_detector_branches(
            previous,
            klt_current,
            detector_current,
            physical_previous,
            physical_current,
        )
        self.assertIs(branches["C0"].previous_normalized, previous)
        self.assertIs(branches["C0"].current_normalized, klt_current)
        self.assertIs(branches["D0"].previous_normalized, previous)
        self.assertIs(branches["D0"].current_normalized, detector_current)
        self.assertIs(branches["F0"].previous_normalized, physical_previous)
        self.assertIs(branches["F0"].current_normalized, physical_current)

    def test_differential_material_gate(self) -> None:
        self.assertTrue(subject.differential_material_pass(0.30, 0.50))
        self.assertFalse(subject.differential_material_pass(0.41, 0.50))
        self.assertFalse(subject.differential_material_pass(0.35, 0.40))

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
            subject.classify(True, True, False, True, True),
            subject.POSITIVE_CONTROL_FAILED,
        )
        self.assertEqual(
            subject.classify(True, True, True, True, True),
            subject.KLT_PROPAGATION_DOMINANT,
        )
        self.assertEqual(
            subject.classify(True, True, True, False, True),
            subject.DETECTOR_DIFFERENTIAL_NOT_MATERIAL,
        )
        self.assertEqual(
            subject.classify(True, True, True, True, False),
            subject.DETECTOR_DIFFERENTIAL_NOT_MATERIAL,
        )


if __name__ == "__main__":
    unittest.main()
