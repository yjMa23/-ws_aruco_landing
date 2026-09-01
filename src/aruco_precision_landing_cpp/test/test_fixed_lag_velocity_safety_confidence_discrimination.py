#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))

from diagnose_fixed_lag_velocity_safety_confidence_discrimination import (  # noqa: E402
    FALSE_REJECT,
    HAZARD,
    OTHER,
    SAFE_AGREEMENT,
    classify_cohort,
    feature_values,
    rank_auc,
    separation_auc,
    validate_paths,
)


class VelocitySafetyConfidenceDiscriminationTest(unittest.TestCase):
    def test_cohort_labels_keep_hazard_and_false_reject_distinct(self) -> None:
        self.assertEqual(classify_cohort(0.10, 0.20, 0.10, 0.10, 0.12, 0), HAZARD)
        self.assertEqual(classify_cohort(0.10, 0.10, 0.10, 0.10, 0.20, 0), FALSE_REJECT)
        self.assertEqual(classify_cohort(0.10, 0.10, 0.10, 0.10, 0.12, 0), SAFE_AGREEMENT)
        self.assertEqual(classify_cohort(0.20, 0.20, 0.10, 0.10, 0.20, 0), OTHER)

    def test_non_target_reject_excludes_sample(self) -> None:
        self.assertEqual(classify_cohort(0.10, 0.20, 0.10, 0.10, 0.20, 1), OTHER)

    def test_feature_values_use_only_production_reconstruction_history(self) -> None:
        values = feature_values(0.1, 0.0, 0.0, 0.1, 0.2, 0.0, -0.1, 0.0, 0.02)
        self.assertAlmostEqual(values["correction_norm_mps"], 0.1)
        self.assertAlmostEqual(values["recent_history_norm_mps"], 0.2)
        self.assertAlmostEqual(values["old_history_norm_mps"], 0.1)
        self.assertAlmostEqual(values["latest_event_age_s"], 0.02)
        self.assertIsNotNone(values["direction_disagreement"])

    def test_rank_auc_respects_positive_orientation_and_ties(self) -> None:
        self.assertAlmostEqual(rank_auc([3.0, 4.0], [1.0, 2.0]), 1.0)
        self.assertAlmostEqual(rank_auc([1.0, 2.0], [3.0, 4.0]), 0.0)
        self.assertAlmostEqual(rank_auc([1.0], [1.0]), 0.5)

    def test_separation_auc_is_orientation_free(self) -> None:
        auc, sep = separation_auc([1.0, 2.0], [3.0, 4.0])
        self.assertAlmostEqual(auc, 0.0)
        self.assertAlmostEqual(sep, 1.0)

    def test_validate_paths_accepts_only_frozen_initial_or_expanded_sets(self) -> None:
        initial = [
            Path("x/combined_s1/bag"),
            Path("x/rigid_body_motion_s1/bag"),
            Path("x/rigid_body_motion_s1_baseline/bag"),
        ]
        episodes, minimum_episode_count, minimum_loeo_folds, mode = validate_paths(initial)
        self.assertEqual(mode, "initial")
        self.assertEqual(len(episodes), 3)
        self.assertEqual(minimum_episode_count, 2)
        self.assertEqual(minimum_loeo_folds, 2)

        expanded = initial + [
            Path("x/combined_s2/bag"),
            Path("x/rigid_body_motion_s2/bag"),
        ]
        episodes, minimum_episode_count, minimum_loeo_folds, mode = validate_paths(expanded)
        self.assertEqual(mode, "expanded")
        self.assertEqual(len(episodes), 5)
        self.assertEqual(minimum_episode_count, 3)
        self.assertEqual(minimum_loeo_folds, 4)

        with self.assertRaises(ValueError):
            validate_paths(
                [
                    Path("x/combined_s3/bag"),
                    Path("x/rigid_body_motion_s1/bag"),
                    Path("x/rigid_body_motion_s1_baseline/bag"),
                ]
            )
        with self.assertRaises(ValueError):
            validate_paths([initial[0], initial[0], initial[2]])


if __name__ == "__main__":
    unittest.main()
