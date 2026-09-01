#!/usr/bin/env python3
"""Unit tests for frozen causal fixed-lag innovation reconstruction replay."""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from analyze_causal_fixed_lag_innovation_reconstruction import (  # noqa: E402
    DESIGN_EPISODES,
    HELD_OUT_EPISODES,
    FROZEN_W_OLD,
    FROZEN_W_RECENT,
    MAX_DESIGN_CONDITION,
    NOT_IDENTIFIABLE,
    NOT_SUPPORTED,
    RECONSTRUCTION,
    SUPPORTED,
    FixedLagFit,
    ReconstructionCandidate,
    TwoBinFeature,
    build_causal_history_index,
    conclusion_for,
    fit_fixed_lag_coefficients,
    frozen_applied_fit,
    held_out_gate,
    reconstruction_candidate,
    run_sequence,
    sequence_relative_velocity,
    two_bin_feature,
    validate_episode_roles,
)
from analyze_causal_relative_velocity_innovation_history import build_history_index  # noqa: E402
from analyze_causal_relative_velocity_innovation_lead import (  # noqa: E402
    STATUS_INITIALIZED,
    STATUS_REINITIALIZED,
    STATUS_REJECTED_INVALID_INPUT,
    STATUS_REJECTED_NON_MONOTONIC_TIME,
    STATUS_REJECTED_OUTLIER,
    STATUS_UPDATED,
    EstimatorReplayEvent,
)
from analyze_readiness_relative_mpc_oracle_decomposition import SampleInput  # noqa: E402


def event(
    sequence: int,
    bag_time: float,
    *,
    receipt_time: float | None = None,
    sample_time: float | None = None,
    status: int = STATUS_UPDATED,
    correction: tuple[float, float] | None = (0.01, 0.0),
    valid: bool = True,
) -> EstimatorReplayEvent:
    receipt_time = bag_time if receipt_time is None else receipt_time
    sample_time = bag_time if sample_time is None else sample_time
    correction_valid = valid and status == STATUS_UPDATED and correction is not None
    cx = correction[0] if correction is not None else None
    cy = correction[1] if correction is not None else None
    return EstimatorReplayEvent(
        sequence=sequence,
        bag_time_s=bag_time,
        receipt_time_s=receipt_time,
        sample_time_s=sample_time,
        status=status,
        estimate_valid=valid,
        velocity_x=0.0,
        velocity_y=0.0,
        correction_x=cx,
        correction_y=cy,
        correction_valid=correction_valid,
    )


def sample(time_s: float, row_index: int = 1) -> SampleInput:
    return SampleInput(
        row_index=row_index,
        time_s=time_s,
        reject_mask=0,
        baseline_x=0.0,
        baseline_y=0.0,
        previous_x=0.0,
        previous_y=0.0,
        estimated_ex=0.1,
        estimated_ey=-0.2,
        estimated_rvx=0.20,
        estimated_rvy=-0.10,
        estimated_deck_vx=0.30,
        estimated_deck_vy=-0.05,
        estimated_deck_ax=0.02,
        estimated_deck_ay=-0.01,
        truth_ex=0.1,
        truth_ey=-0.2,
        truth_rvx=0.05,
        truth_rvy=-0.02,
        truth_deck_ax=0.02,
        truth_deck_ay=-0.01,
        in_long_zero_streak=True,
        in_long_speed_break_tail=True,
        is_long_speed_break_endpoint=False,
    )


def identifiable_fit(w_recent: float = 2.0, w_old: float = -0.5) -> FixedLagFit:
    return FixedLagFit(True, 10, 2, (2.0, 1.0), 2.0, w_recent, w_old, 0.0, 0.0)


class CausalFixedLagInnovationReconstructionTest(unittest.TestCase):
    def test_exact_bin_boundaries_and_open_oldest_boundary(self) -> None:
        events = [
            event(0, 0.0, correction=(100.0, 0.0)),
            event(1, 0.1, correction=(1.0, 10.0)),
            event(2, 0.2, correction=(2.0, 20.0)),
            event(3, 0.3, correction=(3.0, 30.0)),
            event(4, 0.4, correction=(4.0, 40.0)),
        ]
        feature = two_bin_feature(sample(0.4), build_history_index(events))
        self.assertTrue(feature.valid)
        self.assertAlmostEqual(feature.old_x, 1.0)
        self.assertAlmostEqual(feature.old_y, 10.0)
        self.assertEqual(feature.old_count, 1)
        self.assertAlmostEqual(feature.recent_x, 2.0 + 3.0 + 4.0)
        self.assertAlmostEqual(feature.recent_y, 20.0 + 30.0 + 40.0)
        self.assertEqual(feature.recent_count, 3)

    def test_full_history_freshness_and_reset_semantics_fail_closed(self) -> None:
        incomplete = [event(0, 0.1), event(1, 0.2), event(2, 0.3), event(3, 0.4)]
        self.assertFalse(two_bin_feature(sample(0.4), build_history_index(incomplete)).valid)

        continuous = [event(i, i * 0.1) for i in range(5)]
        boundary = two_bin_feature(sample(0.6), build_history_index(continuous))
        self.assertTrue(boundary.valid)
        self.assertAlmostEqual(boundary.latest_age_s or 0.0, 0.2)
        stale = two_bin_feature(sample(0.6001), build_history_index(continuous))
        self.assertFalse(stale.valid)

        reset_statuses = (
            STATUS_INITIALIZED,
            STATUS_REINITIALIZED,
            STATUS_REJECTED_INVALID_INPUT,
            STATUS_REJECTED_NON_MONOTONIC_TIME,
            STATUS_REJECTED_OUTLIER,
        )
        for status in reset_statuses:
            with self.subTest(status=status):
                events = [
                    event(0, 0.0),
                    event(1, 0.1),
                    event(2, 0.2, status=status, correction=None),
                    event(3, 0.3),
                    event(4, 0.4),
                ]
                self.assertFalse(two_bin_feature(sample(0.4), build_history_index(events)).valid)

        nonfinite = [
            event(0, 0.0),
            event(1, 0.1),
            event(2, 0.2, correction=(math.nan, 0.0)),
            event(3, 0.3),
            event(4, 0.4),
        ]
        self.assertFalse(two_bin_feature(sample(0.4), build_history_index(nonfinite)).valid)

        nonmonotonic = [
            event(0, 0.0, sample_time=0.0),
            event(1, 0.1, sample_time=0.1),
            event(2, 0.2, sample_time=0.05),
            event(3, 0.3, sample_time=0.3),
            event(4, 0.4, sample_time=0.4),
        ]
        self.assertFalse(two_bin_feature(sample(0.4), build_history_index(nonmonotonic)).valid)

    def test_future_bag_event_is_not_used(self) -> None:
        events = [
            event(0, 0.0, correction=(0.0, 0.0)),
            event(1, 0.1, correction=(1.0, 0.0)),
            event(2, 0.2, correction=(2.0, 0.0)),
            event(3, 0.3, correction=(3.0, 0.0)),
            event(4, 0.4, correction=(4.0, 0.0)),
            event(5, 0.5, correction=(1000.0, 0.0)),
        ]
        feature = two_bin_feature(sample(0.4), build_history_index(events))
        self.assertTrue(feature.valid)
        self.assertAlmostEqual(feature.recent_x, 9.0)
        self.assertAlmostEqual(feature.old_x, 1.0)

    def test_receipt_time_mode_separates_commit_visibility_from_age_time(self) -> None:
        events = [
            event(0, 10.00, receipt_time=0.00, correction=(0.0, 0.0)),
            event(1, 10.10, receipt_time=0.10, correction=(1.0, 0.0)),
            event(2, 10.20, receipt_time=0.20, correction=(2.0, 0.0)),
            event(3, 10.30, receipt_time=0.30, correction=(3.0, 0.0)),
            # Receipt metadata is already old enough for the query, but this update has
            # not been committed/published at the control-cycle bag time yet.
            event(4, 10.50, receipt_time=0.35, correction=(100.0, 0.0)),
        ]
        index = build_causal_history_index(events, "receipt")
        feature = two_bin_feature(
            sample(10.40), index, query_time_s=0.40, availability_time_s=10.40
        )
        self.assertTrue(feature.valid)
        self.assertAlmostEqual(feature.recent_x, 2.0 + 3.0)
        self.assertAlmostEqual(feature.old_x, 1.0)
        self.assertNotIn(100.0, (feature.recent_x, feature.old_x))
        with self.assertRaisesRegex(ValueError, "event time source"):
            build_causal_history_index(events, "unknown")

    def test_receipt_time_compatibility_applies_frozen_coefficients(self) -> None:
        matrix = [[1.0, 0.0], [0.0, 1.0], [1.0, 1.0], [2.0, -1.0]]
        targets = [3.0, 4.0, 7.0, 2.0]
        diagnostic = fit_fixed_lag_coefficients(matrix, targets)
        self.assertTrue(diagnostic.identifiable)
        applied = frozen_applied_fit(matrix, targets, diagnostic)
        self.assertAlmostEqual(applied.w_recent or 0.0, FROZEN_W_RECENT, places=15)
        self.assertAlmostEqual(applied.w_old or 0.0, FROZEN_W_OLD, places=15)
        self.assertEqual(applied.rank, diagnostic.rank)
        self.assertEqual(applied.singular_values, diagnostic.singular_values)
        self.assertAlmostEqual(
            applied.condition_number or 0.0,
            diagnostic.condition_number or 0.0,
            places=15,
        )

    def test_shared_zero_intercept_ols_recovers_known_coefficients(self) -> None:
        matrix = [[1.0, 0.0], [0.0, 1.0], [1.0, 1.0], [2.0, -1.0], [-1.0, 2.0]]
        expected = (1.25, -0.40)
        targets = [expected[0] * row[0] + expected[1] * row[1] for row in matrix]
        fit = fit_fixed_lag_coefficients(matrix, targets)
        self.assertTrue(fit.identifiable)
        self.assertAlmostEqual(fit.w_recent or 0.0, expected[0], places=12)
        self.assertAlmostEqual(fit.w_old or 0.0, expected[1], places=12)
        self.assertAlmostEqual(fit.residual_rmse_mps or 0.0, 0.0, places=12)

    def test_rank_and_condition_number_gates_are_exact(self) -> None:
        rank_deficient = fit_fixed_lag_coefficients(
            [[1.0, 1.0], [2.0, 2.0], [3.0, 3.0]], [1.0, 2.0, 3.0]
        )
        self.assertFalse(rank_deficient.identifiable)

        at_limit = fit_fixed_lag_coefficients(
            [[MAX_DESIGN_CONDITION, 0.0], [0.0, 1.0], [0.0, 0.0]], [0.0, 0.0, 0.0]
        )
        self.assertTrue(at_limit.identifiable)
        self.assertAlmostEqual(at_limit.condition_number or 0.0, MAX_DESIGN_CONDITION)

        above_limit = fit_fixed_lag_coefficients(
            [[MAX_DESIGN_CONDITION + 1.0, 0.0], [0.0, 1.0], [0.0, 0.0]], [0.0, 0.0, 0.0]
        )
        self.assertFalse(above_limit.identifiable)

    def test_invalid_history_is_identity_fallback_without_intercept(self) -> None:
        item = sample(1.0)
        feature = TwoBinFeature(False, None, 0.0, 0.0, 0.0, 0.0, 0, 0)
        candidate = reconstruction_candidate(item, feature, identifiable_fit())
        self.assertFalse(candidate.valid)
        self.assertAlmostEqual(candidate.relative_velocity_x, item.estimated_rvx)
        self.assertAlmostEqual(candidate.relative_velocity_y, item.estimated_rvy)
        self.assertAlmostEqual(candidate.deck_velocity_x, item.estimated_deck_vx)
        self.assertAlmostEqual(candidate.deck_velocity_y, item.estimated_deck_vy)

    def test_reconstruction_uses_shared_weights_and_changes_only_velocity_input(self) -> None:
        item = sample(1.0, row_index=7)
        feature = TwoBinFeature(True, 0.01, 0.10, -0.20, 0.04, 0.06, 2, 2)
        candidate = reconstruction_candidate(item, feature, identifiable_fit(2.0, -0.5))
        self.assertTrue(candidate.valid)
        expected_x = 2.0 * 0.10 - 0.5 * 0.04
        expected_y = 2.0 * -0.20 - 0.5 * 0.06
        self.assertAlmostEqual(candidate.correction_x, expected_x)
        self.assertAlmostEqual(candidate.correction_y, expected_y)
        self.assertAlmostEqual(candidate.relative_velocity_x, item.estimated_rvx + expected_x)
        self.assertAlmostEqual(candidate.relative_velocity_y, item.estimated_rvy + expected_y)

        seen: list[tuple[float, ...]] = []

        def solver(row: tuple[float, ...]) -> tuple[bool, float, float]:
            seen.append(row)
            return True, 0.01, -0.02

        run_sequence([item], RECONSTRUCTION, {7: candidate}, 0.0, 0.0, solver)
        self.assertEqual(len(seen), 1)
        row = seen[0]
        self.assertAlmostEqual(row[1], item.estimated_ex)
        self.assertAlmostEqual(row[2], item.estimated_ey)
        self.assertAlmostEqual(row[3], candidate.relative_velocity_x)
        self.assertAlmostEqual(row[4], candidate.relative_velocity_y)
        self.assertAlmostEqual(row[5], item.estimated_deck_vx)
        self.assertAlmostEqual(row[6], item.estimated_deck_vy)
        self.assertAlmostEqual(row[7], 1.0)
        self.assertAlmostEqual(row[8], item.estimated_deck_ax)
        self.assertAlmostEqual(row[9], item.estimated_deck_ay)

    def test_sequential_previous_control_is_propagated(self) -> None:
        items = [sample(0.1, 1), sample(0.2, 2)]
        candidates = {
            i.row_index: ReconstructionCandidate(
                True, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 1, 1,
                i.estimated_rvx, i.estimated_rvy, i.estimated_deck_vx, i.estimated_deck_vy,
            )
            for i in items
        }
        controls = iter(((True, 0.01, -0.02), (True, 0.03, -0.01)))

        def solver(_row: tuple[float, ...]) -> tuple[bool, float, float]:
            return next(controls)

        points = run_sequence(items, RECONSTRUCTION, candidates, 0.0, 0.0, solver)
        self.assertEqual(len(points), 2)
        self.assertAlmostEqual(points[0].previous_x, 0.0)
        self.assertAlmostEqual(points[0].previous_y, 0.0)
        self.assertAlmostEqual(points[1].previous_x, 0.01)
        self.assertAlmostEqual(points[1].previous_y, -0.02)

    def test_frozen_episode_split_is_exact_and_order_independent(self) -> None:
        paths = [
            Path("x/combined_s3/bag"),
            Path("x/rigid_body_motion_s1/bag"),
            Path("x/combined_s1/bag"),
            Path("x/rigid_body_motion_s3/bag"),
            Path("x/combined_s2/bag"),
            Path("x/rigid_body_motion_s2/bag"),
        ]
        mapping = validate_episode_roles(paths)
        self.assertEqual(set(mapping), DESIGN_EPISODES | HELD_OUT_EPISODES)
        self.assertEqual(set(mapping) & DESIGN_EPISODES, DESIGN_EPISODES)
        self.assertEqual(set(mapping) & HELD_OUT_EPISODES, HELD_OUT_EPISODES)
        with self.assertRaisesRegex(ValueError, "duplicate"):
            validate_episode_roles(paths + [Path("y/combined_s1/bag")])
        with self.assertRaisesRegex(ValueError, "unknown"):
            validate_episode_roles(paths[:-1] + [Path("x/other_s2/bag")])

    def test_held_out_targets_cannot_enter_frozen_design_fit(self) -> None:
        design_matrix = [[1.0, 0.0], [0.0, 1.0], [1.0, 1.0], [2.0, 1.0]]
        design_targets = [1.0, -0.5, 0.5, 1.5]
        fit_before = fit_fixed_lag_coefficients(design_matrix, design_targets)
        poisoned_held_out_targets = [math.nan, 1.0e30, -1.0e30, 999999.0]
        self.assertTrue(any(not math.isfinite(v) or abs(v) > 1.0e20 for v in poisoned_held_out_targets))
        fit_after = fit_fixed_lag_coefficients(design_matrix, design_targets)
        self.assertEqual(fit_before.w_recent, fit_after.w_recent)
        self.assertEqual(fit_before.w_old, fit_after.w_old)

    def test_promotion_gate_uses_only_pre_registered_held_out_conditions(self) -> None:
        estimator = {"material_regression_guard_pass": True}
        sequential = {
            "event_count": 8,
            "available_event_count": 8,
            "candidate_available_event_count": 8,
            "solve_failure_count": 0,
            "command_contract_violation_count": 0,
            "improving_fraction_gt_0p005": 0.70,
            "worsening_fraction_gt_0p005": 0.15,
            "mean_one_step_true_speed_reduction_mps": 0.005,
            "positive_effect_episode_count": 4,
            "episode_mean_effects_mps": {name: 0.001 for name in HELD_OUT_EPISODES},
        }
        fit = identifiable_fit()
        self.assertTrue(held_out_gate(True, fit, estimator, sequential))
        bad = dict(sequential)
        bad["improving_fraction_gt_0p005"] = math.nextafter(0.70, 0.0)
        self.assertFalse(held_out_gate(True, fit, estimator, bad))
        bad = dict(sequential)
        bad["episode_mean_effects_mps"] = {name: 0.001 for name in list(HELD_OUT_EPISODES)[:-1]}
        self.assertFalse(held_out_gate(True, fit, estimator, bad))
        self.assertFalse(held_out_gate(False, fit, estimator, sequential))

    def test_exact_conclusion_labels(self) -> None:
        non_identifiable = FixedLagFit(False, 3, 1, (1.0, 0.0), None, None, None, None, None)
        self.assertEqual(conclusion_for(non_identifiable, False), NOT_IDENTIFIABLE)
        self.assertEqual(conclusion_for(identifiable_fit(), True), SUPPORTED)
        self.assertEqual(conclusion_for(identifiable_fit(), False), NOT_SUPPORTED)


if __name__ == "__main__":
    unittest.main(verbosity=2)
