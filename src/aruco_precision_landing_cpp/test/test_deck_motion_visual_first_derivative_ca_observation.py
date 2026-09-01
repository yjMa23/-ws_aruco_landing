#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_position_innovation_acceleration_information import (  # noqa: E402
    STATUS_INITIALIZED,
    STATUS_UPDATED,
    InputRecord,
)
from diagnose_deck_motion_visual_first_derivative_ca_observation import (  # noqa: E402
    MATERIAL_NOT_SUPPORTED,
    MIXED,
    PROVENANCE_FAILURE,
    SOURCE_INSUFFICIENT,
    SUPPORTED,
    build_visual_deck_velocity_observations,
    classify,
    trailing_quadratic_relative_velocity,
    visual_deck_velocity,
)


def record(index: int, time_s: float, pn: float, pe: float, uav_n: float = 0.0, uav_e: float = 0.0) -> InputRecord:
    return InputRecord(
        index=index,
        sample_time_s=time_s,
        position_ned_m=(pn, pe, 1.0),
        uav_velocity_ned_mps=(uav_n, uav_e, 0.0),
    )


def trajectory(count: int = 9, dt: float = 0.025) -> list[InputRecord]:
    output: list[InputRecord] = []
    for i in range(count):
        t = i * dt
        # N: p=1+2t+0.5*3t^2 -> current derivative=2+3t
        # E: p=-1-0.5t+0.5*(-2)t^2 -> derivative=-0.5-2t
        output.append(record(i, t, 1.0 + 2.0 * t + 1.5 * t * t, -1.0 - 0.5 * t - t * t))
    return output


def episode(source_pass: bool, material_pass: bool) -> dict:
    return {
        "visual_observation_builder": {
            "coverage": 1.0 if source_pass else 0.90,
            "future_sample_usage_count": 0,
            "nonfinite_count": 0,
        },
        "visual_deck_velocity_source": {"value_quality_pass": source_pass},
        "d0": {"material_recovery_pass": material_pass},
    }


class VisualFirstDerivativeCAObservationTest(unittest.TestCase):
    def test_quadratic_derivative_recovers_current_velocity(self) -> None:
        records = trajectory()
        value = trailing_quadratic_relative_velocity(records, len(records) - 1)
        self.assertIsNotNone(value)
        velocity, count, span = value
        t = records[-1].sample_time_s
        self.assertAlmostEqual(velocity[0], 2.0 + 3.0 * t, places=10)
        self.assertAlmostEqual(velocity[1], -0.5 - 2.0 * t, places=10)
        self.assertGreaterEqual(count, 6)
        self.assertGreaterEqual(span, 0.15)

    def test_future_records_after_end_index_do_not_change_fit(self) -> None:
        records = trajectory(10)
        before = trailing_quadratic_relative_velocity(records[:9], 8)
        after = trailing_quadratic_relative_velocity(records, 8)
        self.assertIsNotNone(before)
        self.assertIsNotNone(after)
        self.assertAlmostEqual(before[0][0], after[0][0], places=12)
        self.assertAlmostEqual(before[0][1], after[0][1], places=12)

    def test_less_than_six_samples_is_unavailable(self) -> None:
        records = trajectory(5, 0.04)
        self.assertIsNone(trailing_quadratic_relative_velocity(records, 4))

    def test_fit_span_below_minimum_is_unavailable(self) -> None:
        records = trajectory(8, 0.015)
        self.assertIsNone(trailing_quadratic_relative_velocity(records, 7))

    def test_deck_velocity_adds_current_recorded_uav_velocity(self) -> None:
        records = trajectory()
        last = records[-1]
        records[-1] = record(
            last.index,
            last.sample_time_s,
            last.position_ned_m[0],
            last.position_ned_m[1],
            0.4,
            -0.2,
        )
        relative = trailing_quadratic_relative_velocity(records, len(records) - 1)
        deck = visual_deck_velocity(records, len(records) - 1)
        self.assertIsNotNone(relative)
        self.assertIsNotNone(deck)
        self.assertAlmostEqual(deck[0][0], relative[0][0] + 0.4, places=12)
        self.assertAlmostEqual(deck[0][1], relative[0][1] - 0.2, places=12)

    def test_builder_uses_only_accepted_statuses(self) -> None:
        records = trajectory(12)
        statuses = [(item.sample_time_s, STATUS_UPDATED) for item in records]
        statuses[-1] = (records[-1].sample_time_s, 99)
        observations, diagnostic = build_visual_deck_velocity_observations(records, statuses)
        self.assertNotIn(records[-1].index, observations)
        self.assertEqual(diagnostic["accepted_input_count"], 11)
        self.assertEqual(diagnostic["future_sample_usage_count"], 0)

    def test_builder_never_reports_future_sample_use(self) -> None:
        records = trajectory(12)
        statuses = [(item.sample_time_s, STATUS_INITIALIZED if i == 0 else STATUS_UPDATED) for i, item in enumerate(records)]
        _, diagnostic = build_visual_deck_velocity_observations(records, statuses)
        self.assertEqual(diagnostic["future_sample_usage_count"], 0)
        self.assertEqual(diagnostic["nonfinite_count"], 0)

    def test_classifies_supported(self) -> None:
        self.assertEqual(classify([episode(True, True), episode(True, True)], True), SUPPORTED)

    def test_classifies_source_insufficient(self) -> None:
        self.assertEqual(classify([episode(False, False), episode(False, True)], True), SOURCE_INSUFFICIENT)

    def test_classifies_material_not_supported(self) -> None:
        self.assertEqual(classify([episode(True, False), episode(True, False)], True), MATERIAL_NOT_SUPPORTED)

    def test_classifies_mixed_and_provenance_failure(self) -> None:
        self.assertEqual(classify([episode(True, True), episode(False, False)], True), MIXED)
        self.assertEqual(classify([episode(True, True), episode(True, True)], False), PROVENANCE_FAILURE)


if __name__ == "__main__":
    unittest.main()
