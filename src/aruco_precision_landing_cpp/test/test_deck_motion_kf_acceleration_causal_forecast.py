#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_kf_acceleration_causal_forecast import (  # noqa: E402
    HISTORY_WINDOW_S,
    MIXED,
    NOT_SUPPORTED,
    PROVENANCE_FAILURE,
    SUPPORTED,
    SourceTimelinePoint,
    build_anchored_forecast,
    classify,
)
from evaluate_dynamic_readiness_online_predictor_0p20s_acceleration import (  # noqa: E402
    forecast_to_one_second,
)


def point(index: int, time_s: float, ax: float, ay: float = 0.0) -> SourceTimelinePoint:
    return SourceTimelinePoint(index, 100.0 + time_s, time_s, (ax, ay))


class DeckMotionKfAccelerationCausalForecastTest(unittest.TestCase):
    def test_constant_history_produces_zero_jerk(self) -> None:
        timeline = [point(i, 9.80 + 0.05 * i, 1.2, -0.4) for i in range(5)]
        result = build_anchored_forecast(timeline, timeline[-1])
        self.assertIsNotNone(result)
        assert result is not None
        self.assertAlmostEqual(result.jerk_xy_mps3[0], 0.0, places=12)
        self.assertAlmostEqual(result.jerk_xy_mps3[1], 0.0, places=12)
        self.assertTrue(all(item == (1.2, -0.4) for item in result.preview_xy_mps2))

    def test_exact_linear_history_recovers_anchored_jerk(self) -> None:
        current_time = 10.0
        jerk = (2.0, -1.5)
        current = (1.0, -0.2)
        timeline = []
        for i, time_s in enumerate((9.80, 9.85, 9.90, 9.95, 10.00)):
            dt = time_s - current_time
            timeline.append(
                point(i, time_s, current[0] + jerk[0] * dt, current[1] + jerk[1] * dt)
            )
        result = build_anchored_forecast(timeline, timeline[-1])
        self.assertIsNotNone(result)
        assert result is not None
        self.assertAlmostEqual(result.jerk_xy_mps3[0], jerk[0], places=12)
        self.assertAlmostEqual(result.jerk_xy_mps3[1], jerk[1], places=12)
        self.assertEqual(result.preview_xy_mps2[0], current)
        self.assertAlmostEqual(result.preview_xy_mps2[-1][0], 1.3, places=12)
        self.assertAlmostEqual(result.preview_xy_mps2[-1][1], -0.425, places=12)

    def test_history_window_excludes_old_points_and_future_indices(self) -> None:
        timeline = [
            point(0, 9.70, -100.0),
            point(1, 9.80, 0.8),
            point(2, 9.85, 0.85),
            point(3, 9.90, 0.9),
            point(4, 9.95, 0.95),
            point(5, 10.00, 1.0),
            point(6, 10.05, 100.0),
        ]
        result = build_anchored_forecast(timeline, timeline[5])
        self.assertIsNotNone(result)
        assert result is not None
        self.assertEqual(result.history_count, 5)
        self.assertTrue(all(item.trajectory_index <= 5 for item in result.history_points))
        self.assertTrue(
            all(item.publish_time_s >= 10.0 - HISTORY_WINDOW_S - 1.0e-9 for item in result.history_points)
        )

    def test_less_than_four_samples_is_unavailable(self) -> None:
        timeline = [point(i, 9.90 + 0.05 * i, 1.0) for i in range(3)]
        self.assertIsNone(build_anchored_forecast(timeline, timeline[-1]))

    def test_short_span_is_unavailable(self) -> None:
        timeline = [
            point(0, 9.88, 0.9),
            point(1, 9.92, 0.95),
            point(2, 9.96, 1.0),
            point(3, 10.00, 1.05),
        ]
        self.assertIsNone(build_anchored_forecast(timeline, timeline[-1]))

    def test_tau_zero_is_exact_current_anchor(self) -> None:
        timeline = [point(i, 9.80 + 0.05 * i, 0.5 + 0.1 * i, -0.2) for i in range(5)]
        result = build_anchored_forecast(timeline, timeline[-1])
        self.assertIsNotNone(result)
        assert result is not None
        self.assertEqual(result.preview_xy_mps2[0], timeline[-1].acceleration_xy_mps2)

    def test_after_preview_holds_last_acceleration(self) -> None:
        one_second = forecast_to_one_second(((1.0, 0.0), (1.1, 0.0), (1.2, 0.0), (1.3, 0.0)))
        self.assertEqual(len(one_second), 20)
        self.assertTrue(all(value == (1.3, 0.0) for value in one_second[4:]))

    def test_classification_is_frozen(self) -> None:
        passed = [{"promotion_pass": True}, {"promotion_pass": True}]
        failed = [{"promotion_pass": False}, {"promotion_pass": False}]
        mixed = [{"promotion_pass": True}, {"promotion_pass": False}]
        self.assertEqual(classify(passed, True), SUPPORTED)
        self.assertEqual(classify(failed, True), NOT_SUPPORTED)
        self.assertEqual(classify(mixed, True), MIXED)
        self.assertEqual(classify(passed, False), PROVENANCE_FAILURE)


if __name__ == "__main__":
    unittest.main()
