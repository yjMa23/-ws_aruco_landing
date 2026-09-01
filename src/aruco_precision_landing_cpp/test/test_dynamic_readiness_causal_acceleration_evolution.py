#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_dynamic_readiness_causal_acceleration_evolution import (  # noqa: E402
    NOT_SUPPORTED,
    PROVENANCE_FAILURE,
    SUPPORTED,
    build_jerk_forecast,
    classify,
    latest_trajectory_before,
)
from evaluate_dynamic_readiness_online_predictor_0p20s_acceleration import (  # noqa: E402
    RuntimeTrajectory,
    TrajectoryPoint,
    forecast_to_one_second,
)


def trajectory(bag_time: float, origin: float, acceleration: float) -> RuntimeTrajectory:
    return RuntimeTrajectory(
        bag_time,
        origin,
        tuple(
            TrajectoryPoint(0.05 * index, acceleration, -acceleration)
            for index in range(21)
        ),
    )


class DynamicReadinessCausalAccelerationEvolutionTest(unittest.TestCase):
    def test_history_selection_never_uses_newer_origin(self) -> None:
        items = [
            trajectory(99.79, 9.79, 1.0),
            trajectory(99.80, 9.80, 2.0),
            trajectory(99.81, 9.81, 3.0),
        ]
        selected = latest_trajectory_before(items, 99.80, 9.80)
        self.assertIsNotNone(selected)
        assert selected is not None
        self.assertEqual(selected.origin_time_s, 9.80)

    def test_history_dt_outside_frozen_range_is_unavailable(self) -> None:
        items = [
            trajectory(99.70, 9.70, 1.0),
            trajectory(100.00, 10.00, 2.0),
        ]
        self.assertIsNone(build_jerk_forecast(items, 100.00, 10.00))

    def test_zero_jerk_preserves_constant_acceleration(self) -> None:
        items = [
            trajectory(99.80, 9.80, 2.0),
            trajectory(100.00, 10.00, 2.0),
        ]
        result = build_jerk_forecast(items, 100.00, 10.00)
        self.assertIsNotNone(result)
        assert result is not None
        self.assertEqual(result.jerk_xy_mps3, (0.0, 0.0))
        self.assertTrue(all(item == (2.0, -2.0) for item in result.preview_xy))

    def test_linear_acceleration_history_reconstructs_exact_jerk(self) -> None:
        # +1 m/s^3 north jerk and -1 m/s^3 east jerk over exactly 0.20 s.
        items = [
            trajectory(99.80, 9.80, 1.0),
            trajectory(100.00, 10.00, 1.2),
        ]
        result = build_jerk_forecast(items, 100.00, 10.00)
        self.assertIsNotNone(result)
        assert result is not None
        self.assertAlmostEqual(result.jerk_xy_mps3[0], 1.0, places=9)
        self.assertAlmostEqual(result.jerk_xy_mps3[1], -1.0, places=9)
        self.assertAlmostEqual(result.preview_xy[3][0], 1.35, places=9)
        self.assertAlmostEqual(result.preview_xy[3][1], -1.35, places=9)

    def test_after_preview_holds_last_value(self) -> None:
        forecast = forecast_to_one_second(((1.0, 0.0), (1.1, 0.0), (1.2, 0.0), (1.3, 0.0)))
        self.assertEqual(len(forecast), 20)
        self.assertTrue(all(item == (1.3, 0.0) for item in forecast[4:]))

    def test_classification_threshold_is_frozen(self) -> None:
        supported = [
            {"e1_availability_fraction": 1.0, "e1_nonfinite_count": 0, "e1_shared_fraction": 0.80, "e1_to_e0_pooled_rmse_ratio": 0.9},
            {"e1_availability_fraction": 0.96, "e1_nonfinite_count": 0, "e1_shared_fraction": 0.90, "e1_to_e0_pooled_rmse_ratio": 0.8},
        ]
        failed = [dict(supported[0]), dict(supported[1])]
        failed[0]["e1_shared_fraction"] = 0.79
        self.assertEqual(classify(supported, True), SUPPORTED)
        self.assertEqual(classify(failed, True), NOT_SUPPORTED)
        self.assertEqual(classify(supported, False), PROVENANCE_FAILURE)


if __name__ == "__main__":
    unittest.main()
