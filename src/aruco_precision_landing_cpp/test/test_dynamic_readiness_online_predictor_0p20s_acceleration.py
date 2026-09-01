#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from evaluate_dynamic_readiness_online_predictor_0p20s_acceleration import (  # noqa: E402
    OVERLAP_NOT_SUPPORTED,
    PROVENANCE_NOT_SUPPORTED,
    SUPPORTED,
    RuntimeTrajectory,
    TrajectoryPoint,
    classify,
    forecast_to_one_second,
    point_acceleration_at_target,
    select_causal_forecast,
)


def trajectory(bag_time: float, origin: float, value: float) -> RuntimeTrajectory:
    return RuntimeTrajectory(
        bag_time_s=bag_time,
        origin_time_s=origin,
        points=tuple(
            TrajectoryPoint(relative_time_s=0.05 * i, acceleration_n_mps2=value, acceleration_e_mps2=-value)
            for i in range(21)
        ),
    )


class DynamicReadinessOnlinePredictorAccelerationTest(unittest.TestCase):
    def test_latest_causal_selection_never_uses_future_published_message(self) -> None:
        trajectories = [
            trajectory(99.95, 9.95, 1.0),
            trajectory(100.00, 10.00, 2.0),
            trajectory(100.01, 10.01, 3.0),
        ]
        selected = select_causal_forecast(trajectories, 100.0, 10.0)
        self.assertIsNotNone(selected)
        assert selected is not None
        self.assertEqual(selected.trajectory.bag_time_s, 100.0)
        self.assertEqual(selected.accelerations_xy[0], (2.0, -2.0))

    def test_future_origin_is_rejected_even_if_bag_time_is_causal(self) -> None:
        trajectories = [
            trajectory(99.95, 9.95, 1.0),
            trajectory(100.00, 10.01, 2.0),
        ]
        selected = select_causal_forecast(trajectories, 100.0, 10.0)
        self.assertIsNotNone(selected)
        assert selected is not None
        self.assertEqual(selected.trajectory.origin_time_s, 9.95)

    def test_absolute_target_extraction_uses_query_time_not_origin_offset(self) -> None:
        points = tuple(
            TrajectoryPoint(0.05 * i, float(i), -float(i))
            for i in range(21)
        )
        item = RuntimeTrajectory(100.0, 9.95, points)
        # control query 10.00 + 0.10 -> relative trajectory time 0.15 -> index 3.
        value = point_acceleration_at_target(item, 10.10)
        self.assertEqual(value, (3.0, -3.0))

    def test_forecast_holds_last_preview_value_after_point_0p15(self) -> None:
        preview = ((1.0, 2.0), (2.0, 3.0), (3.0, 4.0), (4.0, 5.0))
        forecast = forecast_to_one_second(preview)
        self.assertEqual(len(forecast), 20)
        self.assertEqual(tuple(forecast[:4]), preview)
        self.assertTrue(all(item == preview[-1] for item in forecast[4:]))

    def test_incomplete_trajectory_is_unavailable_for_requested_targets(self) -> None:
        item = RuntimeTrajectory(
            100.0,
            10.0,
            (TrajectoryPoint(0.0, 1.0, 1.0),),
        )
        self.assertIsNone(point_acceleration_at_target(item, 10.15))

    def test_classification_boundaries_are_frozen(self) -> None:
        supported = [{"shared_fraction_of_full_future": 0.80}, {"shared_fraction_of_full_future": 0.91}]
        failed = [{"shared_fraction_of_full_future": 0.79}, {"shared_fraction_of_full_future": 0.91}]
        self.assertEqual(classify(supported, True), SUPPORTED)
        self.assertEqual(classify(failed, True), OVERLAP_NOT_SUPPORTED)
        self.assertEqual(classify(supported, False), PROVENANCE_NOT_SUPPORTED)


if __name__ == "__main__":
    unittest.main()
