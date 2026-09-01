#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_fixed_lag_oos_gnss_velocity_ca import (  # noqa: E402
    MIXED,
    NOT_SUPPORTED,
    PROVENANCE_FAILURE,
    SUPPORTED,
    OosVelocityObservedCAReplay,
    build_predict_queries,
    classify,
    released_gnss_count,
    replay_oos_to_accepted_input,
)
from diagnose_deck_motion_ideal_relative_position_information import (  # noqa: E402
    ConstantAccelerationTranslationReplay,
)
from diagnose_deck_motion_position_innovation_acceleration_information import (  # noqa: E402
    InputRecord,
    STATUS_INITIALIZED,
    STATUS_UPDATED,
)
from diagnose_deck_motion_raw_gnss_velocity_source import RawGnssVelocity  # noqa: E402
from diagnose_deck_motion_singer_acceleration_model import SingerConfig  # noqa: E402


def config(measurement_horizontal_std_m: float = 0.08) -> SingerConfig:
    return SingerConfig(
        jerk_std_mps3=1.0,
        measurement_horizontal_std_m=measurement_horizontal_std_m,
        measurement_vertical_std_m=0.12,
        initial_position_std_m=0.20,
        initial_velocity_std_mps=0.50,
        initial_acceleration_std_mps2=1.0,
        maximum_sample_dt_s=0.05,
    )


def record(
    index: int,
    time_s: float,
    position_x: float = 0.0,
    uav_velocity_x: float = 0.0,
) -> InputRecord:
    return InputRecord(
        index=index,
        sample_time_s=time_s,
        position_ned_m=(position_x, 0.0, 1.0),
        uav_velocity_ned_mps=(uav_velocity_x, 0.0, 0.0),
    )


def episode(passed: bool, availability: float = 1.0) -> dict:
    return {
        "oos0": {
            "material_recovery_pass": passed,
            "availability_fraction": availability,
        },
        "oos_replay": {
            "future_release_usage_count": 0,
            "future_sample_usage_count": 0,
            "replay_failure_count": 0,
        },
    }


class FixedLagOosGnssVelocityCaTest(unittest.TestCase):
    def test_released_gnss_count_never_includes_future_release(self) -> None:
        gnss = [
            RawGnssVelocity(0, 10.0, 1.0, 2.0, 3.0),
            RawGnssVelocity(1, 11.0, 2.0, 4.0, 5.0),
        ]
        self.assertEqual(released_gnss_count(gnss, 9.9), 0)
        self.assertEqual(released_gnss_count(gnss, 10.0), 1)
        self.assertEqual(released_gnss_count(gnss, 10.5), 1)
        self.assertEqual(released_gnss_count(gnss, 11.0), 2)

    def test_predict_query_anchors_to_latest_accepted_visual(self) -> None:
        text = "\n".join(
            [
                "INPUT 1 0 0 0 1 1 0 0 0 0 0 0 0",
                "PREDICT 0 1",
                "INPUT 1.1 0 0 0 1 1 0 0 0 0 0 0 0",
                "PREDICT 1 1.1",
                "INPUT 1.2 0 0 0 1 1 0 0 0 0 0 0 0",
                "PREDICT 2 1.2",
            ]
        ) + "\n"
        queries = build_predict_queries(
            text,
            [
                (1.0, STATUS_INITIALIZED),
                (1.1, 3),
                (1.2, STATUS_UPDATED),
            ],
        )
        self.assertEqual([item.accepted_input_index for item in queries], [0, 0, 2])

    def test_preinitialization_velocity_is_skipped(self) -> None:
        replay = OosVelocityObservedCAReplay(config())
        used = replay.apply_oos_horizontal_velocity(0.5, (1.0, 2.0))
        self.assertFalse(used)
        self.assertEqual(replay.preinitialization_velocity_skip_count, 1)

    def test_backward_oos_event_is_rejected(self) -> None:
        replay = OosVelocityObservedCAReplay(config())
        replay.process(record(0, 1.0), STATUS_INITIALIZED)
        replay.apply_oos_horizontal_velocity(1.1, (0.0, 0.0))
        with self.assertRaises(RuntimeError):
            replay.apply_oos_horizontal_velocity(1.05, (0.0, 0.0))

    def test_oos_velocity_does_not_consume_visual_origin_interval(self) -> None:
        replay = OosVelocityObservedCAReplay(config(measurement_horizontal_std_m=1.0e9))
        replay.process(record(0, 1.0, position_x=0.0, uav_velocity_x=1.0), STATUS_INITIALIZED)
        replay.apply_oos_horizontal_velocity(1.05, (1.0, 0.0))
        self.assertAlmostEqual(replay.last_visual_sample_time_s, 1.0)
        replay.process(record(1, 1.1, position_x=0.0, uav_velocity_x=1.0), STATUS_UPDATED)
        self.assertAlmostEqual(replay.last_visual_sample_time_s, 1.1)
        self.assertAlmostEqual(replay.state_time_s, 1.1)
        # Deck propagation contributes +0.1 m and the complete visual-to-visual
        # UAV trapezoid removes 0.1 m, leaving approximately zero innovation/state.
        self.assertAlmostEqual(float(replay.state[0]), 0.0, places=8)

    def test_no_gnss_oos_replay_degenerates_to_plain_ca(self) -> None:
        ordinary = ConstantAccelerationTranslationReplay(config())
        oos = OosVelocityObservedCAReplay(config())
        records = [record(0, 1.0), record(1, 1.1, position_x=0.02)]
        statuses = [STATUS_INITIALIZED, STATUS_UPDATED]
        for item, status in zip(records, statuses):
            ordinary.process(item, status)
            oos.process(item, status)
        np.testing.assert_allclose(oos.state, ordinary.state, rtol=0.0, atol=1.0e-12)
        np.testing.assert_allclose(oos.covariance, ordinary.covariance, rtol=0.0, atol=1.0e-12)

    def test_equal_time_visual_then_velocity_update(self) -> None:
        records = [record(0, 1.0), record(1, 1.1)]
        statuses = [(1.0, STATUS_INITIALIZED), (1.1, STATUS_UPDATED)]
        provenance = [
            SimpleNamespace(bag_time_s=1001.0),
            SimpleNamespace(bag_time_s=1001.2),
        ]
        gnss = [RawGnssVelocity(0, 1001.15, 1.1, 0.5, -0.25)]
        source, diagnostics = replay_oos_to_accepted_input(
            records, statuses, provenance, gnss, 1, config()
        )
        self.assertTrue(source.valid)
        self.assertEqual(diagnostics["velocity_updates_used"], 1)
        self.assertEqual(diagnostics["duplicate_gnss_identity_count"], 0)
        self.assertEqual(diagnostics["future_release_usage_count"], 0)
        self.assertAlmostEqual(source.sample_time_s, 1.1)

    def test_future_sample_is_not_used_even_if_release_order_is_pathological(self) -> None:
        records = [record(0, 1.0), record(1, 1.1)]
        statuses = [(1.0, STATUS_INITIALIZED), (1.1, STATUS_UPDATED)]
        provenance = [SimpleNamespace(bag_time_s=1001.0), SimpleNamespace(bag_time_s=1001.2)]
        gnss = [RawGnssVelocity(0, 1001.15, 1.5, 0.5, 0.0)]
        source, diagnostics = replay_oos_to_accepted_input(
            records, statuses, provenance, gnss, 1, config()
        )
        self.assertTrue(source.valid)
        self.assertEqual(diagnostics["eligible_gnss_count"], 0)
        self.assertEqual(diagnostics["velocity_updates_used"], 0)

    def test_same_gnss_identity_is_used_at_most_once_per_replay(self) -> None:
        records = [record(0, 1.0), record(1, 1.2)]
        statuses = [(1.0, STATUS_INITIALIZED), (1.2, STATUS_UPDATED)]
        provenance = [SimpleNamespace(bag_time_s=1001.0), SimpleNamespace(bag_time_s=1001.3)]
        gnss = [RawGnssVelocity(0, 1001.1, 1.1, 0.2, 0.1)]
        _, diagnostics = replay_oos_to_accepted_input(
            records, statuses, provenance, gnss, 1, config()
        )
        self.assertEqual(diagnostics["velocity_updates_used"], 1)
        self.assertEqual(diagnostics["duplicate_gnss_identity_count"], 0)

    def test_velocity_update_observes_horizontal_velocity_only(self) -> None:
        replay = OosVelocityObservedCAReplay(config())
        replay.process(record(0, 1.0), STATUS_INITIALIZED)
        vertical_before = float(replay.state[5])
        replay.apply_oos_horizontal_velocity(1.0, (2.0, -3.0))
        self.assertNotAlmostEqual(float(replay.state[3]), 0.0)
        self.assertNotAlmostEqual(float(replay.state[4]), 0.0)
        self.assertAlmostEqual(float(replay.state[5]), vertical_before)

    def test_classification(self) -> None:
        self.assertEqual(classify([episode(True), episode(True)], True), SUPPORTED)
        self.assertEqual(classify([episode(False), episode(False)], True), NOT_SUPPORTED)
        self.assertEqual(classify([episode(True), episode(False)], True), MIXED)
        self.assertEqual(classify([episode(True), episode(True)], False), PROVENANCE_FAILURE)

    def test_availability_below_gate_prevents_support(self) -> None:
        self.assertEqual(
            classify([episode(True, 0.94), episode(True, 1.0)], True),
            MIXED,
        )


if __name__ == "__main__":
    unittest.main()
