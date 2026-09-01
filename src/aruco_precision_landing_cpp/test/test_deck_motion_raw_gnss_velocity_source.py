#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_position_innovation_acceleration_information import (  # noqa: E402
    InputRecord,
    STATUS_INITIALIZED,
    STATUS_UPDATED,
)
from diagnose_deck_motion_singer_acceleration_model import SingerConfig  # noqa: E402
from diagnose_deck_motion_raw_gnss_velocity_source import (  # noqa: E402
    MIXED,
    PROVENANCE_FAILURE,
    SUPPORTED,
    TIMING_INSUFFICIENT,
    VALUE_INSUFFICIENT,
    RawGnssVelocity,
    SelectedGnssObservation,
    build_causal_gnss_observations,
    classify,
    nearest_causal_gnss,
    raw_gnss_source_diagnostics,
    replay_raw_gnss_observed_ca_sources,
    wall_to_ros_mapping,
)


def config() -> SingerConfig:
    return SingerConfig(
        jerk_std_mps3=1.0,
        measurement_horizontal_std_m=0.08,
        measurement_vertical_std_m=0.12,
        initial_position_std_m=0.20,
        initial_velocity_std_mps=0.50,
        initial_acceleration_std_mps2=1.0,
        maximum_sample_dt_s=0.05,
    )


def input_record(index: int, sample_time_s: float) -> InputRecord:
    return InputRecord(
        index=index,
        sample_time_s=sample_time_s,
        position_ned_m=(0.0, 0.0, 1.0),
        uav_velocity_ned_mps=(0.0, 0.0, 0.0),
    )


def replay_input() -> str:
    return "\n".join(
        [
            "INPUT 1.0 0.0 0.0 0.0 1.0 1.0 0.0 0.0 0.0 0.0 0.0 0.0",
            "PREDICT 0 1.0",
            "INPUT 1.1 0.0 0.0 0.0 1.0 1.0 0.0 0.0 0.0 0.0 0.0 0.0",
            "PREDICT 1 1.1",
        ]
    ) + "\n"


def episode(g0_pass: bool, value_pass: bool, availability: float = 1.0) -> dict:
    return {
        "g0": {"material_recovery_pass": g0_pass},
        "causal_gnss_selection": {
            "availability_fraction": availability,
            "future_receipt_usage_count": 0,
        },
        "raw_gnss_source": {"value_quality_pass": value_pass},
    }


class RawGnssVelocitySourceTest(unittest.TestCase):
    def test_nearest_causal_gnss_never_uses_future(self) -> None:
        records = [
            RawGnssVelocity(0, 10.0, 1.0, 2.0, 3.0),
            RawGnssVelocity(1, 11.0, 2.0, 4.0, 5.0),
        ]
        self.assertIsNone(nearest_causal_gnss(records, 9.9))
        self.assertEqual(nearest_causal_gnss(records, 10.5).index, 0)
        self.assertEqual(nearest_causal_gnss(records, 11.0).index, 1)

    def test_wall_to_ros_mapping_reports_stable_offset(self) -> None:
        provenance = [
            SimpleNamespace(bag_time_s=1001.00, callback_receipt_time_s=1.00),
            SimpleNamespace(bag_time_s=1001.11, callback_receipt_time_s=1.10),
            SimpleNamespace(bag_time_s=1001.21, callback_receipt_time_s=1.20),
        ]
        result = wall_to_ros_mapping(provenance)
        self.assertTrue(result["pass"])
        self.assertAlmostEqual(result["median_offset_s"], 1000.01, places=12)
        self.assertLess(result["span_s"], 0.01)

    def test_causal_observation_uses_enu_to_ned_values(self) -> None:
        recorded = [input_record(0, 2.2)]
        provenance = [SimpleNamespace(bag_time_s=1002.3, callback_receipt_time_s=2.3)]
        gnss = [RawGnssVelocity(0, 1002.25, 2.1, 7.0, 8.0)]
        selected, diagnostic = build_causal_gnss_observations(
            recorded, provenance, gnss, 1000.0
        )
        self.assertEqual(selected[0].velocity_xy_mps, (7.0, 8.0))
        self.assertAlmostEqual(selected[0].source_sample_age_s, 0.1)
        self.assertAlmostEqual(selected[0].release_age_s, 0.05)
        self.assertEqual(diagnostic["future_receipt_usage_count"], 0)

    def test_causal_observation_reuses_latest_record_but_marks_repeat(self) -> None:
        recorded = [input_record(0, 2.2), input_record(1, 2.3)]
        provenance = [
            SimpleNamespace(bag_time_s=1002.3, callback_receipt_time_s=2.3),
            SimpleNamespace(bag_time_s=1002.4, callback_receipt_time_s=2.4),
        ]
        gnss = [RawGnssVelocity(0, 1002.25, 2.1, 1.0, 2.0)]
        _, diagnostic = build_causal_gnss_observations(recorded, provenance, gnss, 1000.0)
        self.assertEqual(diagnostic["selected_input_count"], 2)
        self.assertEqual(diagnostic["repeated_selection_count"], 1)

    def test_raw_source_diagnostic_compares_north_east_at_header_time(self) -> None:
        records = [RawGnssVelocity(0, 1001.1, 1.0, 2.1, 3.2)]
        truth = [
            SimpleNamespace(
                header_time_s=1.0,
                velocity_north_mps=2.0,
                velocity_east_mps=3.0,
            )
        ]
        result = raw_gnss_source_diagnostics(records, truth, 1000.0)
        self.assertEqual(result["paired_truth_count"], 1)
        self.assertAlmostEqual(result["vector_error_mps"]["rmse"], (0.1**2 + 0.2**2) ** 0.5)
        self.assertAlmostEqual(result["release_latency_s"]["mean"], 0.1)

    def test_same_gnss_measurement_updates_only_once(self) -> None:
        observations = {
            0: SelectedGnssObservation(5, (0.5, -0.2), 0.1, 0.0),
            1: SelectedGnssObservation(5, (0.5, -0.2), 0.2, 0.1),
        }
        _, diagnostic = replay_raw_gnss_observed_ca_sources(
            replay_input(),
            [(1.0, STATUS_INITIALIZED), (1.1, STATUS_UPDATED)],
            config(),
            observations,
        )
        self.assertEqual(diagnostic["velocity_update_count"], 1)
        self.assertEqual(diagnostic["unique_gnss_update_count"], 1)
        self.assertEqual(diagnostic["duplicate_suppressed_count"], 1)
        self.assertEqual(diagnostic["duplicate_update_identity_count"], 0)

    def test_new_gnss_measurement_updates_again(self) -> None:
        observations = {
            0: SelectedGnssObservation(5, (0.5, -0.2), 0.1, 0.0),
            1: SelectedGnssObservation(6, (0.6, -0.1), 0.1, 0.0),
        }
        _, diagnostic = replay_raw_gnss_observed_ca_sources(
            replay_input(),
            [(1.0, STATUS_INITIALIZED), (1.1, STATUS_UPDATED)],
            config(),
            observations,
        )
        self.assertEqual(diagnostic["velocity_update_count"], 2)
        self.assertEqual(diagnostic["unique_gnss_update_count"], 2)

    def test_classifies_supported(self) -> None:
        self.assertEqual(classify([episode(True, True), episode(True, True)], True), SUPPORTED)

    def test_classifies_value_quality_insufficient(self) -> None:
        self.assertEqual(
            classify([episode(False, False), episode(False, False)], True),
            VALUE_INSUFFICIENT,
        )

    def test_classifies_timing_or_rate_insufficient(self) -> None:
        self.assertEqual(
            classify([episode(False, True), episode(False, True)], True),
            TIMING_INSUFFICIENT,
        )

    def test_classifies_mixed(self) -> None:
        self.assertEqual(classify([episode(True, True), episode(False, True)], True), MIXED)

    def test_classifies_provenance_failure(self) -> None:
        self.assertEqual(
            classify([episode(True, True), episode(True, True)], False),
            PROVENANCE_FAILURE,
        )


if __name__ == "__main__":
    unittest.main()
