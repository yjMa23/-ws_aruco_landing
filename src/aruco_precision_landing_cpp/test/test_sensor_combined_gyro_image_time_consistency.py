#!/usr/bin/env python3
from __future__ import annotations

import inspect
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import diagnose_sensor_combined_gyro_image_time_consistency as subject  # noqa: E402


def anchor(px4_us: int, mapped_s: float) -> subject.TimingAnchor:
    return subject.TimingAnchor(px4_us, mapped_s)


def native(end_us: float, dt_us: int = 4000, calibration: int = 1) -> subject.NativeGyroInterval:
    return subject.NativeGyroInterval(end_us - dt_us, end_us, dt_us, calibration)


def window(*times: float):
    return SimpleNamespace(frames=tuple(SimpleNamespace(sample_time_s=value) for value in times))


class SensorCombinedGyroImageTimeConsistencyTest(unittest.TestCase):
    def test_identical_duplicate_anchor_is_deduplicated(self) -> None:
        values = subject.deduplicate_timing_anchors([anchor(1000, 1.0), anchor(1000, 1.0)])
        self.assertEqual(values, [anchor(1000, 1.0)])

    def test_conflicting_duplicate_anchor_fails(self) -> None:
        with self.assertRaises(ValueError):
            subject.deduplicate_timing_anchors([anchor(1000, 1.0), anchor(1000, 1.1)])

    def test_px4_to_ros_uses_latest_prior_anchor(self) -> None:
        anchors = [anchor(1000, 10.0), anchor(2000, 20.0)]
        mapped = subject.map_px4_timestamp_to_ros_time(2500, anchors)
        self.assertIsNotNone(mapped)
        self.assertAlmostEqual(mapped[0], 20.0005)
        self.assertEqual(mapped[1], 1)

    def test_ros_to_px4_uses_latest_prior_anchor(self) -> None:
        anchors = [anchor(1000, 10.0), anchor(2000, 20.0)]
        mapped = subject.map_ros_query_to_px4_timestamp(20.0005, anchors)
        self.assertIsNotNone(mapped)
        self.assertAlmostEqual(mapped[0], 2500.0)
        self.assertEqual(mapped[1], 1)

    def test_no_future_anchor_is_used(self) -> None:
        anchors = [anchor(1000, 10.0), anchor(2000, 20.0)]
        self.assertIsNone(subject.map_ros_query_to_px4_timestamp(9.9, anchors))
        mapped = subject.map_ros_query_to_px4_timestamp(19.9, anchors)
        self.assertEqual(mapped[1], 0)

    def test_native_adjacent_intervals_are_continuous(self) -> None:
        stats = subject.interval_gap_statistics_native([native(4000), native(8000), native(12000)])
        self.assertEqual(stats["positive_gap_count"], 0)
        self.assertEqual(stats["continuous_within_tolerance_count"], 2)

    def test_native_missing_interval_is_detected(self) -> None:
        stats = subject.interval_gap_statistics_native([native(4000), native(12000)])
        self.assertEqual(stats["positive_gap_count"], 1)
        self.assertAlmostEqual(stats["positive_gap_us"]["max"], 4000.0)

    def test_anchor_offset_jump_creates_mapped_gap_only(self) -> None:
        intervals = [native(4000), native(8000)]
        anchors = [anchor(0, 0.0), anchor(8000, 0.009)]
        mapped, missing = subject.build_independently_mapped_intervals(intervals, anchors)
        self.assertEqual(missing, 0)
        stats = subject.interval_gap_statistics_mapped(mapped)
        self.assertEqual(stats["positive_gap_count"], 1)
        self.assertEqual(stats["anchor_jump_attribution_count"], 1)
        self.assertEqual(stats["native_gap_attribution_count"], 0)

    def test_negative_anchor_offset_jump_creates_overlap(self) -> None:
        intervals = [native(4000), native(8000)]
        anchors = [anchor(0, 0.001), anchor(8000, 0.008)]
        mapped, _missing = subject.build_independently_mapped_intervals(intervals, anchors)
        stats = subject.interval_gap_statistics_mapped(mapped)
        self.assertEqual(stats["overlap_count"], 1)

    def test_two_microsecond_gap_is_within_boundary(self) -> None:
        first = subject.NativeGyroInterval(0.0, 4000.0, 4000, 1)
        second = subject.NativeGyroInterval(4002.0, 8002.0, 4000, 1)
        stats = subject.interval_gap_statistics_native([first, second])
        self.assertEqual(stats["positive_gap_count"], 0)
        self.assertEqual(stats["continuous_within_tolerance_count"], 1)

    def test_calibration_transition_rejects_query(self) -> None:
        intervals = [native(4000, calibration=1), native(8000, calibration=2)]
        supported, reason = subject.continuous_native_support(intervals, 0.0, 8000.0)
        self.assertFalse(supported)
        self.assertEqual(reason, "calibration_change")

    def test_missing_query_timing_support_rejects_window(self) -> None:
        stats = subject.query_native_coverage(
            [window(0.5, 1.0)],
            [anchor(1000, 1.0)],
            [native(1000), native(5000)],
        )
        self.assertEqual(stats["mapping_failed_window_count"], 1)
        self.assertEqual(stats["native_supported_window_count"], 0)

    def test_continuous_native_query_coverage_passes(self) -> None:
        anchors = [anchor(1000, 1.0)]
        intervals = [
            subject.NativeGyroInterval(1000.0 + index * 4000.0, 5000.0 + index * 4000.0, 4000, 1)
            for index in range(5)
        ]
        stats = subject.query_native_coverage([window(1.0, 1.008, 1.016)], anchors, intervals)
        self.assertEqual(stats["native_supported_window_count"], 1)
        self.assertEqual(stats["native_window_coverage"], 1.0)

    def test_incomplete_native_support_fails(self) -> None:
        anchors = [anchor(1000, 1.0)]
        intervals = [
            subject.NativeGyroInterval(1000.0, 5000.0, 4000, 1),
            subject.NativeGyroInterval(9000.0, 13000.0, 4000, 1),
        ]
        stats = subject.query_native_coverage([window(1.0, 1.012)], anchors, intervals)
        self.assertEqual(stats["native_support_gap_window_count"], 1)

    def test_mapping_coverage_boundary(self) -> None:
        self.assertEqual(
            subject.classify_time_consistency(True, 1.0, subject.MIN_MAPPING_COVERAGE, 0.0, 1.0),
            subject.ANCHOR_MAPPING_DOMINANT,
        )

    def test_native_window_coverage_boundary(self) -> None:
        self.assertEqual(
            subject.classify_time_consistency(True, subject.MIN_NATIVE_WINDOW_COVERAGE, 1.0, 0.0, 1.0),
            subject.ANCHOR_MAPPING_DOMINANT,
        )

    def test_native_gap_dominance_boundary(self) -> None:
        self.assertEqual(
            subject.classify_time_consistency(True, 0.5, 1.0, subject.DOMINANCE_FRACTION, 0.2),
            subject.NATIVE_STREAM_GAP_DOMINANT,
        )

    def test_anchor_jump_dominance_boundary(self) -> None:
        self.assertEqual(
            subject.classify_time_consistency(True, 1.0, 1.0, 0.2, subject.DOMINANCE_FRACTION),
            subject.ANCHOR_MAPPING_DOMINANT,
        )

    def test_mixed_supported_classification(self) -> None:
        self.assertEqual(
            subject.classify_time_consistency(True, 1.0, 1.0, 0.5, 0.5),
            subject.NATIVE_QUERY_MIXED,
        )

    def test_provenance_invalid_has_precedence(self) -> None:
        self.assertEqual(
            subject.classify_time_consistency(False, 1.0, 1.0, 0.0, 1.0),
            subject.PROVENANCE_INVALID,
        )

    def test_unresolved_when_native_coverage_fails_without_native_gap_dominance(self) -> None:
        self.assertEqual(
            subject.classify_time_consistency(True, 0.5, 1.0, 0.5, 0.5),
            subject.UNRESOLVED,
        )

    def test_evaluator_has_no_ground_truth_or_ca_calls(self) -> None:
        text = inspect.getsource(subject.evaluate)
        self.assertNotIn("load_pose_oracles", text)
        self.assertNotIn("load_deck_truth", text)
        self.assertNotIn("solve_runtime_windows", text)
        self.assertNotIn("score_branch", text)

    def test_cli_has_no_heldout_reference(self) -> None:
        text = (SCRIPTS / "diagnose_sensor_combined_gyro_image_time_consistency.py").read_text(encoding="utf-8")
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)


if __name__ == "__main__":
    unittest.main()
