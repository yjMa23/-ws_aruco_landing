#!/usr/bin/env python3

import importlib.util
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / "scripts"
sys.path.insert(0, str(SCRIPTS))
SCRIPT = SCRIPTS / "evaluate_dynamic_landing_window_truth_gate.py"
spec = importlib.util.spec_from_file_location("dynamic_landing_window_truth_gate", SCRIPT)
module = importlib.util.module_from_spec(spec)
assert spec.loader is not None
sys.modules[spec.name] = module
spec.loader.exec_module(module)
TruthSample = module.TruthSample
truth_history_passes = module.truth_history_passes

from dynamic_physical_truth import (  # noqa: E402
    PhysicalDeckTruth,
    PhysicalUavTruth,
    physical_relative_truth,
    with_uav_finite_difference_velocity,
)


class DynamicLandingWindowTruthGateTest(unittest.TestCase):
    def safe_history(self):
        return [TruthSample(index * 0.05, 0.10, 0.10) for index in range(21)]

    def test_full_safe_one_second_history_passes(self):
        passed, metrics = truth_history_passes(self.safe_history())
        self.assertTrue(passed)
        self.assertIsNone(metrics["failure"])
        self.assertAlmostEqual(metrics["history_span_s"], 1.0)

    def test_short_history_fails(self):
        passed, metrics = truth_history_passes(self.safe_history()[4:])
        self.assertFalse(passed)
        self.assertEqual(metrics["failure"], "insufficient_truth_history")

    def test_single_horizontal_error_violation_fails(self):
        samples = self.safe_history()
        samples[10] = TruthSample(samples[10].time_s, 0.151, 0.10)
        passed, metrics = truth_history_passes(samples)
        self.assertFalse(passed)
        self.assertEqual(metrics["failure"], "gt_horizontal_error_exceeded")

    def test_single_relative_speed_violation_fails(self):
        samples = self.safe_history()
        samples[10] = TruthSample(samples[10].time_s, 0.10, 0.151)
        passed, metrics = truth_history_passes(samples)
        self.assertFalse(passed)
        self.assertEqual(metrics["failure"], "gt_relative_speed_exceeded")

    def test_exact_thresholds_pass(self):
        samples = [TruthSample(index * 0.05, 0.15, 0.15) for index in range(21)]
        passed, _ = truth_history_passes(samples)
        self.assertTrue(passed)

    def test_uav_velocity_uses_simulation_header_time_not_receipt_jitter(self):
        raw = [
            (100.00, 0.0, 0.0, 0.0),
            (100.17, 0.1, 0.2, -0.1),
            (100.21, 0.2, 0.4, -0.2),
        ]
        samples = with_uav_finite_difference_velocity(raw)
        self.assertEqual(len(samples), 3)
        for sample in samples:
            self.assertAlmostEqual(sample.velocity_east_mps, 2.0, places=9)
            self.assertAlmostEqual(sample.velocity_north_mps, -1.0, places=9)

    def test_physical_relative_truth_ignores_common_mode_position_offset(self):
        deck = [
            PhysicalDeckTruth(10.0, 1.0, 2.0, 3.0, 0.4, -0.2),
            PhysicalDeckTruth(11.0, 2.0, 3.0, 4.0, 0.4, -0.2),
        ]
        uav = [
            PhysicalUavTruth(10.0, 1.0, 1.9, 2.9, 0.3, -0.1),
            PhysicalUavTruth(11.0, 2.0, 2.9, 3.9, 0.3, -0.1),
        ]
        shifted_deck = [
            PhysicalDeckTruth(
                item.receipt_time_s,
                item.header_time_s,
                item.east_m + 123.0,
                item.north_m - 57.0,
                item.velocity_north_mps,
                item.velocity_east_mps,
            )
            for item in deck
        ]
        shifted_uav = [
            PhysicalUavTruth(
                item.receipt_time_s,
                item.header_time_s,
                item.east_m + 123.0,
                item.north_m - 57.0,
                item.velocity_north_mps,
                item.velocity_east_mps,
            )
            for item in uav
        ]
        original = physical_relative_truth(deck, uav, 10.5)
        shifted = physical_relative_truth(shifted_deck, shifted_uav, 10.5)
        self.assertIsNotNone(original)
        self.assertIsNotNone(shifted)
        self.assertAlmostEqual(original.horizontal_error_m, shifted.horizontal_error_m, places=12)
        self.assertAlmostEqual(original.relative_speed_mps, shifted.relative_speed_mps, places=12)


if __name__ == "__main__":
    unittest.main(verbosity=2)
