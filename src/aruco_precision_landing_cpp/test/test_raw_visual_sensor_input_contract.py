#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from validate_raw_visual_evidence_capture import stamp_sequence_diagnostics  # noqa: E402
from validate_raw_visual_sensor_input_contract import (  # noqa: E402
    FAIL,
    PASS,
    VEHICLE_ODOMETRY_TOPIC,
    classify_sensor_input_contract,
)


def sequence(rate_hz: float = 30.0, count: int = 60) -> dict:
    return stamp_sequence_diagnostics([1.0 + i / rate_hz for i in range(count)])


def nominal_inputs() -> tuple[dict, dict, dict, dict, dict, dict, dict]:
    return (
        sequence(),
        sequence(),
        {"coverage": 1.0},
        {VEHICLE_ODOMETRY_TOPIC: 100, "/aruco/debug_image": 0, "/aruco/pose": 0},
        {"detector_config": True, "controller_config": True},
        {
            "git_dirty": False,
            "safety_passed": True,
            "planar_board_passed": True,
            "dynamic_landing_window_truth_gate_passed": True,
        },
        {"counts": {"descent_state": 0, "contact": 0, "nav_land": 0, "disarm": 0}},
    )


class RawVisualSensorInputContractTest(unittest.TestCase):
    def classify(self, values: tuple[dict, dict, dict, dict, dict, dict, dict]) -> tuple[str, dict]:
        return classify_sensor_input_contract(*values)

    def test_complete_contract_passes(self) -> None:
        conclusion, gates = self.classify(nominal_inputs())
        self.assertEqual(conclusion, PASS)
        self.assertTrue(all(gates.values()))

    def test_debug_diagnostics_are_not_required(self) -> None:
        values = nominal_inputs()
        values[3]["/aruco/debug_image"] = 0
        values[3]["/aruco/pose"] = 0
        conclusion, _ = self.classify(values)
        self.assertEqual(conclusion, PASS)

    def test_low_debug_count_does_not_change_contract(self) -> None:
        values = nominal_inputs()
        values[3]["/aruco/debug_image"] = 1
        conclusion, _ = self.classify(values)
        self.assertEqual(conclusion, PASS)

    def test_raw_image_sequence_failure(self) -> None:
        values = list(nominal_inputs())
        values[0] = stamp_sequence_diagnostics([1.0, 1.2, 1.1])
        conclusion, _ = self.classify(tuple(values))
        self.assertEqual(conclusion, FAIL)

    def test_raw_image_rate_failure(self) -> None:
        values = list(nominal_inputs())
        values[0] = sequence(19.0)
        conclusion, _ = self.classify(tuple(values))
        self.assertEqual(conclusion, FAIL)

    def test_camera_info_pairing_failure(self) -> None:
        values = list(nominal_inputs())
        values[2] = {"coverage": 0.989}
        conclusion, _ = self.classify(tuple(values))
        self.assertEqual(conclusion, FAIL)

    def test_vehicle_odometry_missing_fails(self) -> None:
        values = nominal_inputs()
        values[3][VEHICLE_ODOMETRY_TOPIC] = 0
        conclusion, _ = self.classify(values)
        self.assertEqual(conclusion, FAIL)

    def test_missing_detector_config_fails(self) -> None:
        values = nominal_inputs()
        values[4]["detector_config"] = False
        conclusion, _ = self.classify(values)
        self.assertEqual(conclusion, FAIL)

    def test_missing_controller_config_fails(self) -> None:
        values = nominal_inputs()
        values[4]["controller_config"] = False
        conclusion, _ = self.classify(values)
        self.assertEqual(conclusion, FAIL)

    def test_dirty_manifest_fails(self) -> None:
        values = nominal_inputs()
        values[5]["git_dirty"] = True
        conclusion, _ = self.classify(values)
        self.assertEqual(conclusion, FAIL)

    def test_each_existing_safety_gate_is_mandatory(self) -> None:
        for key in (
            "safety_passed",
            "planar_board_passed",
            "dynamic_landing_window_truth_gate_passed",
        ):
            with self.subTest(key=key):
                values = nominal_inputs()
                values[5][key] = False
                conclusion, _ = self.classify(values)
                self.assertEqual(conclusion, FAIL)

    def test_each_prohibited_action_count_must_be_zero(self) -> None:
        for key in ("descent_state", "contact", "nav_land", "disarm"):
            with self.subTest(key=key):
                values = nominal_inputs()
                values[6]["counts"][key] = 1
                conclusion, _ = self.classify(values)
                self.assertEqual(conclusion, FAIL)

    def test_missing_prohibited_action_count_fails_closed(self) -> None:
        values = nominal_inputs()
        del values[6]["counts"]["contact"]
        conclusion, _ = self.classify(values)
        self.assertEqual(conclusion, FAIL)


if __name__ == "__main__":
    unittest.main()
