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
from diagnose_deck_motion_uav_origin_input_consistency import (  # noqa: E402
    HIGH_BANDWIDTH_SUPPORTED,
    JOINT_SUPPORTED,
    MIXED,
    ORIGIN_DOMINANT,
    PATH_NOT_SUFFICIENT,
    PROVENANCE_FAILURE,
    HeaderVelocityXY,
    classify,
    compose_replacements,
    displacement_consistency_diagnostics,
    interpolate_header_velocity_xy,
    replace_horizontal_uav_velocity,
)


def record(index: int, time_s: float, position=(1.0, 2.0, 3.0), velocity=(0.1, 0.2, 0.3)) -> InputRecord:
    return InputRecord(index, time_s, position, velocity)


def episode(u0: bool, u1: bool, u2: bool) -> dict:
    return {
        "candidates": {
            "u0": {"material_recovery_pass": u0},
            "u1": {"material_recovery_pass": u1},
            "u2": {"material_recovery_pass": u2},
        }
    }


class UavOriginInputConsistencyTest(unittest.TestCase):
    def test_velocity_interpolation_exact(self) -> None:
        samples = [HeaderVelocityXY(1.0, 2.0, 3.0), HeaderVelocityXY(2.0, 4.0, 7.0)]
        self.assertEqual(interpolate_header_velocity_xy(samples, 1.0), (2.0, 3.0))

    def test_velocity_interpolation_midpoint(self) -> None:
        samples = [HeaderVelocityXY(1.0, 2.0, 3.0), HeaderVelocityXY(2.0, 4.0, 7.0)]
        self.assertEqual(interpolate_header_velocity_xy(samples, 1.5), (3.0, 5.0))

    def test_velocity_interpolation_rejects_extrapolation(self) -> None:
        samples = [HeaderVelocityXY(1.0, 2.0, 3.0), HeaderVelocityXY(2.0, 4.0, 7.0)]
        self.assertIsNone(interpolate_header_velocity_xy(samples, 0.9))
        self.assertIsNone(interpolate_header_velocity_xy(samples, 2.1))

    def test_velocity_replacement_changes_only_horizontal_uav_velocity(self) -> None:
        original = record(3, 4.5)
        changed = replace_horizontal_uav_velocity(original, (7.0, 8.0))
        self.assertEqual(changed.position_ned_m, original.position_ned_m)
        self.assertEqual(changed.uav_velocity_ned_mps, (7.0, 8.0, 0.3))
        self.assertEqual(changed.sample_time_s, original.sample_time_s)

    def test_compose_u0_keeps_recorded_position(self) -> None:
        original = record(0, 1.0)
        velocity = replace_horizontal_uav_velocity(original, (9.0, 10.0))
        composed = compose_replacements([original], None, {0: velocity})[0]
        self.assertEqual(composed.position_ned_m, original.position_ned_m)
        self.assertEqual(composed.uav_velocity_ned_mps, (9.0, 10.0, 0.3))

    def test_compose_u1_combines_ideal_position_and_velocity(self) -> None:
        original = record(0, 1.0)
        position = record(0, 1.0, position=(5.0, 6.0, 3.0))
        velocity = replace_horizontal_uav_velocity(original, (9.0, 10.0))
        composed = compose_replacements([original], {0: position}, {0: velocity})[0]
        self.assertEqual(composed.position_ned_m, (5.0, 6.0, 3.0))
        self.assertEqual(composed.uav_velocity_ned_mps, (9.0, 10.0, 0.3))

    def test_initialization_input_is_replaced_too(self) -> None:
        original = record(0, 1.0)
        velocity = replace_horizontal_uav_velocity(original, (2.0, 3.0))
        composed = compose_replacements([original], None, {0: velocity})[0]
        self.assertEqual(composed.index, 0)
        self.assertEqual(composed.uav_velocity_ned_mps[:2], (2.0, 3.0))

    def test_displacement_consistency_ideal_origin_is_exact_for_linear_motion(self) -> None:
        inputs = [
            record(0, 1.0, velocity=(0.5, 0.0, 0.0)),
            record(1, 2.0, velocity=(0.5, 0.0, 0.0)),
        ]
        statuses = [(1.0, STATUS_INITIALIZED), (2.0, STATUS_UPDATED)]
        deck = [
            SimpleNamespace(header_time_s=1.0, north_m=2.0, east_m=0.0),
            SimpleNamespace(header_time_s=2.0, north_m=3.0, east_m=0.0),
        ]
        uav = [
            SimpleNamespace(
                header_time_s=1.0,
                north_m=1.0,
                east_m=0.0,
                velocity_north_mps=1.0,
                velocity_east_mps=0.0,
            ),
            SimpleNamespace(
                header_time_s=2.0,
                north_m=2.0,
                east_m=0.0,
                velocity_north_mps=1.0,
                velocity_east_mps=0.0,
            ),
        ]
        ideal_velocity = {
            0: replace_horizontal_uav_velocity(inputs[0], (1.0, 0.0)),
            1: replace_horizontal_uav_velocity(inputs[1], (1.0, 0.0)),
        }
        result = displacement_consistency_diagnostics(inputs, statuses, deck, uav, ideal_velocity)
        self.assertEqual(result["accepted_interval_count"], 1)
        self.assertEqual(result["invalid_interval_count"], 0)
        self.assertAlmostEqual(
            result["ideal_trapezoid_uav_displacement_minus_gt_m"]["vector_error"]["max"],
            0.0,
        )
        self.assertAlmostEqual(
            result["ideal_relative_plus_ideal_origin_implied_deck_minus_gt_m"]["vector_error"]["max"],
            0.0,
        )
        self.assertAlmostEqual(
            result["recorded_trapezoid_uav_displacement_minus_gt_m"]["vector_error"]["max"],
            0.5,
        )

    def test_classification_origin_dominant_has_priority(self) -> None:
        self.assertEqual(
            classify([episode(True, True, True), episode(True, True, True)], True),
            ORIGIN_DOMINANT,
        )

    def test_classification_joint_supported(self) -> None:
        self.assertEqual(
            classify([episode(False, True, True), episode(False, True, True)], True),
            JOINT_SUPPORTED,
        )

    def test_classification_high_bandwidth_supported(self) -> None:
        self.assertEqual(
            classify([episode(False, False, True), episode(False, False, True)], True),
            HIGH_BANDWIDTH_SUPPORTED,
        )

    def test_classification_not_sufficient_mixed_and_provenance(self) -> None:
        self.assertEqual(
            classify([episode(False, False, False), episode(False, False, False)], True),
            PATH_NOT_SUFFICIENT,
        )
        self.assertEqual(
            classify([episode(False, False, True), episode(False, False, False)], True),
            MIXED,
        )
        self.assertEqual(
            classify([episode(True, True, True), episode(True, True, True)], False),
            PROVENANCE_FAILURE,
        )


if __name__ == "__main__":
    unittest.main()
