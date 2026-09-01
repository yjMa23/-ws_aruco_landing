#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_velocity_assisted_acceleration_observer import (  # noqa: E402
    AxisVelocityAssistedObserver,
    MIXED,
    NOT_SUPPORTED,
    PROVENANCE_FAILURE,
    SUPPORTED,
    classify,
    parse_kinematic_source_output,
    validate_episode_dirs,
    white_jerk_velocity_acceleration_q,
)


class DeckMotionVelocityAssistedAccelerationObserverTest(unittest.TestCase):
    def test_white_jerk_q_matches_closed_form(self) -> None:
        dt = 0.2
        sigma = 1.5
        expected = sigma**2 * np.array(
            [[dt**3 / 3.0, dt**2 / 2.0], [dt**2 / 2.0, dt]], dtype=float
        )
        np.testing.assert_allclose(white_jerk_velocity_acceleration_q(dt, sigma), expected)

    def test_velocity_measurement_updates_acceleration_through_cross_covariance(self) -> None:
        observer = AxisVelocityAssistedObserver(1.0, 1.0)
        first = observer.step(0.0, True, 0.0, 0.01, 1.0)
        self.assertIsNotNone(first)
        assert first is not None
        self.assertAlmostEqual(first[0], 1.0)
        second = observer.step(0.1, True, 0.25, 0.01, 1.0)
        self.assertIsNotNone(second)
        assert second is not None
        self.assertGreater(second[0], 1.0)
        self.assertGreater(second[1], 0.0)
        self.assertGreater(second[2], 0.0)

    def test_constant_acceleration_velocity_sequence_converges(self) -> None:
        observer = AxisVelocityAssistedObserver(1.0, 1.0)
        acceleration = 0.6
        result = None
        for index in range(41):
            time_s = 0.05 * index
            velocity = acceleration * time_s
            result = observer.step(time_s, True, velocity, 1.0e-4, 0.0)
        self.assertIsNotNone(result)
        assert result is not None
        self.assertAlmostEqual(result[0], acceleration, delta=0.03)

    def test_repeated_sample_time_does_not_reuse_measurement(self) -> None:
        observer = AxisVelocityAssistedObserver(1.0, 1.0)
        observer.step(1.0, True, 1.0, 0.1, 0.2)
        before_state = observer.state.copy()
        repeated = observer.step(1.0, True, 100.0, 0.1, 0.2)
        self.assertIsNotNone(repeated)
        np.testing.assert_array_equal(observer.state, before_state)
        assert repeated is not None
        self.assertFalse(repeated[3])

    def test_kinematic_parser_accepts_valid_record_and_rejects_malformed(self) -> None:
        parsed = parse_kinematic_source_output(
            "K\t7\t1\t12.5\t1\t0.1\t0.2\t0.3\t0.01\t0.02\t0.03\n"
        )
        self.assertTrue(parsed[7].valid)
        self.assertEqual(parsed[7].fitted_velocity_ned_mps, (0.1, 0.2, 0.3))
        self.assertEqual(parsed[7].fitted_velocity_variance_ned_mps2, (0.01, 0.02, 0.03))
        with self.assertRaises(RuntimeError):
            parse_kinematic_source_output("K\t7\t1\t12.5\t1\t0.1\n")
        with self.assertRaises(RuntimeError):
            parse_kinematic_source_output(
                "K\t7\t1\t12.5\t1\t0.1\t0.2\t0.3\t-0.01\t0.02\t0.03\n"
            )

    def test_classification_is_frozen(self) -> None:
        passed = [{"promotion_pass": True}, {"promotion_pass": True}]
        failed = [{"promotion_pass": False}, {"promotion_pass": False}]
        mixed = [{"promotion_pass": True}, {"promotion_pass": False}]
        self.assertEqual(classify(passed, True), SUPPORTED)
        self.assertEqual(classify(failed, True), NOT_SUPPORTED)
        self.assertEqual(classify(mixed, True), MIXED)
        self.assertEqual(classify(passed, False), PROVENANCE_FAILURE)

    def test_invalid_episode_set_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            validate_episode_dirs([Path("combined_s1_control"), Path("invalid")])


if __name__ == "__main__":
    unittest.main()
