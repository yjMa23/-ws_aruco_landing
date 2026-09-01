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

from diagnose_deck_motion_ideal_deck_velocity_observation_information import (  # noqa: E402
    HIGH_QUALITY_REQUIRED,
    JOINT_SUPPORTED,
    MIXED,
    PATH_NOT_SUFFICIENT,
    PROVENANCE_FAILURE,
    REALISTIC_SUPPORTED,
    VELOCITY_STD_NEAR_EXACT_MPS,
    VELOCITY_STD_REALISTIC_MPS,
    VelocityObservedCAReplay,
    build_ideal_deck_velocity_observations,
    classify,
    replay_velocity_observed_ca_sources,
)
from diagnose_deck_motion_position_innovation_acceleration_information import (  # noqa: E402
    InputRecord,
    STATUS_INITIALIZED,
)
from diagnose_deck_motion_singer_acceleration_model import SingerConfig  # noqa: E402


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


def input_record() -> InputRecord:
    return InputRecord(0, 1.0, (1.0, 2.0, 3.0), (0.1, 0.2, 0.3))


def episode(v0: bool, v1: bool, v2: bool) -> dict:
    return {
        "candidates": {
            "v0": {"material_recovery_pass": v0},
            "v1": {"material_recovery_pass": v1},
            "v2": {"material_recovery_pass": v2},
        }
    }


class IdealDeckVelocityObservationInformationTest(unittest.TestCase):
    def test_fixed_velocity_std_values(self) -> None:
        self.assertEqual(VELOCITY_STD_REALISTIC_MPS, 0.10)
        self.assertEqual(VELOCITY_STD_NEAR_EXACT_MPS, 1.0e-6)

    def test_build_deck_velocity_observation_exact(self) -> None:
        truth = [
            SimpleNamespace(
                header_time_s=1.0,
                velocity_north_mps=2.0,
                velocity_east_mps=3.0,
            )
        ]
        observations, diagnostics = build_ideal_deck_velocity_observations(
            [input_record()], truth
        )
        self.assertEqual(observations[0], (2.0, 3.0))
        self.assertEqual(diagnostics["coverage"], 1.0)

    def test_build_deck_velocity_observation_midpoint(self) -> None:
        truth = [
            SimpleNamespace(header_time_s=0.5, velocity_north_mps=1.0, velocity_east_mps=2.0),
            SimpleNamespace(header_time_s=1.5, velocity_north_mps=3.0, velocity_east_mps=6.0),
        ]
        observations, _ = build_ideal_deck_velocity_observations([input_record()], truth)
        self.assertEqual(observations[0], (2.0, 4.0))

    def test_build_deck_velocity_observation_does_not_extrapolate(self) -> None:
        truth = [
            SimpleNamespace(header_time_s=2.0, velocity_north_mps=1.0, velocity_east_mps=2.0),
            SimpleNamespace(header_time_s=3.0, velocity_north_mps=3.0, velocity_east_mps=6.0),
        ]
        observations, diagnostics = build_ideal_deck_velocity_observations(
            [input_record()], truth
        )
        self.assertEqual(observations, {})
        self.assertEqual(diagnostics["missing_input_count"], 1)

    def test_velocity_update_selects_horizontal_velocity_state(self) -> None:
        replay = VelocityObservedCAReplay(config())
        replay.initialize(input_record())
        before_position = replay.state[:3].copy()
        before_acceleration = replay.state[6:9].copy()
        replay.apply_horizontal_velocity_measurement((4.0, 5.0), 1.0e-6)
        np.testing.assert_allclose(replay.state[:3], before_position, rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(replay.state[6:9], before_acceleration, rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(replay.state[3:5], np.asarray([4.0, 5.0]), rtol=0.0, atol=1e-9)

    def test_velocity_update_is_same_sample_without_propagation(self) -> None:
        replay = VelocityObservedCAReplay(config())
        replay.initialize(input_record())
        before_time = replay.state_time_s
        replay.apply_horizontal_velocity_measurement((0.4, 0.5), 0.10)
        self.assertEqual(replay.state_time_s, before_time)
        self.assertEqual(replay.velocity_update_count, 1)

    def test_joseph_velocity_update_keeps_covariance_finite_symmetric(self) -> None:
        replay = VelocityObservedCAReplay(config())
        replay.initialize(input_record())
        replay.apply_horizontal_velocity_measurement((0.4, 0.5), 0.10)
        self.assertTrue(np.isfinite(replay.covariance).all())
        np.testing.assert_allclose(replay.covariance, replay.covariance.T, rtol=0.0, atol=1e-14)

    def test_initialized_sample_gets_velocity_update(self) -> None:
        replay_input = (
            "INPUT 1 0 1 2 3 1 0 0 0 0.1 0.2 0.3\n"
            "PREDICT 0 1\n"
        )
        _, diagnostics = replay_velocity_observed_ca_sources(
            replay_input,
            [(1.0, STATUS_INITIALIZED)],
            config(),
            {0: (0.4, 0.5)},
            0.10,
        )
        self.assertEqual(diagnostics["velocity_update_count"], 1)
        self.assertEqual(diagnostics["missing_velocity_observation_count"], 0)

    def test_rejected_sample_does_not_get_velocity_update(self) -> None:
        replay_input = (
            "INPUT 1 0 1 2 3 1 0 0 0 0.1 0.2 0.3\n"
            "PREDICT 0 1\n"
        )
        _, diagnostics = replay_velocity_observed_ca_sources(
            replay_input,
            [(1.0, 4)],
            config(),
            {0: (0.4, 0.5)},
            0.10,
        )
        self.assertEqual(diagnostics["velocity_update_count"], 0)
        self.assertEqual(diagnostics["rejected_input_without_velocity_update_count"], 1)

    def test_classification_realistic_supported(self) -> None:
        self.assertEqual(
            classify([episode(True, True, True), episode(True, True, True)], True),
            REALISTIC_SUPPORTED,
        )

    def test_classification_joint_and_high_quality(self) -> None:
        self.assertEqual(
            classify([episode(False, True, True), episode(False, True, True)], True),
            JOINT_SUPPORTED,
        )
        self.assertEqual(
            classify([episode(False, False, True), episode(False, False, True)], True),
            HIGH_QUALITY_REQUIRED,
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
