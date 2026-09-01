#!/usr/bin/env python3
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_position_innovation_acceleration_information import (  # noqa: E402
    STATUS_INITIALIZED,
    STATUS_UPDATED,
    InputRecord,
)
from diagnose_deck_motion_singer_acceleration_model import (  # noqa: E402
    MIXED,
    NOT_SUPPORTED,
    PROVENANCE_FAILURE,
    SUPPORTED,
    SingerConfig,
    SingerTranslationReplay,
    assemble_xyz,
    classify,
    constant_acceleration_axis_matrices,
    singer_axis_matrices,
)


class DeckMotionSingerAccelerationModelTest(unittest.TestCase):
    @staticmethod
    def config(maximum_sample_dt_s: float = 0.04) -> SingerConfig:
        return SingerConfig(
            jerk_std_mps3=1.0,
            measurement_horizontal_std_m=0.08,
            measurement_vertical_std_m=0.12,
            initial_position_std_m=0.20,
            initial_velocity_std_mps=0.50,
            initial_acceleration_std_mps2=1.0,
            maximum_sample_dt_s=maximum_sample_dt_s,
        )

    @staticmethod
    def input_record(
        index: int,
        time_s: float,
        position: tuple[float, float, float],
        uav_velocity: tuple[float, float, float],
    ) -> InputRecord:
        return InputRecord(index, time_s, position, uav_velocity)

    def test_rejects_invalid_discretization_inputs(self) -> None:
        with self.assertRaises(ValueError):
            singer_axis_matrices(-0.1, 1.0, 1.0)
        with self.assertRaises(ValueError):
            singer_axis_matrices(0.1, 0.0, 1.0)
        with self.assertRaises(ValueError):
            singer_axis_matrices(0.1, 1.0, 0.0)

    def test_zero_dt_is_identity_with_zero_process_noise(self) -> None:
        transition, covariance = singer_axis_matrices(0.0, 0.5, 1.0)
        self.assertTrue(np.allclose(transition, np.eye(3), atol=0.0, rtol=0.0))
        self.assertTrue(np.allclose(covariance, np.zeros((3, 3)), atol=0.0, rtol=0.0))

    def test_transition_matches_analytic_singer_solution(self) -> None:
        dt_s = 0.2
        tau_s = 0.5
        transition, _ = singer_axis_matrices(dt_s, tau_s, 1.0)
        lam = 1.0 / tau_s
        phi = math.exp(-lam * dt_s)
        expected = np.asarray(
            [
                [1.0, dt_s, dt_s / lam - (1.0 - phi) / (lam * lam)],
                [0.0, 1.0, (1.0 - phi) / lam],
                [0.0, 0.0, phi],
            ],
            dtype=float,
        )
        self.assertLess(float(np.max(np.abs(transition - expected))), 1.0e-12)

    def test_van_loan_covariance_is_symmetric_and_ca_limit_matches(self) -> None:
        _, covariance = singer_axis_matrices(0.05, 0.5, 1.0)
        self.assertLess(float(np.max(np.abs(covariance - covariance.T))), 1.0e-14)
        self.assertTrue((np.diag(covariance) >= 0.0).all())

        transition, covariance = singer_axis_matrices(0.05, 1.0e8, 1.0)
        ca_transition, ca_covariance = constant_acceleration_axis_matrices(0.05, 1.0)
        self.assertLess(float(np.max(np.abs(transition - ca_transition))), 1.0e-8)
        self.assertLess(float(np.max(np.abs(covariance - ca_covariance))), 1.0e-9)

    def test_assembles_axis_matrix_in_pva_state_layout(self) -> None:
        axis = np.asarray(
            [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]], dtype=float
        )
        assembled = assemble_xyz(axis)
        for coordinate in range(3):
            indices = [coordinate, 3 + coordinate, 6 + coordinate]
            self.assertTrue(np.array_equal(assembled[np.ix_(indices, indices)], axis))
        self.assertEqual(int(np.count_nonzero(assembled)), 27)

    def test_uav_trapezoidal_displacement_is_applied_once_per_full_interval(self) -> None:
        replay = SingerTranslationReplay(self.config(maximum_sample_dt_s=0.04), tau_s=1.0)
        initial = self.input_record(0, 1.0, (10.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        replay.process(initial, STATUS_INITIALIZED)

        # With a0=0, deck mean position advances +0.1 m over 0.1 s. The UAV origin
        # trapezoid advances 0.2 m, so the relative prior is exactly 9.9 m.
        update = self.input_record(1, 1.1, (9.9, 0.0, 0.0), (3.0, 0.0, 0.0))
        replay.process(update, STATUS_UPDATED)
        self.assertAlmostEqual(float(replay.state[0]), 9.9, places=11)
        self.assertAlmostEqual(float(replay.nis_values[-1]), 0.0, places=11)
        self.assertAlmostEqual(replay.state_time_s, 1.1, places=12)

    def test_production_status_drives_measurement_acceptance(self) -> None:
        replay = SingerTranslationReplay(self.config(), tau_s=1.0)
        initial = self.input_record(0, 1.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        replay.process(initial, STATUS_INITIALIZED)
        update = self.input_record(1, 1.05, (100.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        replay.process(update, STATUS_UPDATED)
        self.assertGreater(replay.nis_values[-1], 1.0e3)
        self.assertGreater(float(replay.state[0]), 1.0)
        self.assertEqual(replay.updated_count, 1)

        state_before = replay.state.copy()
        time_before = replay.state_time_s
        rejected = self.input_record(2, 1.10, (-100.0, 0.0, 0.0), (5.0, 0.0, 0.0))
        replay.process(rejected, 5)
        self.assertTrue(np.array_equal(replay.state, state_before))
        self.assertEqual(replay.state_time_s, time_before)
        self.assertEqual(replay.rejected_count, 1)

    @staticmethod
    def episode(local_pass_by_tau: dict[str, bool]) -> dict[str, object]:
        candidates: dict[str, object] = {}
        for key, passed in local_pass_by_tau.items():
            candidates[key] = {
                "local_pass": passed,
                "current_rmse_to_k0_ratio": 0.7 if passed else 0.9,
                "best_lag_s": 0.10 if passed else 0.20,
            }
        return {"candidates": candidates}

    def test_classification_selects_shared_tau_with_pre_registered_ranking(self) -> None:
        first = self.episode({"0.25": False, "0.50": True, "1.00": True, "2.00": False, "4.00": False})
        second = self.episode({"0.25": False, "0.50": True, "1.00": True, "2.00": False, "4.00": False})
        # Make 1.00 s worse in the worst-episode RMSE ranking.
        second["candidates"]["1.00"]["current_rmse_to_k0_ratio"] = 0.75  # type: ignore[index]
        conclusion, selected, shared = classify([first, second], True)
        self.assertEqual(conclusion, SUPPORTED)
        self.assertEqual(selected, 0.50)
        self.assertEqual(shared, [0.50, 1.00])

    def test_classification_distinguishes_mixed_not_supported_and_provenance(self) -> None:
        first = self.episode({"0.25": True, "0.50": False, "1.00": False, "2.00": False, "4.00": False})
        second = self.episode({"0.25": False, "0.50": True, "1.00": False, "2.00": False, "4.00": False})
        self.assertEqual(classify([first, second], True)[0], MIXED)

        none = self.episode({"0.25": False, "0.50": False, "1.00": False, "2.00": False, "4.00": False})
        self.assertEqual(classify([none, none], True)[0], NOT_SUPPORTED)
        self.assertEqual(classify([first, first], False)[0], PROVENANCE_FAILURE)


if __name__ == "__main__":
    unittest.main()
