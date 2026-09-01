#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_ideal_relative_position_information import (  # noqa: E402
    MIXED,
    POSITION_PATH_NOT_SUFFICIENT,
    PROVENANCE_FAILURE,
    VALUE_DOMINANT,
    WEIGHTING_DOMINANT,
    ConstantAccelerationTranslationReplay,
    HeaderXY,
    classify,
    compare_ca_to_production,
    interpolate_header_xy,
    replace_horizontal_position,
)
from diagnose_deck_motion_position_innovation_acceleration_information import (  # noqa: E402
    InputRecord,
)
from diagnose_deck_motion_singer_acceleration_model import (  # noqa: E402
    CandidateSource,
    SingerConfig,
    assemble_xyz,
    constant_acceleration_axis_matrices,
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


def episode(o1: bool, o2: bool) -> dict:
    return {
        "o1_ideal_value_production_covariance": {"material_recovery_pass": o1},
        "o2_ideal_value_near_exact_covariance": {"material_recovery_pass": o2},
    }


class IdealRelativePositionInformationTest(unittest.TestCase):
    def test_header_interpolation_exact(self) -> None:
        samples = [HeaderXY(1.0, 2.0, 3.0), HeaderXY(2.0, 4.0, 7.0)]
        self.assertEqual(interpolate_header_xy(samples, 1.0), (2.0, 3.0))

    def test_header_interpolation_midpoint(self) -> None:
        samples = [HeaderXY(1.0, 2.0, 3.0), HeaderXY(2.0, 4.0, 7.0)]
        self.assertEqual(interpolate_header_xy(samples, 1.5), (3.0, 5.0))

    def test_header_interpolation_rejects_out_of_range(self) -> None:
        samples = [HeaderXY(1.0, 2.0, 3.0), HeaderXY(2.0, 4.0, 7.0)]
        self.assertIsNone(interpolate_header_xy(samples, 0.9))
        self.assertIsNone(interpolate_header_xy(samples, 2.1))

    def test_ideal_input_replacement_changes_only_horizontal_position(self) -> None:
        record = InputRecord(
            index=3,
            sample_time_s=4.5,
            position_ned_m=(1.0, 2.0, 9.0),
            uav_velocity_ned_mps=(0.1, 0.2, 0.3),
        )
        changed = replace_horizontal_position(record, (7.0, 8.0))
        self.assertEqual(changed.index, record.index)
        self.assertEqual(changed.sample_time_s, record.sample_time_s)
        self.assertEqual(changed.position_ned_m, (7.0, 8.0, 9.0))
        self.assertEqual(changed.uav_velocity_ned_mps, record.uav_velocity_ned_mps)

    def test_ca_propagation_uses_exact_production_f_q(self) -> None:
        replay = ConstantAccelerationTranslationReplay(config())
        replay.state = np.arange(1.0, 10.0, dtype=float)
        replay.covariance = np.eye(9, dtype=float)
        before_state = replay.state.copy()
        before_covariance = replay.covariance.copy()
        dt_s = 0.04
        axis_f, axis_q = constant_acceleration_axis_matrices(dt_s, config().jerk_std_mps3)
        transition = assemble_xyz(axis_f)
        process_covariance = assemble_xyz(axis_q)
        replay.propagate_substep(dt_s)
        np.testing.assert_allclose(replay.state, transition @ before_state, rtol=0.0, atol=1e-14)
        np.testing.assert_allclose(
            replay.covariance,
            transition @ before_covariance @ transition.T + process_covariance,
            rtol=0.0,
            atol=1e-14,
        )

    def test_near_exact_config_copy_does_not_mutate_production_config(self) -> None:
        production = config()
        oracle = replace(production, measurement_horizontal_std_m=1.0e-6)
        self.assertEqual(production.measurement_horizontal_std_m, 0.08)
        self.assertEqual(oracle.measurement_horizontal_std_m, 1.0e-6)

    def test_ca_source_comparison_detects_acceleration_mismatch(self) -> None:
        ca = {
            0: CandidateSource(0, True, 1.0, (1.0, 2.0, 3.0)),
        }
        production = {
            0: SimpleNamespace(
                valid=True,
                sample_time_s=1.0,
                kf_acceleration_ned_mps2=(1.0, 2.1, 3.0),
            )
        }
        result = compare_ca_to_production(ca, production)
        self.assertFalse(result["pass"])
        self.assertGreater(result["acceleration_vector_max_error_mps2"], 0.09)

    def test_classifies_measurement_value_dominant(self) -> None:
        self.assertEqual(classify([episode(True, True), episode(True, True)], True), VALUE_DOMINANT)

    def test_classifies_weighting_or_bandwidth_dominant(self) -> None:
        self.assertEqual(
            classify([episode(False, True), episode(False, True)], True),
            WEIGHTING_DOMINANT,
        )

    def test_classifies_position_path_not_sufficient(self) -> None:
        self.assertEqual(
            classify([episode(False, False), episode(False, False)], True),
            POSITION_PATH_NOT_SUFFICIENT,
        )

    def test_classifies_mixed(self) -> None:
        self.assertEqual(classify([episode(True, True), episode(False, True)], True), MIXED)

    def test_classifies_provenance_failure(self) -> None:
        self.assertEqual(classify([episode(True, True), episode(True, True)], False), PROVENANCE_FAILURE)


if __name__ == "__main__":
    unittest.main()
