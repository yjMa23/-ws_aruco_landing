#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import inspect
import sys
import unittest

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import audit_causal_current_camera_linear_velocity_sources as subject  # noqa: E402


class CausalCurrentCameraLinearVelocitySourceAuditTest(unittest.TestCase):
    def test_evaluate_accepts_explicit_gt_topic_without_changing_legacy_default(self) -> None:
        parameter = inspect.signature(subject.evaluate).parameters.get("gt_topic")
        self.assertIsNotNone(parameter)
        self.assertEqual(parameter.default, subject.GT_TOPIC)

    def test_gt_orientation_conversion_returns_unit_quaternion(self) -> None:
        q = subject.orientation_enu_flu_to_ned_frd((1.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(sum(value * value for value in q), 1.0, places=12)

    def test_enu_to_ned(self) -> None:
        np.testing.assert_allclose(subject.enu_to_ned((1.0, 2.0, 3.0)), (2.0, 1.0, -3.0))

    def test_flu_to_frd(self) -> None:
        np.testing.assert_allclose(subject.flu_to_frd((1.0, 2.0, 3.0)), (1.0, -2.0, -3.0))

    def test_latest_prior_offset_is_causal(self) -> None:
        states = [
            subject.MapperState(10, 100.0),
            subject.MapperState(20, 101.0),
            subject.MapperState(40, 103.0),
        ]
        self.assertEqual(subject.latest_prior_mapper_state(states, 9), None)
        self.assertEqual(subject.latest_prior_mapper_state(states, 20), states[1])
        self.assertEqual(subject.latest_prior_mapper_state(states, 39), states[1])

    def test_map_vlp_uses_px4_sample_timestamp_and_prior_offset(self) -> None:
        raw = subject.RawVlpSample(
            receipt_ns=25,
            timestamp_sample_us=2_000_000,
            velocity_ned_mps=(1.0, 2.0, 3.0),
            v_xy_valid=True,
            v_z_valid=True,
            vxy_reset_counter=4,
            vz_reset_counter=5,
        )
        states = [subject.MapperState(20, 100.5)]
        mapped = subject.map_vlp_sample(raw, states)
        self.assertIsNotNone(mapped)
        self.assertAlmostEqual(mapped.sample_time_s, 102.5)
        self.assertEqual(mapped.effective_release_ns, 25)

    def test_select_latest_vlp_is_causal(self) -> None:
        samples = [
            subject.VlpSample(0.97, 10, (1.0, 0.0, 0.0), 1, 1),
            subject.VlpSample(0.99, 20, (2.0, 0.0, 0.0), 1, 1),
            subject.VlpSample(0.995, 120, (3.0, 0.0, 0.0), 1, 1),
            subject.VlpSample(1.01, 30, (4.0, 0.0, 0.0), 1, 1),
        ]
        selected = subject.select_latest_vlp(samples, 1.0, 100)
        self.assertIsNotNone(selected)
        self.assertAlmostEqual(selected.sample_time_s, 0.99)

    def test_material_improvement_requires_ratio_and_absolute_drop(self) -> None:
        self.assertTrue(subject.material_improvement(0.07, 0.10))
        self.assertFalse(subject.material_improvement(0.081, 0.10))
        self.assertFalse(subject.material_improvement(0.015, 0.03))

    def test_physical_oracle_gate_requires_frame_validation_and_coverage(self) -> None:
        self.assertTrue(subject.physical_oracle_gate({"passed": True}, 1.0))
        self.assertFalse(subject.physical_oracle_gate({"passed": False}, 1.0))
        self.assertFalse(subject.physical_oracle_gate({"passed": True}, 0.98))

    def test_body_twist_hypothesis_rotates_flu_velocity_to_ned(self) -> None:
        q_identity = (1.0, 0.0, 0.0, 0.0)
        # Identity ENU body means FLU vector is first world-ENU; then ENU->NED.
        actual = subject.body_flu_linear_to_ned(q_identity, (1.0, 2.0, 3.0))
        np.testing.assert_allclose(actual, (2.0, 1.0, -3.0))


if __name__ == "__main__":
    unittest.main()
