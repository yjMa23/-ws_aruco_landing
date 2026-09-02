#!/usr/bin/env python3
from __future__ import annotations

import inspect
from pathlib import Path
import sys
import unittest

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import audit_runtime_historical_relative_attitude_sources as subject  # noqa: E402


class RuntimeHistoricalRelativeAttitudeSourceAuditTest(unittest.TestCase):
    def test_recorder_parser_identifies_vehicle_odometry(self) -> None:
        text = """
  declare -a bag_topics=(
    /foo
    /fmu/out/vehicle_odometry
  )
"""
        self.assertEqual(subject.parse_recorder_topics(text), ["/foo", "/fmu/out/vehicle_odometry"])

    def test_recorder_parser_does_not_invent_absent_topics(self) -> None:
        text = """
  declare -a bag_topics=(
    /fmu/out/vehicle_odometry
  )
"""
        topics = subject.parse_recorder_topics(text)
        self.assertNotIn("/fmu/out/vehicle_attitude", topics)

    def test_known_orientation_classification(self) -> None:
        spec = subject.classify_source_spec("/fmu/out/vehicle_attitude", "px4_msgs/msg/VehicleAttitude")
        self.assertIsNotNone(spec)
        self.assertEqual(spec.source_class, "orientation")
        self.assertTrue(spec.alternate)

    def test_known_filtered_rate_classification(self) -> None:
        spec = subject.classify_source_spec(
            "/fmu/out/vehicle_angular_velocity", "px4_msgs/msg/VehicleAngularVelocity"
        )
        self.assertIsNotNone(spec)
        self.assertEqual(spec.source_class, "angular_rate_or_gyro")

    def test_known_gyro_classification(self) -> None:
        spec = subject.classify_source_spec("/fmu/out/sensor_combined", "px4_msgs/msg/SensorCombined")
        self.assertIsNotNone(spec)
        self.assertEqual(spec.source_class, "angular_rate_or_gyro")

    def test_unrelated_px4_topic_excluded(self) -> None:
        self.assertIsNone(
            subject.classify_source_spec(
                "/fmu/out/vehicle_local_position_v1", "px4_msgs/msg/VehicleLocalPosition"
            )
        )

    def _diag(self, **overrides):
        base = {
            "message_count": 100,
            "valid_sample_timestamp_coverage": 1.0,
            "sample_time_monotonicity_violation_count": 0,
            "finite_rotational_payload_coverage": 1.0,
            "quaternion_field": None,
            "valid_quaternion_coverage": None,
            "approximate_rate_hz": 20.0,
            "frame_semantics": "FRD",
        }
        base.update(overrides)
        return base

    def test_nonpositive_timestamp_reduces_coverage_gate(self) -> None:
        gates = subject.technical_eligibility_gates(
            self._diag(valid_sample_timestamp_coverage=0.98)
        )
        self.assertFalse(gates["timestamp_coverage"])

    def test_monotonicity_violation_fails(self) -> None:
        gates = subject.technical_eligibility_gates(
            self._diag(sample_time_monotonicity_violation_count=1)
        )
        self.assertFalse(gates["sample_time_monotonic"])

    def test_finite_payload_gate(self) -> None:
        self.assertFalse(
            subject.technical_eligibility_gates(
                self._diag(finite_rotational_payload_coverage=0.999)
            )["finite_payload"]
        )

    def test_quaternion_validity_gate(self) -> None:
        diag = self._diag(quaternion_field="q", valid_quaternion_coverage=0.99)
        self.assertFalse(subject.technical_eligibility_gates(diag)["quaternion_valid"])

    def test_exact_20hz_boundary_passes(self) -> None:
        self.assertTrue(all(subject.technical_eligibility_gates(self._diag()).values()))

    def test_below_20hz_rate_fails(self) -> None:
        self.assertFalse(
            subject.technical_eligibility_gates(self._diag(approximate_rate_hz=19.999))["rate"]
        )

    def test_vehicle_odometry_is_not_alternate(self) -> None:
        spec = subject.classify_source_spec(
            "/fmu/out/vehicle_odometry", "px4_msgs/msg/VehicleOdometry"
        )
        self.assertIsNotNone(spec)
        self.assertFalse(spec.alternate)

    def test_orientation_precedes_rate_classification(self) -> None:
        diagnostics = [
            {"alternate": True, "source_class": "angular_rate_or_gyro", "technically_eligible": True},
            {"alternate": True, "source_class": "orientation", "technically_eligible": True},
        ]
        self.assertEqual(subject.classify_audit(True, diagnostics), subject.ORIENTATION_AVAILABLE)

    def test_rate_classification_without_orientation(self) -> None:
        diagnostics = [
            {"alternate": True, "source_class": "angular_rate_or_gyro", "technically_eligible": True}
        ]
        self.assertEqual(subject.classify_audit(True, diagnostics), subject.RATE_AVAILABLE)

    def test_present_but_ineligible_classification(self) -> None:
        diagnostics = [
            {"alternate": True, "source_class": "orientation", "technically_eligible": False}
        ]
        self.assertEqual(subject.classify_audit(True, diagnostics), subject.PRESENT_NOT_QUALIFIED)

    def test_only_vehicle_odometry_classification(self) -> None:
        diagnostics = [
            {
                "alternate": False,
                "source_class": "vehicle_odometry_baseline",
                "technically_eligible": True,
            }
        ]
        self.assertEqual(subject.classify_audit(True, diagnostics), subject.ALTERNATE_NOT_RECORDED)

    def test_provenance_mismatch_has_precedence(self) -> None:
        self.assertEqual(subject.classify_audit(False, []), subject.PROVENANCE_MISMATCH)

    def test_cli_has_no_heldout_or_gt_dependency(self) -> None:
        text = (SCRIPTS / "audit_runtime_historical_relative_attitude_sources.py").read_text(
            encoding="utf-8"
        )
        self.assertNotIn("--held-out", text)
        self.assertNotIn("rigid_body_motion", text)
        self.assertNotIn("load_pose_oracles", text)
        self.assertNotIn("load_deck_truth", text)

    def test_audit_function_has_no_ground_truth_loader(self) -> None:
        source = inspect.getsource(subject.audit)
        self.assertNotIn("GroundTruth", source)
        self.assertNotIn("load_pose", source)


if __name__ == "__main__":
    unittest.main()
