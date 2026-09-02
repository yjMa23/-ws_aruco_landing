#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import unittest

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import audit_vehicle_angular_velocity_upstream_provenance as subject  # noqa: E402


def base_sources() -> dict[str, str]:
    return {
        "vav_cpp": """
void Run(){ SensorBiasUpdate(false); auto x = FilterAngularVelocity(0, data); _lp_filter_velocity[0].update(x); }
bool CalibrateAndPublish(){ angular_velocity.timestamp_sample = timestamp_sample; _angular_velocity = _calibration.Correct(angular_velocity_uncalibrated) - _bias; _vehicle_angular_velocity_pub.publish(angular_velocity); }
""",
        "vav_hpp": """
ORB_ID(sensor_gyro)
ORB_ID(sensor_gyro_fifo)
ORB_ID(estimator_sensor_bias)
vehicle_angular_velocity
""",
        "vehicle_imu": "_gyro_calibration.Correct(delta_angle / gyro_dt_s); imu.delta_angle[0] = 0; imu.timestamp_sample = t;",
        "voted": "vehicle_imu_s imu_report; raw.gyro_rad[0] = 0; raw.gyro_integral_dt = imu_report.delta_angle_dt; sensor_combined",
        "ekf2": "getAngularVelocityAndResetAccumulator().copyTo(odom.angular_velocity);",
        "predictor": "auto q = delta_angle - delta_angle_bias_scaled; _delta_angle_sum *= q; AxisAnglef(_delta_angle_sum);",
        "msg": "uint64 timestamp_sample\nfloat32[3] xyz # Bias corrected angular velocity about FRD body frame",
        "dds": "# - topic: /fmu/out/vehicle_angular_velocity\n#   type: px4_msgs::msg::VehicleAngularVelocity\n- topic: /fmu/out/vehicle_odometry\n- topic: /fmu/out/sensor_combined\n",
    }


class VehicleAngularVelocityProvenanceAuditTest(unittest.TestCase):
    def test_independent_bias_filtered_source_with_commented_dds_entry_is_supported(self) -> None:
        conclusion, gates = subject.classify(base_sources())
        self.assertEqual(conclusion, subject.SUPPORTED)
        self.assertTrue(gates["bias_correction"])
        self.assertTrue(gates["filtering"])
        self.assertTrue(gates["information_independent"])
        self.assertTrue(gates["export_feasible_with_minimal_topic_change"])

    def test_direct_copy_equivalent_source_has_no_new_information(self) -> None:
        sources = base_sources()
        sources["vav_cpp"] = "angular_velocity.timestamp_sample = timestamp_sample; _vehicle_angular_velocity_pub.publish(angular_velocity);"
        conclusion, gates = subject.classify(sources)
        self.assertEqual(conclusion, subject.NO_NEW)
        self.assertFalse(gates["information_independent"])

    def test_independent_source_without_dds_entry_is_export_blocked(self) -> None:
        sources = base_sources()
        sources["dds"] = "- topic: /fmu/out/vehicle_odometry\n- topic: /fmu/out/sensor_combined\n"
        conclusion, gates = subject.classify(sources)
        self.assertEqual(conclusion, subject.EXPORT_BLOCKED)
        self.assertFalse(gates["export_feasible_with_minimal_topic_change"])

    def test_ambiguous_multiple_publishers_fail_closed(self) -> None:
        sources = base_sources()
        sources["vav_cpp"] += "\n_vehicle_angular_velocity_pub.publish(angular_velocity);\n"
        conclusion, gates = subject.classify(sources)
        self.assertEqual(conclusion, subject.UNRESOLVED)
        self.assertFalse(gates["provenance_resolved"])

    def test_missing_required_source_fails_closed(self) -> None:
        sources = base_sources()
        sources["predictor"] = ""
        conclusion, _gates = subject.classify(sources)
        self.assertEqual(conclusion, subject.UNRESOLVED)

    def test_audit_rejects_non_git_root(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):
                subject.audit(Path(directory))

    def test_script_has_no_ground_truth_or_heldout_inputs(self) -> None:
        text = (SCRIPTS / "audit_vehicle_angular_velocity_upstream_provenance.py").read_text(encoding="utf-8")
        self.assertNotIn("rigid_body_motion", text)
        self.assertNotIn("GroundTruth", text)
        self.assertNotIn("ground_truth", " ".join(arg for arg in sys.argv[1:]))
        self.assertNotIn("--held-out", text)

    def test_output_guard_forbids_writing_inside_px4_checkout(self) -> None:
        text = (SCRIPTS / "audit_vehicle_angular_velocity_upstream_provenance.py").read_text(encoding="utf-8")
        self.assertIn("root in output.parents", text)
        self.assertIn("output must not be written inside the PX4 checkout", text)


if __name__ == "__main__":
    unittest.main()
