#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from audit_runtime_historical_relative_attitude_sources import parse_recorder_topics  # noqa: E402
from run_deck_motion_shadow_experiments import start_command  # noqa: E402


class RuntimeAttitudeSourceRecordingContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.start_sitl_text = (SCRIPTS / "start_sitl.sh").read_text(encoding="utf-8")
        cls.recorder_topics = parse_recorder_topics(cls.start_sitl_text)

    def test_vehicle_odometry_remains_recorded(self) -> None:
        self.assertIn("/fmu/out/vehicle_odometry", self.recorder_topics)

    def test_vehicle_attitude_is_recorded(self) -> None:
        self.assertIn("/fmu/out/vehicle_attitude", self.recorder_topics)

    def test_sensor_combined_is_recorded(self) -> None:
        self.assertIn("/fmu/out/sensor_combined", self.recorder_topics)

    def test_vehicle_angular_velocity_is_recorded_once(self) -> None:
        self.assertEqual(self.recorder_topics.count("/fmu/out/vehicle_angular_velocity"), 1)

    def test_camera_debug_topics_are_still_optional_append(self) -> None:
        self.assertIn("/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image", self.start_sitl_text)
        self.assertIn("/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/camera_info", self.start_sitl_text)
        self.assertIn("/aruco/debug_image", self.start_sitl_text)
        self.assertIn('if [[ "$record_camera_debug" == "true" ]]', self.start_sitl_text)

    def test_capture_start_command_is_safe_altitude_only(self) -> None:
        command = start_command(
            WORKSPACE,
            "combined",
            1,
            Path("bag"),
            environment="marine",
            tracking_mode="PREDICTION_INFORMED_REFERENCE_MPC",
            gnss_profile="ideal",
            velocity_ff_gain=0.25,
            prediction_reference_lookahead_s=0.45,
            record_camera_debug=True,
        )
        self.assertIn("--record-camera-debug", command)
        self.assertIn("--rendezvous-altitude", command)
        self.assertIn("7.0", command)
        self.assertNotIn("--enable-fixed-lag-innovation-mpc-shadow", command)
        self.assertNotIn("--enable-fixed-lag-innovation-mpc-control-authority", command)
        self.assertNotIn("--enable-relative-descent", command)
        self.assertNotIn("--enable-final-descent", command)
        self.assertNotIn("--enable-terminal-contact-stabilization", command)

    def test_production_node_has_no_new_rotational_source_subscription(self) -> None:
        header = (WORKSPACE / "src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/px4_aruco_landing_node.hpp").read_text(
            encoding="utf-8"
        )
        source = (WORKSPACE / "src/aruco_precision_landing_cpp/src/px4_aruco_landing_node.cpp").read_text(
            encoding="utf-8"
        )
        combined = header + source
        self.assertNotIn("px4_msgs/msg/vehicle_attitude.hpp", combined)
        self.assertNotIn("px4_msgs/msg/sensor_combined.hpp", combined)
        self.assertNotIn("px4_msgs/msg/vehicle_angular_velocity.hpp", combined)
        self.assertNotIn('"/fmu/out/vehicle_attitude"', combined)
        self.assertNotIn('"/fmu/out/sensor_combined"', combined)
        self.assertNotIn('"/fmu/out/vehicle_angular_velocity"', combined)

    def test_nav_land_and_automatic_disarm_are_not_added_by_recorder_change(self) -> None:
        recorder_block = self.start_sitl_text[
            self.start_sitl_text.index("declare -a bag_topics=(") : self.start_sitl_text.index(
                'start_process "rosbag', self.start_sitl_text.index("declare -a bag_topics=(")
            )
        ]
        self.assertNotIn("NAV_LAND", recorder_block)
        self.assertNotIn("DISARM", recorder_block.upper())


if __name__ == "__main__":
    unittest.main()
