#!/usr/bin/env python3
from __future__ import annotations

from pathlib import Path
import sys
import unittest

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import validate_simulator_gt_velocity_capture as validator  # noqa: E402
from run_deck_motion_shadow_experiments import start_command  # noqa: E402


class SimulatorGtVelocityCaptureContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.start_text = (SCRIPTS / "start_sitl.sh").read_text(encoding="utf-8")
        cls.runner_text = (SCRIPTS / "run_deck_motion_shadow_experiments.py").read_text(
            encoding="utf-8"
        )
        cls.overlay = (
            WORKSPACE
            / "src/moving_deck_sim/models_gt_velocity/x500_mono_cam_down/model.sdf"
        )

    def test_overlay_has_exact_native_odometry_plugin_contract(self) -> None:
        text = self.overlay.read_text(encoding="utf-8")
        self.assertIn("<uri>x500</uri>", text)
        self.assertIn("<uri>model://mono_cam</uri>", text)
        self.assertIn("gz-sim-odometry-publisher-system", text)
        self.assertIn("gz::sim::systems::OdometryPublisher", text)
        self.assertIn("<dimensions>3</dimensions>", text)
        self.assertIn("<odom_frame>world</odom_frame>", text)
        self.assertIn(
            "<robot_base_frame>x500_mono_cam_down_0/base_link</robot_base_frame>", text
        )
        self.assertIn("<odom_publish_frequency>100</odom_publish_frequency>", text)
        self.assertIn(
            "<odom_topic>/simulation/uav/ground_truth_odometry</odom_topic>", text
        )
        self.assertIn("<gaussian_noise>0</gaussian_noise>", text)

    def test_start_sitl_gt_velocity_path_is_opt_in(self) -> None:
        self.assertIn("--record-uav-gt-velocity", self.start_text)
        self.assertIn('record_uav_gt_velocity="false"', self.start_text)
        self.assertIn('if [[ "$record_uav_gt_velocity" == "true" ]]', self.start_text)
        self.assertIn("models_gt_velocity", self.start_text)
        self.assertIn(
            "/simulation/uav/ground_truth_odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            self.start_text,
        )
        self.assertIn("/simulation/uav/ground_truth_odometry", self.start_text)

    def test_start_sitl_gt_velocity_redirects_only_top_level_px4_model_root(self) -> None:
        self.assertIn('px4_gz_models_upstream="$PX4_GZ_MODELS"', self.start_text)
        self.assertIn(
            'export GZ_SIM_RESOURCE_PATH="$px4_gz_models_upstream:$PX4_GZ_WORLDS',
            self.start_text,
        )
        self.assertIn(
            'export GZ_SIM_RESOURCE_PATH="$project_camera_models_dir:$px4_gz_models_upstream:$PX4_GZ_WORLDS',
            self.start_text,
        )
        self.assertIn('export PX4_GZ_MODELS="$gt_velocity_models_dir"', self.start_text)

    def test_runner_only_adds_gt_flag_when_requested(self) -> None:
        default = start_command(WORKSPACE, "combined", 1, Path("bag"), environment="marine")
        enabled = start_command(
            WORKSPACE,
            "combined",
            1,
            Path("bag"),
            environment="marine",
            record_uav_gt_velocity=True,
        )
        self.assertNotIn("--record-uav-gt-velocity", default)
        self.assertIn("--record-uav-gt-velocity", enabled)
        self.assertIn('"record_uav_gt_velocity": record_uav_gt_velocity', self.runner_text)

    def test_production_node_has_no_gt_velocity_subscription(self) -> None:
        source = (
            WORKSPACE
            / "src/aruco_precision_landing_cpp/src/px4_aruco_landing_node.cpp"
        ).read_text(encoding="utf-8")
        header = (
            WORKSPACE
            / "src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/px4_aruco_landing_node.hpp"
        ).read_text(encoding="utf-8")
        self.assertNotIn("/simulation/uav/ground_truth_odometry", source + header)

    def test_central_linear_derivative_recovers_constant_velocity(self) -> None:
        lower = validator.PoseSample(0.99, np.array([0.0, 0.0, 0.0]), np.eye(3))
        current = validator.PoseSample(1.00, np.array([0.01, -0.02, 0.005]), np.eye(3))
        upper = validator.PoseSample(1.01, np.array([0.02, -0.04, 0.01]), np.eye(3))
        derivative = validator.central_pose_derivative(lower, current, upper)
        np.testing.assert_allclose(derivative.linear_velocity, (1.0, -2.0, 0.5), atol=1e-12)
        np.testing.assert_allclose(derivative.angular_velocity, (0.0, 0.0, 0.0), atol=1e-12)

    def test_derivative_span_over_30_ms_fails_closed(self) -> None:
        lower = validator.PoseSample(0.98, np.zeros(3), np.eye(3))
        current = validator.PoseSample(1.00, np.zeros(3), np.eye(3))
        upper = validator.PoseSample(1.02, np.zeros(3), np.eye(3))
        self.assertIsNone(validator.central_pose_derivative(lower, current, upper))

    def test_contract_gate_boundaries_pass(self) -> None:
        gates = validator.contract_gates(
            finite_ratio=1.0,
            source_rate_hz=50.0,
            period_p95_s=0.025,
            latest_coverage=0.99,
            bracket_coverage=0.99,
            semantic_pass=True,
            linear_rmse=0.05,
            linear_p95=0.10,
            angular_rmse=0.05,
            angular_p95=0.10,
            block_count=5,
            worst_block_linear_rmse=0.08,
            safety_pass=True,
        )
        self.assertTrue(all(gates.values()))

    def test_any_mandatory_gate_failure_is_not_supported(self) -> None:
        gates = validator.contract_gates(
            finite_ratio=1.0,
            source_rate_hz=100.0,
            period_p95_s=0.01,
            latest_coverage=0.989,
            bracket_coverage=1.0,
            semantic_pass=True,
            linear_rmse=0.01,
            linear_p95=0.02,
            angular_rmse=0.01,
            angular_p95=0.02,
            block_count=5,
            worst_block_linear_rmse=0.02,
            safety_pass=True,
        )
        self.assertFalse(gates["latest_coverage"])
        self.assertEqual(
            validator.classify_contract(gates), validator.CONTRACT_NOT_SUPPORTED
        )


if __name__ == "__main__":
    unittest.main()
