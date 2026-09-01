#!/usr/bin/env python3
"""Static/runtime-free contracts for the default-off fixed-lag MPC shadow integration."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import unittest
from pathlib import Path

import yaml

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from evaluate_fixed_lag_innovation_mpc_shadow import (  # noqa: E402
    FIELD_COUNT,
    FIELD_NAMES,
    parse_shadow_values,
    strict_exit_code,
)
from compare_fixed_lag_innovation_mpc_shadow_ab import (  # noqa: E402
    BagProductionTrace,
    TimedControl,
    TimedFallbackCount,
    TimedState,
    TimedStatus,
    TimedTrajectorySetpoint,
    compare_production_traces,
    scalar_equal,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import (  # noqa: E402
    FIELD_COUNT as AUTHORITY_FIELD_COUNT,
    evaluate_records as evaluate_authority_records,
    parse_authority_values,
)

PACKAGE = WORKSPACE / "src" / "aruco_precision_landing_cpp"
NODE = PACKAGE / "src" / "px4_aruco_landing_node.cpp"
HEADER = PACKAGE / "include" / "aruco_precision_landing_cpp" / "fixed_lag_innovation_reconstruction.hpp"
CONFIG = PACKAGE / "config" / "px4_aruco_landing.yaml"
LAUNCH = PACKAGE / "launch" / "px4_aruco_landing.launch.py"
START_SITL = WORKSPACE / "scripts" / "start_sitl.sh"


class FixedLagInnovationMpcShadowContractTest(unittest.TestCase):
    def test_helper_acceleration_valid_is_serialized_as_integer_token(self) -> None:
        evaluator_source = (
            WORKSPACE / "scripts" / "evaluate_fixed_lag_innovation_mpc_shadow.py"
        ).read_text(encoding="utf-8")
        self.assertIn("1 if acceleration_valid else 0,", evaluator_source)
        self.assertNotIn("1.0 if acceleration_valid else 0.0,", evaluator_source)

    def test_numeric_replay_schema_is_exactly_31_finite_fields(self) -> None:
        self.assertEqual(FIELD_COUNT, 31)
        self.assertEqual(FIELD_NAMES[0], "sequence")
        self.assertEqual(FIELD_NAMES[-1], "tracking_mode")
        values = [0.0] * FIELD_COUNT
        values[2] = 1.0
        values[4] = 1.0
        values[21] = 1.0
        values[25] = 1.0
        values[28] = 1.0
        record = parse_shadow_values(values, 1.0)
        self.assertTrue(record.flag("candidate_valid"))
        with self.assertRaisesRegex(ValueError, "expected 31"):
            parse_shadow_values(values[:-1], 1.0)
        bad = values.copy()
        bad[12] = math.nan
        with self.assertRaisesRegex(ValueError, "finite"):
            parse_shadow_values(bad, 1.0)

    def test_control_authority_numeric_schema_and_contract_evaluator(self) -> None:
        self.assertEqual(AUTHORITY_FIELD_COUNT, 27)
        values = [0.0] * AUTHORITY_FIELD_COUNT
        values[2] = 1.0  # enabled
        values[3] = 1.0  # query valid
        values[13] = 1.0  # production success
        values[14] = 0.10
        values[15] = -0.10
        values[16] = 1.0  # candidate success
        values[18] = 0.20
        values[19] = -0.20
        values[20] = 0.2
        values[21] = 1.0  # contract valid
        values[22] = 1.0  # candidate active
        values[23] = 0.20
        values[24] = -0.20
        record = parse_authority_values(values, 1.0)
        result = evaluate_authority_records([record])
        self.assertTrue(result["hard_gate_pass"])
        self.assertEqual(result["candidate_active_count"], 1)
        bad = values.copy()
        bad[23] = 0.10
        bad_result = evaluate_authority_records([parse_authority_values(bad, 1.0)])
        self.assertFalse(bad_result["hard_gate_pass"])
        self.assertEqual(bad_result["active_selection_mismatch_count"], 1)

    def test_yaml_default_is_false_and_only_enable_is_runtime_parameter(self) -> None:
        config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))[
            "px4_aruco_landing_node"
        ]["ros__parameters"]
        self.assertIs(config["fixed_lag_innovation_mpc_shadow.enabled"], False)
        self.assertEqual(
            [key for key in config if key.startswith("fixed_lag_innovation_mpc_shadow.")],
            ["fixed_lag_innovation_mpc_shadow.enabled"],
        )
        source = NODE.read_text(encoding="utf-8")
        self.assertEqual(source.count('"fixed_lag_innovation_mpc_shadow.enabled"'), 1)
        for forbidden_parameter in (
            "fixed_lag_innovation_mpc_shadow.history_window",
            "fixed_lag_innovation_mpc_shadow.recent_boundary",
            "fixed_lag_innovation_mpc_shadow.w_recent",
            "fixed_lag_innovation_mpc_shadow.w_old",
        ):
            self.assertNotIn(forbidden_parameter, source)

    def test_frozen_constants_live_only_in_ros_free_reconstruction_class(self) -> None:
        header = HEADER.read_text(encoding="utf-8")
        self.assertIn("kHistoryWindowS = 0.40", header)
        self.assertIn("kRecentBoundaryS = 0.20", header)
        self.assertIn("kLatestEventMaxAgeS = 0.20", header)
        self.assertIn("kRecentWeight = 1.0841008128249028", header)
        self.assertIn("kOldWeight = -0.24123558180605872", header)

    def test_candidate_solver_is_independent_and_created_for_shadow_or_authority(self) -> None:
        source = NODE.read_text(encoding="utf-8")
        construction = source.index(
            "if (fixed_lag_innovation_mpc_shadow_enabled_ ||\n"
            "      fixed_lag_innovation_mpc_control_authority_enabled_)"
        )
        shadow_create = source.index(
            "fixed_lag_innovation_shadow_mpc_controller_ =", construction
        )
        production_create = source.index("relative_mpc_controller_ =")
        self.assertLess(production_create, construction)
        self.assertLess(construction, shadow_create)
        self.assertIn(
            "std::make_unique<RelativeMpcController>(mpc_parameters)",
            source[shadow_create : shadow_create + 300],
        )

    def test_shadow_update_copies_production_input_and_has_no_production_command_write(self) -> None:
        source = NODE.read_text(encoding="utf-8")
        start = source.index("void Px4ArucoLandingNode::update_fixed_lag_innovation_mpc_shadow(")
        end = source.index("void Px4ArucoLandingNode::publish_relative_mpc_debug", start)
        body = source[start:end]
        self.assertIn("RelativeMpcInput shadow_input = production_input;", body)
        self.assertIn(
            "shadow_input.relative_state.tail<2>() =\n      fixed_lag_innovation_shadow_query_.shadow_relative_velocity_xy;",
            body,
        )
        self.assertIn(
            "shadow_input.previous_control_xy = shadow_previous_control_xy;", body
        )
        self.assertNotIn("set_horizontal_acceleration_feedforward", body)
        self.assertNotIn("set_velocity_feedforward", body)
        self.assertNotIn("set_target(", body)
        self.assertNotIn("transition_to(", body)
        self.assertNotIn("relative_mpc_result_ =", body)
        self.assertNotIn("last_relative_mpc_control_xy_ =", body)
        self.assertNotIn("relative_mpc_fallback_count_", body)
        self.assertNotIn("landing_window_", body)

    def test_failure_and_terminal_paths_reset_only_shadow_solver_state(self) -> None:
        source = NODE.read_text(encoding="utf-8")
        reset_start = source.index(
            "void Px4ArucoLandingNode::reset_fixed_lag_innovation_mpc_shadow_solver()"
        )
        update_start = source.index(
            "void Px4ArucoLandingNode::update_fixed_lag_innovation_mpc_shadow(", reset_start
        )
        reset_body = source[reset_start:update_start]
        self.assertIn("last_fixed_lag_innovation_shadow_control_xy_.setZero();", reset_body)
        self.assertIn("fixed_lag_innovation_shadow_mpc_controller_->reset();", reset_body)
        for forbidden in (
            "relative_mpc_controller_->reset()",
            "last_relative_mpc_control_xy_",
            "relative_mpc_fallback_count_",
        ):
            self.assertNotIn(forbidden, reset_body)
        update_end = source.index("void Px4ArucoLandingNode::publish_relative_mpc_debug", update_start)
        update_body = source[update_start:update_end]
        self.assertIn("if (terminal_phase)", update_body)
        self.assertIn("kTerminalPhase", update_body)
        self.assertGreaterEqual(
            update_body.count("reset_fixed_lag_innovation_mpc_shadow_solver();"), 4
        )

    def test_history_uses_same_estimator_sequence_and_resets_with_estimator(self) -> None:
        source = NODE.read_text(encoding="utf-8")
        self.assertIn(
            "const std::uint64_t estimator_replay_sequence = "
            "target_state_estimator_replay_sequence_++;",
            source,
        )
        observe = source.index("fixed_lag_innovation_reconstruction_->observe(")
        replay = source.index("target_estimator_replay_msg.data = {", observe)
        self.assertIn("estimator_replay_sequence,", source[observe:replay])
        self.assertIn(
            "static_cast<double>(estimator_replay_sequence)", source[replay : replay + 250]
        )
        self.assertEqual(
            source.count("fixed_lag_innovation_reconstruction_->reset();"),
            source.count("target_state_estimator_->reset();"),
        )

    def test_shadow_and_control_authority_topics_are_published_and_recorded(self) -> None:
        source = NODE.read_text(encoding="utf-8")
        recorder = START_SITL.read_text(encoding="utf-8")
        for topic in (
            "/landing/fixed_lag_innovation_mpc_shadow/replay_provenance/control",
            "/landing/fixed_lag_innovation_mpc_shadow/status",
            "/landing/fixed_lag_innovation_mpc_control_authority/replay_provenance/control",
            "/landing/fixed_lag_innovation_mpc_control_authority/status",
        ):
            self.assertIn(topic, source)
            self.assertIn(topic, recorder)

    def test_control_authority_defaults_off_and_has_startup_interlocks(self) -> None:
        config = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))[
            "px4_aruco_landing_node"
        ]["ros__parameters"]
        key = "fixed_lag_innovation_mpc_control_authority.enabled"
        self.assertIs(config[key], False)
        self.assertEqual([name for name in config if name.startswith(key.rsplit(".", 1)[0])], [key])

        source = NODE.read_text(encoding="utf-8")
        self.assertEqual(source.count(f'"{key}"'), 1)
        validation = source[source.index("if (fixed_lag_innovation_mpc_control_authority_enabled_)") :]
        for required in (
            "TrackingControlMode::kPredictionInformedReferenceMpc",
            "prediction_informed_reference_shadow_only_",
            "relative_descent_enabled_ || final_descent_enabled_",
            "terminal_contact_stabilization_enabled_",
            "terminal_contact_stabilization_rehearsal_enabled_",
            "enable_auto_land_",
            "rendezvous_altitude_m_ < 7.0",
        ):
            self.assertIn(required, validation)

        launch = LAUNCH.read_text(encoding="utf-8")
        self.assertIn('"fixed_lag_innovation_mpc_control_authority_enabled"', launch)
        self.assertIn(f'"{key}"', launch)

    def test_control_authority_uses_actual_previous_command_and_fails_to_production(self) -> None:
        source = NODE.read_text(encoding="utf-8")
        update_start = source.index(
            "void Px4ArucoLandingNode::update_fixed_lag_innovation_mpc_shadow("
        )
        update_end = source.index(
            "void Px4ArucoLandingNode::publish_fixed_lag_innovation_mpc_control_authority(",
            update_start,
        )
        update_body = source[update_start:update_end]
        self.assertIn(
            "fixed_lag_innovation_mpc_control_authority_enabled_ ?\n"
            "    production_input.previous_control_xy",
            update_body,
        )
        self.assertIn(
            "fixed_lag_innovation_mpc_control_authority_enabled_ &&\n"
            "      !fixed_lag_innovation_shadow_query_.valid",
            update_body,
        )

        control_marker = "const RelativeMpcResult production_mpc_result = relative_mpc_result_;"
        control_start = source.index(control_marker)
        control_end = source.index("horizontal_position_setpoint_enabled_ =", control_start)
        control_body = source[control_start:control_end]
        self.assertIn("mpc_input.previous_control_xy", control_body)
        self.assertIn("fixed_lag_innovation_shadow_query_.valid", control_body)
        self.assertIn("candidate_contract_valid", control_body)
        self.assertIn("relative_mpc_result_ = fixed_lag_innovation_shadow_mpc_result_;", control_body)
        self.assertIn("const RelativeMpcResult production_mpc_result", control_body)

    def test_landing_window_remains_on_production_estimator_path(self) -> None:
        source = NODE.read_text(encoding="utf-8")
        start = source.index("void Px4ArucoLandingNode::update_landing_window(")
        end = source.index(
            "std::optional<RelativeDescentOutput> Px4ArucoLandingNode::update_relative_descent(",
            start,
        )
        body = source[start:end]
        self.assertIn("estimate->velocity_ned.head<2>() - *uav_velocity_xy", body)
        self.assertNotIn("fixed_lag_innovation", body)
        self.assertNotIn("candidate", body)

    def test_control_authority_runner_dry_run_enforces_safe_altitude(self) -> None:
        base = [
            str(START_SITL),
            "--dry-run",
            "--environment", "marine",
            "--scenario", "combined",
            "--tracking-mode", "PREDICTION_INFORMED_REFERENCE_MPC",
            "--prediction-reference-lookahead", "0.45",
            "--velocity-ff-gain", "0.25",
            "--enable-fixed-lag-innovation-mpc-control-authority",
        ]
        passing = subprocess.run(
            [*base, "--rendezvous-altitude", "7.0"],
            cwd=WORKSPACE,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(passing.returncode, 0, passing.stderr)
        self.assertIn(
            "fixed_lag_innovation_mpc_control_authority_enabled=true",
            passing.stdout,
        )
        failing = subprocess.run(
            [*base, "--rendezvous-altitude", "5.0"],
            cwd=WORKSPACE,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertNotEqual(failing.returncode, 0)
        self.assertIn("requires --rendezvous-altitude >= 7.0", failing.stderr)

    def test_strict_replay_evaluator_fails_closed(self) -> None:
        self.assertEqual(strict_exit_code(True), 0)
        self.assertNotEqual(strict_exit_code(False), 0)

    def test_ab_comparator_ignores_timestamps_but_requires_exact_command_values(self) -> None:
        self.assertTrue(scalar_equal(math.nan, math.nan))
        self.assertFalse(scalar_equal(math.nan, 0.0))

        def trace(offset: float, changed: bool = False) -> BagProductionTrace:
            setpoints = tuple(
                TimedTrajectorySetpoint(
                    offset + float(index),
                    1000 + index * 50,
                    (
                        float(index) + (0.01 if changed and index == 1 else 0.0),
                        0.0,
                        math.nan,
                        0.2,
                        0.0,
                        math.nan,
                        0.1,
                        0.0,
                        math.nan,
                        0.0,
                        math.nan,
                    ),
                )
                for index in range(4)
            )
            return BagProductionTrace(
                states=(
                    TimedState(offset - 1.0, "TRACK_TARGET"),
                    TimedState(offset, "WAIT_LANDING_WINDOW"),
                ),
                setpoints=setpoints,
                mpc_status=tuple(
                    TimedStatus(offset + float(index), "solved") for index in range(4)
                ),
                mpc_control=tuple(
                    TimedControl(offset + float(index), 0.1, -0.1) for index in range(4)
                ),
                fallback_counts=tuple(
                    TimedFallbackCount(offset + float(index), 0) for index in range(4)
                ),
            )

        identical = compare_production_traces(trace(10.0), trace(100.0), formal_cycles=3)
        self.assertTrue(identical["isolation_pass"])
        self.assertEqual(identical["setpoint_value_mismatch_count"], 0)
        changed = compare_production_traces(
            trace(10.0), trace(100.0, changed=True), formal_cycles=3
        )
        self.assertFalse(changed["isolation_pass"])
        self.assertEqual(changed["setpoint_value_mismatch_count"], 1)

    def test_ab_comparator_fails_on_state_or_cycle_coverage_mismatch(self) -> None:
        baseline = BagProductionTrace(
            states=(TimedState(1.0, "WAIT_LANDING_WINDOW"),),
            setpoints=(TimedTrajectorySetpoint(1.0, 1, (0.0,) * 11),),
            mpc_status=(),
            mpc_control=(),
            fallback_counts=(),
        )
        missing_wait = BagProductionTrace(
            states=(TimedState(1.0, "TRACK_TARGET"),),
            setpoints=(TimedTrajectorySetpoint(1.0, 1, (0.0,) * 11),),
            mpc_status=(),
            mpc_control=(),
            fallback_counts=(),
        )
        self.assertFalse(
            compare_production_traces(baseline, missing_wait, formal_cycles=1)[
                "isolation_pass"
            ]
        )
        self.assertFalse(
            compare_production_traces(baseline, baseline, formal_cycles=2)[
                "isolation_pass"
            ]
        )

    def test_formal_runner_supports_control_authority_suffix(self) -> None:
        runner = WORKSPACE / "scripts" / "run_deck_motion_shadow_experiments.py"
        completed = subprocess.run(
            [
                str(runner),
                "--environment", "marine",
                "--tracking-mode", "PREDICTION_INFORMED_REFERENCE_MPC",
                "--velocity-ff-gain", "0.25",
                "--prediction-reference-lookahead", "0.45",
                "--scenarios", "combined",
                "--seeds", "1",
                "--episode-suffix", "control",
                "--enable-fixed-lag-innovation-mpc-control-authority",
                "--output", "/tmp/fixed-lag-control-validation-dry",
                "--dry-run",
            ],
            cwd=WORKSPACE,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)
        payload = json.loads(completed.stdout)
        episode = payload["episodes"][0]
        self.assertEqual(episode["episode_id"], "combined_s1_control")
        self.assertIn(
            "--enable-fixed-lag-innovation-mpc-control-authority",
            episode["command"],
        )
        self.assertIn("--rendezvous-altitude", episode["command"])
        self.assertIn("7.0", episode["command"])

    def test_formal_runner_supports_paired_shadow_suffix_and_clean_provenance(self) -> None:
        runner = WORKSPACE / "scripts" / "run_deck_motion_shadow_experiments.py"
        completed = subprocess.run(
            [
                str(runner),
                "--environment", "marine",
                "--tracking-mode", "PREDICTION_INFORMED_REFERENCE_MPC",
                "--velocity-ff-gain", "0.25",
                "--prediction-reference-lookahead", "0.45",
                "--scenarios", "static",
                "--seeds", "1",
                "--episode-suffix", "shadow",
                "--enable-fixed-lag-innovation-mpc-shadow",
                "--require-clean-git",
                "--output", "/tmp/fixed-lag-shadow-validation-dry",
                "--dry-run",
            ],
            cwd=WORKSPACE,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)
        payload = json.loads(completed.stdout)
        self.assertEqual(len(payload["episodes"]), 1)
        episode = payload["episodes"][0]
        self.assertEqual(episode["episode_id"], "static_s1_shadow")
        self.assertIn("--enable-fixed-lag-innovation-mpc-shadow", episode["command"])
        self.assertIn("static_s1_shadow/bag", " ".join(episode["command"]))
        for unsafe_flag in (
            "--enable-relative-descent",
            "--enable-final-descent",
            "--enable-terminal-contact-stabilization",
        ):
            self.assertNotIn(unsafe_flag, episode["command"])


if __name__ == "__main__":
    unittest.main()
